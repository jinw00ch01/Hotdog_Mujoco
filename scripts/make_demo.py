#!/usr/bin/env python3
"""데모 영상을 만든다: 카메라 영상 여섯 개와 웹 HUD 녹화에서 장면을 골라 잘라 붙인다.

순서:

    1. 드론의 역할          드론 앞 카메라 | 드론을 비추는 카메라
    2. Hotdog1 의 역할      몸체 정면 카메라 | 몸 전체를 비추는 추적 카메라
    3. Hotdog2 의 역할      (같은 두 카메라)
    4. 시나리오 개시부터 임무 완료까지 (같은 2분할로, 그때 일하는 쪽을 보인다)
    5. HUD 의 각 부분이 하는 일
    6. HUD 에서 시나리오를 한 번 더: 개시부터 임무 완료까지 (가운데는 빨리 감고, 화면에 배속을 적는다)

재료를 먼저 만든다 (둘 다 같은 씨앗의 전체 임무).

    mkdir -p build/demo
    # 1. 카메라 영상 여섯 개와 그 기록 (실제 속도로 찍힌다. 그리는 데 40분쯤 걸린다)
    .venv/bin/python scripts/demo_record.py --seed 1 --dir build/demo | tee build/demo/cams.log
    # 2. HUD 녹화. 다른 터미널에서 임무를 대기 상태로 띄워 두고 (녹화가 끝나면 Ctrl-C), 녹화를 시작한다.
    #    3초 뒤에 "임무 개시" 를 누르고, 모의 시간에 맞춰 보는 대상을 드론 → Hotdog2 → Hotdog1 → ... 로 바꾼다
    scripts/ros_up.sh seed:=1 autostart:=false | tee build/demo/hud.log
    .venv/bin/python scripts/hud_capture.py --video build/demo/hud.mp4 --times build/demo/hud.json --unit drone \\
        --after "3:document.getElementById('team').click()" \\
        --at "40:selectUnit('hotdog2')" --at "245:selectUnit('hotdog1')" --at "330:selectUnit('hotdog2')" \\
        --at "420:selectUnit('hotdog1')" --at "600:selectUnit('hotdog2')" --at "630:selectUnit('hotdog1')" \\
        --until "m => m.units.hotdog1.status.state === 7 && m.units.hotdog2.status.state === 7" --tail 6
    # 3. 잘라 붙이기
    .venv/bin/python scripts/make_demo.py --dir build/demo --out build/demo/hotdog_demo.mp4

장면은 기록에 적힌 사건의 시각으로 고른다 ("소화 시작", "임무 완료" 같은 줄). 6번의 가운데만 빨리 감고 나머지는 모두 실제 속도다.
ffmpeg 과 한글 글꼴(나눔고딕 또는 Noto Sans CJK)이 있어야 한다.
"""

import argparse
import json
import re
import subprocess
import sys
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

W, H, FPS = 1600, 900, 30
BG, FG, DIM = (14, 16, 20), (236, 238, 242), (132, 138, 150)
PW, PH, PY = 754, 424, 290                 # 2분할의 한 칸 (16:9) 과 그 윗변
PX = (40, 40 + PW + 12)
BOLD = ["/usr/share/fonts/truetype/nanum/NanumGothicBold.ttf", "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"]
REGULAR = ["/usr/share/fonts/truetype/nanum/NanumGothic.ttf", "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"]
COORDS = re.compile(r"\s*\(\s*-?[\d.]+,\s*-?[\d.]+\)\s*$")
EVENT = re.compile(r"\[\s*([\d.]+) s\]\s+(드론|Hotdog\d)\s+(?:(\d+)층\s+|옥상\s+)?(.+)$")
UNITS = {"drone": ("드론", "drone_front", "drone_view", "드론 앞에 달린 카메라", "드론을 뒤에서 본 모습"),
         "hotdog1": ("Hotdog1", "hotdog1_body", "hotdog1_chase", "Hotdog1의 정면 카메라", "Hotdog1을 뒤에서 따라가는 카메라"),
         "hotdog2": ("Hotdog2", "hotdog2_body", "hotdog2_chase", "Hotdog2의 정면 카메라", "Hotdog2를 뒤에서 따라가는 카메라")}
ROLE = {"drone": "드론이 하는 일", "hotdog1": "Hotdog1이 하는 일", "hotdog2": "Hotdog2가 하는 일"}
# HUD 화면(1600x900)의 부분들: (왼쪽, 위, 오른쪽, 아래), 설명, 설명을 둘 곳 (가운데 x, 윗변 y)
HUD_PARTS = [
    ((246, 6, 578, 56), "드론과 Hotdog1, Hotdog2 가운데 누구를 볼지 여기서 고릅니다", (800, 90)),
    ((592, 6, 968, 56), "지금 보는 로봇의 상태와 층, 흐른 시간, 시뮬레이션 배속이 나옵니다", (800, 90)),
    ((1362, 6, 1590, 56), "보고 있는 로봇 하나만, 아니면 전부를 한꺼번에 출발시키거나 멈춥니다", (1180, 90)),
    ((8, 72, 724, 802), "층 지도입니다. 로봇이 있는 곳과 지나온 길,\n로봇과 드론이 찾은 불, 사람, 연기가 보입니다", (1160, 420)),
    ((728, 72, 1260, 422), "보고 있는 로봇의 카메라입니다.\n감지기가 찾은 것마다 상자를 칩니다", (994, 470)),
    ((8, 806, 724, 892), "속도와 기울기, 가까운 장애물까지의 거리, 물대포 상태가 나옵니다", (366, 730)),
    ((728, 426, 1260, 892), "누가 어느 층에서 무엇을 찾고 껐는지 차례로 쌓입니다", (994, 330)),
    ((1264, 72, 1592, 892), "층마다 어느 로봇이 맡았고\n무엇을 찾았는지 모아 보여 줍니다", (880, 420)),
]


def font(size: int, bold: bool = False) -> ImageFont.FreeTypeFont:
    for path in (BOLD if bold else REGULAR) + BOLD + REGULAR:
        if Path(path).exists():
            return ImageFont.truetype(path, size)
    sys.exit("한글 글꼴이 없습니다 (fonts-nanum 또는 fonts-noto-cjk).")


def events(log: Path) -> list[tuple[float, str, int, str]]:
    """기록에서 (모의 시각, 누구, 층, 사건) 을 읽는다. 사건의 번호(#3)와 좌표는 떼어 낸다. 층이 없으면 0."""
    out = []
    for line in log.read_text(errors="replace").splitlines():
        m = EVENT.search(line)
        if m:
            name = re.sub(r"\s+#\d+$", "", COORDS.sub("", m.group(4))).strip()
            out.append((float(m.group(1)), m.group(2), int(m.group(3) or 0), name))
    return out


def when(evs, who: str, text: str, floor: int | None = None, nth: int = 1) -> float:
    """who 가 floor 층에서 nth 번째로 겪은, text 로 시작하는 사건의 시각. nth 가 음수면 뒤에서 센다."""
    hits = [t for t, u, f, name in evs if u == who and name.startswith(text) and (floor is None or f == floor)]
    if len(hits) < abs(nth):
        sys.exit(f"기록에 {who} 의 '{text}' ({floor or '모든'}층) 이 {abs(nth)}번 나오지 않습니다.")
    return hits[nth - 1] if nth > 0 else hits[nth]


def clock_text(t: float) -> str:
    return f"{int(t) // 60:02d}:{int(t) % 60:02d}"


def card(path: Path, title: str, line: str = "", foot: str = ""):
    """글만 있는 화면: 가운데에 제목 한 줄, 그 아래 한 줄."""
    im = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(im)
    f = font(60, bold=True)
    d.text(((W - d.textlength(title, font=f)) / 2, H / 2 - 78), title, font=f, fill=FG)
    if line:
        f = font(26)
        d.text(((W - d.textlength(line, font=f)) / 2, H / 2 + 22), line, font=f, fill=DIM)
    if foot:
        f = font(20)
        d.text(((W - d.textlength(foot, font=f)) / 2, H - 96), foot, font=f, fill=DIM)
    im.save(path)


def split_page(path: Path, unit: str, head: str, text: str, corner: str):
    """2분할 장면의 바탕: 위에 제목(head)과 한 줄 설명, 칸 아래에 어느 카메라인지."""
    name, _, _, left, right = UNITS[unit]
    im = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(im)
    d.text((PX[0], PY - 144), head, font=font(40, bold=True), fill=FG)
    d.text((PX[0], PY - 80), text, font=font(26), fill=FG)
    f = font(20)
    if corner:
        d.text((W - 40 - d.textlength(corner, font=f), PY - 128), corner, font=f, fill=DIM)
    for x, label in zip(PX, (left, right)):
        d.rectangle([x - 1, PY - 1, x + PW, PY + PH], outline=(40, 44, 52))
        d.text((x, PY + PH + 14), label, font=f, fill=DIM)
    d.text((W - 40 - d.textlength("실제 속도", font=f), PY + PH + 14), "실제 속도", font=f, fill=DIM)
    im.save(path)


def pill(d: ImageDraw.ImageDraw, cx: float, y: float, text: str, size: int = 26):
    """설명 글 상자. 글에 줄바꿈이 있으면 여러 줄로 적는다."""
    f = font(size, bold=True)
    lines = text.split("\n")
    step = size + 12
    w, h = max(d.textlength(line, font=f) for line in lines) + 44, step * len(lines) + 14
    x0 = min(max(cx - w / 2, 12), W - w - 12)
    d.rounded_rectangle([x0, y, x0 + w, y + h], radius=10, fill=(14, 16, 20, 238), outline=(236, 238, 242, 255))
    for k, line in enumerate(lines):
        d.text((x0 + 22, y + 12 + k * step), line, font=f, fill=FG)


def hud_overlay(path: Path, box=None, text: str = "", at=None, tag: str = "", ring=None):
    """HUD 녹화 위에 얹을 투명한 그림. box 가 있으면 그 부분만 남기고 어둡게 하고 설명을 붙인다.
    tag 는 머리띠의 빈 곳에 적는 짧은 말 (배속 같은 것), ring 은 테두리만 두를 곳이다."""
    im = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    d = ImageDraw.Draw(im)
    if box:
        d.rectangle([0, 0, W, H], fill=(6, 8, 12, 168))
        d.rectangle(box, fill=(0, 0, 0, 0))
        d.rectangle(box, outline=(236, 238, 242, 255), width=2)
        pill(d, at[0], at[1], text)
    if ring:
        d.rounded_rectangle(ring, radius=10, outline=(236, 238, 242, 255), width=3)
    if tag:
        f = font(22, bold=True)
        w = d.textlength(tag, font=f) + 32
        x0 = 1100 - w / 2                                # HUD 머리띠는 가운데에서 오른쪽이 비어 있다
        d.rounded_rectangle([x0, 14, x0 + w, 50], radius=8, fill=(236, 238, 242, 255))
        d.text((x0 + 16, 20), tag, font=f, fill=BG)
    im.save(path)


def ffmpeg(*args):
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", *map(str, args)], check=True)


def stills(src: Path, out: Path, cam, streams, h1: int, h2: int, tmp: Path):
    """README 의 그림 세 장을 카메라 영상에서 뽑는다: 계단 오르기, 임무 장면, 물줄기."""
    def grab(name: str, t: float, size) -> Image.Image:
        shot = tmp / "grab.png"
        ffmpeg("-ss", f"{max(t - streams[name]['t0'], 0.0):.3f}", "-i", src / f"{name}.mp4", "-frames:v", "1",
               "-vf", f"scale={size[0]}:{size[1]}:flags=lanczos", shot)
        return Image.open(shot).convert("RGB")

    def sheet(path: Path, shots, cols: int, size):
        im = Image.new("RGB", (cols * size[0], -(-len(shots) // cols) * size[1]), BG)
        for i, (name, t) in enumerate(shots):
            im.paste(grab(name, t, size), ((i % cols) * size[0], (i // cols) * size[1]))
        im.save(path)
        print(f"그림: {path}")

    out.mkdir(parents=True, exist_ok=True)
    a = when(cam, "Hotdog1", "계단 진입")
    sheet(out / "walk_stairs.png", [("hotdog1_chase", a + dt) for dt in (4.0, 8.0, 12.0, 16.0)], 4, (480, 270))
    spray, gone = when(cam, "Hotdog1", "소화 시작", h1, 2), when(cam, "Hotdog1", "불 꺼짐", h1, 2)
    sheet(out / "water_jet.png", [("hotdog1_chase", spray + 2.0), ("hotdog1_chase", gone - 0.4)], 2, (800, 450))
    waits = [t for t, u, f, n in cam if u == "Hotdog2" and n.startswith("사람을 기다림 (person")]
    done = when(cam, "Hotdog1", "임무 완료")
    sheet(out / "mission_frames.png", [
        ("drone_view", when(cam, "드론", "화재 층 확인") + 3.0),
        ("hotdog1_chase", when(cam, "Hotdog1", "임무 시작") + 4.0),
        ("hotdog2_chase", (waits[0] if waits else when(cam, "Hotdog2", "임무 시작") + 12.0) + 1.0),
        ("hotdog2_chase", when(cam, "Hotdog2", "소화 시작", h2, 1) + 3.0),
        ("hotdog1_body", spray + 2.0),
        ("hotdog1_chase", done + 1.0)], 3, (640, 360))


ENC = ("-c:v", "libx264", "-crf", "12", "-preset", "veryfast", "-pix_fmt", "yuv420p", "-an")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dir", type=Path, default=Path("build/demo"),
                    help="재료가 있는 곳 (카메라 영상 여섯 개, cams.json, cams.log, hud.mp4, hud.json, hud.log)")
    ap.add_argument("--out", type=Path, default=Path("build/demo/hotdog_demo.mp4"))
    ap.add_argument("--max-mib", type=float, default=19.0, help="이보다 크면 화질을 낮춰 다시 만든다")
    ap.add_argument("--speed", type=float, default=2.0, help="두 번째 실행의 가운데를 빨리 감는 배속")
    ap.add_argument("--summary", default="", help="마지막 화면의 둘째 줄 (없으면 기록에서 만든다)")
    ap.add_argument("--no-hud", action="store_true", help="HUD 녹화 없이 카메라 장면만 붙인다 (확인용)")
    ap.add_argument("--hud-only", action="store_true",
                    help="HUD 에서 돌린 실행만 담는다: 임무 개시 (실제 속도) → 빨리 감기 → 임무 완료 (실제 속도)")
    ap.add_argument("--stills", type=Path, metavar="DIR",
                    help="카메라 영상에서 README 의 그림(walk_stairs · mission_frames · water_jet)만 뽑아 DIR 에 두고 끝낸다")
    ap.add_argument("--sheet", type=Path, help="장면마다 한 장씩 뽑아 한 그림으로 붙여 둘 파일 (README 용)")
    args = ap.parse_args()
    src = args.dir
    tmp = src / "parts"
    tmp.mkdir(parents=True, exist_ok=True)
    cam = events(src / "cams.log")
    streams = json.loads((src / "cams.json").read_text())["streams"]
    parts, marks, clock = [], [], 0.0             # marks: 장면 모음(--sheet)에 넣을 장면의 시각

    def add(path: Path, length: float, note: str, sheet: bool = False):
        nonlocal clock
        parts.append(path)
        if sheet:
            marks.append(clock + 0.5 * length)
        clock += length
        print(f"  {len(parts):2d}  {length:5.1f} 초  {note}")

    def still(name: str, seconds: float, note: str):
        out = tmp / f"{name}.mp4"
        ffmpeg("-loop", "1", "-t", seconds, "-i", tmp / f"{name}.png", "-vf", f"fps={FPS},format=yuv420p", *ENC, out)
        add(out, seconds, note)

    def split(unit: str, t0: float, t1: float, text: str, head: str = "", corner: str = "", sheet: bool = True):
        """unit 의 두 카메라를 나란히: 모의 시각 t0 ~ t1."""
        k = len(parts)
        page = tmp / f"page{k:02d}.png"
        split_page(page, unit, head or ROLE[unit], text, corner)
        _, left, right, _, _ = UNITS[unit]
        t0 = max(t0, streams[left]["t0"])
        t1 = min(t1, streams[left]["t0"] + streams[left]["frames"] / FPS - 0.1)
        length = t1 - t0
        out = tmp / f"{k:02d}.mp4"
        cut = []
        for name in (left, right):
            cut += ["-ss", f"{t0 - streams[name]['t0']:.3f}", "-t", f"{length:.3f}", "-i", src / f"{name}.mp4"]
        ffmpeg("-loop", "1", "-t", f"{length:.3f}", "-i", page, *cut, "-filter_complex",
               f"[1:v]fps={FPS},scale={PW}:{PH}:flags=lanczos[l];[2:v]fps={FPS},scale={PW}:{PH}:flags=lanczos[r];"
               f"[0:v]fps={FPS}[b];[b][l]overlay={PX[0]}:{PY}[x];[x][r]overlay={PX[1]}:{PY},format=yuv420p",
               "-t", f"{length:.3f}", *ENC, out)
        add(out, length, f"{unit:8s} {t0:6.1f} ~ {t1:6.1f}  {text}", sheet)

    def scene(unit: str, t0: float, t1: float, text: str, sheet: bool = False):
        split(unit, t0, t1, text, head=UNITS[unit][0], corner=f"시나리오 {clock_text(t0)}", sheet=sheet)

    h1 = next(f for t, u, f, n in cam if u == "Hotdog1" and n.startswith("층 수색 시작"))
    h2 = next(f for t, u, f, n in cam if u == "Hotdog2" and n.startswith("층 수색 시작"))
    if args.stills:
        stills(src, args.stills, cam, streams, h1, h2, tmp)
        return

    if not args.hud_only:
        # --- 시작 ---
        card(tmp / "title.png", "Hotdog", "불이 난 10층 건물에서 드론 한 대와 사족보행 로봇 두 대가 불을 찾아 끕니다")
        still("title", 3.0, "시작")

        # --- 역할 ---
        fire_floor = when(cam, "드론", "화재 층 확인")
        split("drone", fire_floor, fire_floor + 12.0,
              "1층부터 옥상까지 건물 밖을 훑으며 불이 난 층과 그 안의 불, 연기, 사람을 찾습니다")
        a = when(cam, "Hotdog1", "소화 시작", h1, 2)
        split("hotdog1", a - 7.0, when(cam, "Hotdog1", "불 꺼짐", h1, 2) + 2.0,
              f"드론이 찾아 준 {h1}층을 맡았습니다. 방을 하나씩 살피다가 불이 보이면 물대포로 끕니다")
        a = when(cam, "Hotdog2", "소화 시작", h2, 3)
        split("hotdog2", a - 7.0, when(cam, "Hotdog2", "불 꺼짐", h2, 3) + 2.0,
              f"{h2}층을 맡았습니다. 계단은 Hotdog1과 번갈아 쓰고, 사람을 만나면 위치를 알린 뒤 비켜 갑니다")

        # --- 시나리오: 개시부터 임무 완료까지 ---
        start = when(cam, "드론", "정찰 시작")
        scene("drone", start, min(start + 6.5, fire_floor), "시나리오를 시작합니다. 드론이 먼저 떠서 외벽을 따라 올라갑니다")
        go = when(cam, "Hotdog1", "임무 시작")
        floors = when(cam, "드론", "정찰 끝")
        scene("drone", floors - 5.0, floors + 2.0, f"드론이 {floors - start:.0f}초 만에 정찰을 마쳤습니다. 불이 난 곳은 {h2}층과 {h1}층입니다")
        scene("hotdog1", go - 1.0, go + 8.0, f"Hotdog1이 {h1}층으로, Hotdog2가 {h2}층으로 출발합니다")
        waits = [t for t, u, f, n in cam if u == "Hotdog2" and n.startswith("사람을 기다림 (person")]
        if waits:
            scene("hotdog2", waits[0] - 4.0, waits[0] + 6.0, "사람이 앞을 지나가면 멈춰서 기다립니다")
        a = when(cam, "Hotdog1", "계단 진입")
        scene("hotdog1", a + 3.0, a + 13.0, "비상계단은 강화학습으로 익힌 걸음으로 올라갑니다", sheet=True)
        a = when(cam, "Hotdog2", "소화 시작", h2, 1)
        scene("hotdog2", a - 5.0, when(cam, "Hotdog2", "불 꺼짐", h2, 1) + 1.5, f"{h2}층에서 불을 찾아 물대포로 끕니다", sheet=True)
        a = when(cam, "Hotdog1", "소화 시작", h1, -1)
        scene("hotdog1", a - 5.0, when(cam, "Hotdog1", "불 꺼짐", h1, -1) + 1.5, f"{h1}층에 남은 마지막 불을 끕니다")
        done = max(when(cam, "Hotdog1", "임무 완료"), when(cam, "Hotdog2", "임무 완료"))
        last = "hotdog1" if when(cam, "Hotdog1", "임무 완료") >= when(cam, "Hotdog2", "임무 완료") else "hotdog2"
        scene(last, done - 7.0, done + 3.0, f"두 대 모두 출입구로 돌아왔습니다. 시작한 지 {int(done) // 60}분 {int(done) % 60}초 만입니다", sheet=True)

    # --- HUD ---
    if not args.no_hud:
        hud = events(src / "hud.log")
        times = json.loads((src / "hud.json").read_text())
        hud_fps = times["fps"]
        total = len(times["sim"]) / hud_fps

        def at(sim: float) -> float:
            """HUD 녹화에서 모의 시각 sim 이 찍힌 때 (영상의 초)."""
            return next((i for i, t in enumerate(times["sim"]) if t >= sim), len(times["sim"]) - 1) / hud_fps

        def hud_part(c0: float, c1: float, overlay: Path, note: str, speed: float = 1.0, sheet: bool = False):
            out = tmp / f"{len(parts):02d}.mp4"
            pts = f"setpts=(PTS-STARTPTS)/{speed}," if speed != 1.0 else ""
            ffmpeg("-ss", f"{c0:.3f}", "-t", f"{c1 - c0:.3f}", "-i", src / "hud.mp4", "-i", overlay, "-filter_complex",
                   f"[0:v]{pts}fps={FPS},scale={W}:{H}:flags=lanczos[v];[v][1:v]overlay=0:0,format=yuv420p", *ENC, out)
            add(out, (c1 - c0) / speed, note, sheet)

        if not args.hud_only:
            # 각 부분이 하는 일: 화면에 보이는 로봇이 불을 가장 오래 끄던 때의 화면 위에 한 부분씩 짚는다
            shown = times.get("unit") or []
            spans = []
            for t, who, f, name in hud:
                if who != "드론" and name.startswith("소화 시작"):
                    end = next((t2 for t2, w2, f2, n2 in hud if w2 == who and t2 > t and n2.startswith("불 꺼짐")), t)
                    i0, i1 = int(at(t) * hud_fps), int(at(end) * hud_fps)
                    if not shown or (shown[i0] == shown[i1] == who.lower()):
                        spans.append((end - t, t))
            if not spans:
                sys.exit("HUD 녹화에서 화면에 보이는 로봇이 불을 끄는 구간을 찾지 못했습니다.")
            c = at(max(spans)[1] - 1.5)
            each = 4.5
            for k, (box, text, where) in enumerate(HUD_PARTS):
                ov = tmp / f"hud_part{k}.png"
                hud_overlay(ov, box=box, text=text, at=where)
                hud_part(c + k * each, c + (k + 1) * each, ov, "HUD: " + text.replace("\n", " "), sheet=k == 3)
        # 한 번 더: 개시 (실제 속도) → 빨리 감기 → 임무 완료 (실제 속도)
        c_start = at(when(hud, "드론", "정찰 시작"))
        c_done = min(at(max(when(hud, "Hotdog1", "임무 완료"), when(hud, "Hotdog2", "임무 완료"))), total - 3.0)
        hud_overlay(tmp / "hud_go.png", tag="임무 개시 (실제 속도)", ring=(1470, 10, 1590, 54))
        hud_part(max(c_start - 2.5, 0.0), c_start + 6.0, tmp / "hud_go.png", "HUD: 임무 개시")
        hud_overlay(tmp / "hud_fast.png", tag=f"{args.speed:g}배속")
        hud_part(c_start + 6.0, c_done - 4.0, tmp / "hud_fast.png", f"HUD: {args.speed:g}배속", speed=args.speed, sheet=True)
        hud_overlay(tmp / "hud_done.png", tag="임무 완료 (실제 속도)")
        hud_part(c_done - 4.0, min(c_done + 4.0, total), tmp / "hud_done.png", "HUD: 임무 완료", sheet=True)

    if not args.hud_only:
        # --- 끝 ---
        summary = args.summary
        if not summary:
            result = json.loads((src / "cams_result.json").read_text())
            fires = (f"불 {result['fires_out']}곳을 모두 끄고" if result["fires_out"] == result["fires_total"]
                     else f"불 {result['fires_total']}곳 가운데 {result['fires_out']}곳을 끄고")
            summary = (f"{fires} 불이 난 층에서 사람 {result['people_found']}명을 찾았습니다. "
                       f"{int(done) // 60}분 {int(done) % 60}초 걸렸습니다")
        card(tmp / "end.png", "임무 완료", summary, "github.com/jinw00ch01/Hotdog_Mujoco")
        still("end", 4.0, "끝")

    listing = tmp / "list.txt"
    listing.write_text("".join(f"file '{p.resolve()}'\n" for p in parts))
    args.out.parent.mkdir(parents=True, exist_ok=True)
    size, mib = (W, H), 0.0
    for scale, crf in [((W, H), c) for c in (23, 25, 27, 29)] + [((1280, 720), c) for c in (25, 27, 29, 31)]:
        vf = [] if scale == (W, H) else ["-vf", f"scale={scale[0]}:{scale[1]}:flags=lanczos"]
        ffmpeg("-f", "concat", "-safe", "0", "-i", listing, *vf, "-c:v", "libx264", "-crf", crf, "-preset", "slow",
               "-pix_fmt", "yuv420p", "-movflags", "+faststart", args.out)
        size, mib = scale, args.out.stat().st_size / 2 ** 20
        if mib <= args.max_mib:
            break
    seconds = float(subprocess.run(["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0",
                                    str(args.out)], capture_output=True, text=True).stdout or 0)
    print(f"데모 영상: {args.out}  ({seconds:.0f} 초, {mib:.1f} MiB, {size[0]}x{size[1]}, crf {crf})")
    if args.sheet:
        cols, cw, ch = 3, 640, 360
        picks = marks[:9]
        rows = -(-len(picks) // cols)
        sheet = Image.new("RGB", (cols * cw, rows * ch), BG)
        for i, t in enumerate(picks):
            shot = tmp / f"still{i}.png"
            ffmpeg("-ss", f"{t:.2f}", "-i", args.out, "-frames:v", "1", "-vf", f"scale={cw}:{ch}:flags=lanczos", shot)
            sheet.paste(Image.open(shot), ((i % cols) * cw, (i // cols) * ch))
        sheet.save(args.sheet)
        print(f"장면 모음: {args.sheet}")


if __name__ == "__main__":
    main()
