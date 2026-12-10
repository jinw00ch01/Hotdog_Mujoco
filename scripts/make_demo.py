#!/usr/bin/env python3
"""데모 영상을 만든다: 추적 카메라 영상과 웹 HUD 녹화에서 장면을 골라 제목 · 자막과 함께 잘라 붙인다.

재료를 먼저 만든다 (둘 다 2층까지 가는 임무, 실제 속도).

    mkdir -p build/demo
    # 1. 추적 카메라 영상과 그 기록. 2층에 올라선 직후(250초)까지만 찍는다. 임무를 도중에 끊으므로
    #    mission.py 는 "실패" 라고 적고 끝나는데, 여기서는 영상과 기록만 쓴다
    .venv/bin/python scripts/mission.py --floors 2 --timeout 250 \\
        --video build/demo/chase.mp4 --video-size 1600x900 | tee build/demo/chase.log
    # 2. HUD 녹화. 다른 터미널에서 임무를 대기 상태로 띄워 두고 (녹화가 끝나면 Ctrl-C), 녹화를 시작한다
    scripts/ros_up.sh top_floor:=2 autostart:=false | tee build/demo/hud.log
    .venv/bin/python scripts/hud_capture.py --video build/demo/hud.mp4 --times build/demo/hud.json \\
        --start --until "m => m.status && m.status.state === 7" --tail 4
    # 3. 잘라 붙이기
    .venv/bin/python scripts/make_demo.py --dir build/demo --out build/demo/hotdog_demo.mp4

장면은 기록에 적힌 사건의 시각으로 고른다 ("불 꺼짐", "층 도착" 같은 줄). 모든 장면은 실제 속도 그대로이고 장면 사이만 자른다.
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
BG, FG, DIM, ACCENT, FIRE = (11, 15, 22), (232, 238, 247), (140, 152, 170), (56, 189, 248), (255, 112, 67)
FONTS = ["/usr/share/fonts/truetype/nanum/NanumGothicBold.ttf", "/usr/share/fonts/truetype/nanum/NanumGothic.ttf",
         "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc", "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"]
EVENT = re.compile(r"\[\s*([\d.]+) s\]\s+(\d+)층\s+(.+?)\s+\(")


def font(size: int) -> ImageFont.FreeTypeFont:
    for path in FONTS:
        if Path(path).exists():
            return ImageFont.truetype(path, size)
    sys.exit("한글 글꼴이 없습니다 (fonts-nanum 또는 fonts-noto-cjk).")


def events(log: Path) -> list[tuple[float, int, str]]:
    """기록에서 (모의 시각, 층, 사건) 을 읽는다. 사건의 번호(#3)는 떼어 낸다."""
    out = []
    for line in log.read_text(errors="replace").splitlines():
        m = EVENT.search(line)
        if m:
            out.append((float(m.group(1)), int(m.group(2)), re.sub(r"\s+#\d+$", "", m.group(3)).strip()))
    return out


def when(evs, text: str, floor: int | None = None, nth: int = 1) -> float:
    """floor 층에서 nth 번째로 일어난 사건의 시각. nth 가 음수면 뒤에서 센다."""
    hits = [t for t, f, name in evs if name == text and (floor is None or f == floor)]
    if len(hits) < abs(nth):
        sys.exit(f"기록에 '{text}' ({floor or '모든'}층) 이 {abs(nth)}번 나오지 않습니다.")
    return hits[nth - 1] if nth > 0 else hits[nth]


def card(path: Path, title: str, lines: list[str], foot: str = ""):
    im = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(im)
    d.rectangle([120, 300, 132, 300 + 96], fill=FIRE)
    d.text((160, 290), title, font=font(84), fill=FG)
    y = 440
    for line in lines:
        d.text((160, y), line, font=font(40), fill=FG if not line.startswith(" ") else DIM)
        y += 64
    if foot:
        d.text((160, H - 130), foot, font=font(30), fill=DIM)
    im.save(path)


def caption(path: Path, text: str, where: str):
    """자막 한 줄을 투명한 그림으로 만든다. where: bottom (화면 아래 가운데) 또는 top (HUD 머리띠의 빈 곳)."""
    im = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    d = ImageDraw.Draw(im)
    f = font(34 if where == "bottom" else 22)
    tag = "실제 속도"
    tw, gw = d.textlength(text, font=f), d.textlength(tag, font=f)
    pad, gap = 22, 26
    w = tw + gw + gap + 2 * pad
    h = f.size + 2 * 14
    x0 = (W if where == "bottom" else 1.2 * W) / 2 - w / 2      # HUD 머리띠는 가운데에서 오른쪽이 비어 있다
    y0 = H - h - 36 if where == "bottom" else 6
    d.rounded_rectangle([x0, y0, x0 + w, y0 + h], radius=h / 2, fill=(8, 12, 18, 215), outline=(70, 84, 104, 255))
    d.text((x0 + pad, y0 + 12), text, font=f, fill=FG)
    d.text((x0 + pad + tw + gap, y0 + 12), tag, font=f, fill=ACCENT)
    im.save(path)


def ffmpeg(*args):
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", *map(str, args)], check=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dir", type=Path, default=Path("build/demo"), help="재료가 있는 곳 (chase.mp4, chase.log, hud.mp4, hud.json, hud.log)")
    ap.add_argument("--out", type=Path, default=Path("build/demo/hotdog_demo.mp4"))
    ap.add_argument("--max-mib", type=float, default=19.0, help="이보다 크면 화질을 낮춰 다시 만든다")
    ap.add_argument("--summary", nargs="*", default=["10개 층 전체 임무: 불 23곳 모두 진화, 사람 17명 모두 발견",
                                                     "모의 시간 43분, 걸은 거리 990 m, 넘어짐 0"],
                    help="마지막 화면에 적을 줄")
    ap.add_argument("--sheet", type=Path, help="장면마다 한 장씩 뽑아 한 그림으로 붙여 둘 파일 (README 용)")
    args = ap.parse_args()
    src = args.dir
    tmp = src / "parts"
    tmp.mkdir(parents=True, exist_ok=True)
    chase, hud = events(src / "chase.log"), events(src / "hud.log")
    times = json.loads((src / "hud.json").read_text())

    def hud_clock(sim: float) -> float:
        """HUD 녹화에서 모의 시각 sim 이 찍힌 때 (영상의 초)."""
        return next((i for i, t in enumerate(times["sim"]) if t >= sim), len(times["sim"]) - 1) / times["fps"]

    # (재료, 시작, 끝, 자막). 시각은 그 재료의 기록에 적힌 사건으로 정한다
    scenes = [
        ("chase", when(chase, "임무 시작") + 0.5, when(chase, "사람 발견", 1) + 2.5,
         "1층 수색: 불을 찾아 물대포로 끄고, 사람을 찾아 위치를 기록한다"),
        ("chase", when(chase, "층 도착", 2) - 21.0, when(chase, "층 도착", 2) + 2.0,
         "강화학습으로 배운 걸음으로 계단을 오른다"),
        ("hud", when(hud, "층 수색 시작", 2) - 1.0, when(hud, "불 꺼짐", 2) + 3.0,
         "ROS 2 웹 HUD: 지도 · 카메라 감지 · 알림 · 화재 현황"),
        ("hud", when(hud, "사람 발견", 2, 2) - 2.0, when(hud, "불 꺼짐", 2, 3) + 3.0,
         "C++ 임무 노드가 토픽으로 로봇을 움직인다"),
        ("hud", when(hud, "임무 완료") - 5.0, when(hud, "임무 완료") + 3.5,
         "출입구로 돌아와 임무 완료"),
    ]

    parts, marks, clock = [], [], 4.0
    card(tmp / "title.png", "HOTDOG", ["소방 사족보행 로봇 시뮬레이션", " MuJoCo · 강화학습 보행 · 카메라 인식 · 물대포 · ROS 2"],
         "모든 장면은 실제 속도입니다. 장면 사이만 잘랐습니다.")
    ffmpeg("-loop", "1", "-t", "4", "-i", tmp / "title.png", "-vf", f"fps={FPS},format=yuv420p",
           "-c:v", "libx264", "-crf", "12", "-preset", "veryfast", tmp / "00.mp4")
    parts.append(tmp / "00.mp4")
    for k, (kind, t0, t1, text) in enumerate(scenes, start=1):
        cap = tmp / f"cap{k}.png"
        caption(cap, text, "bottom" if kind == "chase" else "top")
        start = t0 if kind == "chase" else hud_clock(t0)
        length = (t1 - t0) if kind == "chase" else hud_clock(t1) - start
        out = tmp / f"{k:02d}.mp4"
        ffmpeg("-ss", f"{start:.3f}", "-t", f"{length:.3f}", "-i", src / f"{kind}.mp4", "-i", cap, "-filter_complex",
               f"[0:v]fps={FPS},scale={W}:{H}:flags=lanczos[v];[v][1:v]overlay=0:0,format=yuv420p",
               "-c:v", "libx264", "-crf", "12", "-preset", "veryfast", "-an", out)
        parts.append(out)
        marks.append(clock + 0.6 * length)
        clock += length
        print(f"  장면 {k}: {kind} {t0:7.1f} ~ {t1:7.1f} 초 ({length:4.1f} 초)  {text}")
    card(tmp / "end.png", "임무 완료", args.summary, "github.com/jinw00ch01/Hotdog_Mujoco")
    ffmpeg("-loop", "1", "-t", "5", "-i", tmp / "end.png", "-vf", f"fps={FPS},format=yuv420p",
           "-c:v", "libx264", "-crf", "12", "-preset", "veryfast", tmp / "99.mp4")
    parts.append(tmp / "99.mp4")
    marks.append(clock + 2.5)

    listing = tmp / "list.txt"
    listing.write_text("".join(f"file '{p.resolve()}'\n" for p in parts))
    args.out.parent.mkdir(parents=True, exist_ok=True)
    for crf in (22, 24, 26, 28, 30):
        ffmpeg("-f", "concat", "-safe", "0", "-i", listing, "-c:v", "libx264", "-crf", crf, "-preset", "slow",
               "-pix_fmt", "yuv420p", "-movflags", "+faststart", args.out)
        mib = args.out.stat().st_size / 2 ** 20
        if mib <= args.max_mib:
            break
    seconds = float(subprocess.run(["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0",
                                    str(args.out)], capture_output=True, text=True).stdout or 0)
    print(f"데모 영상: {args.out}  ({seconds:.0f} 초, {mib:.1f} MiB, {W}x{H}, crf {crf})")
    if args.sheet:
        cols, cw, ch = 3, 640, 360
        rows = -(-len(marks) // cols)
        sheet = Image.new("RGB", (cols * cw, rows * ch), BG)
        for i, t in enumerate(marks):
            still = tmp / f"still{i}.png"
            ffmpeg("-ss", f"{t:.2f}", "-i", args.out, "-frames:v", "1", "-vf", f"scale={cw}:{ch}:flags=lanczos", still)
            sheet.paste(Image.open(still), ((i % cols) * cw, (i // cols) * ch))
        sheet.save(args.sheet)
        print(f"장면 모음: {args.sheet}")


if __name__ == "__main__":
    main()
