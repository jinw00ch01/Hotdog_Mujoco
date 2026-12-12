"""웹 HUD 둘러보기 영상: 대기 → 임무 개시 → 드론 정찰 → Hotdog1 고르기 → 카메라 · 층 탭 → 일시정지 · 계속.

    scripts/ros_up.sh seed:=1 autostart:=false          # 다른 터미널에서 먼저 (아무것도 시작하지 않은 상태)
    ../../.venv/bin/python hud_tour.py                   # 녹화 + 자막 → docs/assets/hud/hud_tour.mp4 · hud_tour.gif
    ../../.venv/bin/python hud_tour.py --compose         # 녹화해 둔 것으로 자막 · gif 만 다시

누르는 자리는 화면 안에 빨간 테두리로 1.2초 먼저 보여 주고 누른다 (`scripts/hud_capture.py --after`).
자막은 녹화한 뒤 화면 아래에 띠를 덧붙여 적는다 (HUD 를 가리지 않게). mp4 는 실제 속도, gif 는 배속을 띠에 적는다.
"""
from __future__ import annotations

import argparse
import json
import subprocess
import sys

import numpy as np
from PIL import Image, ImageDraw

from common import ASSETS, ROOT, WORK, Mp4, fit_gif, font

OUT = ASSETS / "hud"
RAW = WORK / "hud" / "tour_raw.mp4"
TIMES = WORK / "hud" / "tour_times.json"
W, H, FPS = 1600, 900, 10
BAR = 64
SECONDS = 84.0

# (녹화를 시작한 뒤 몇 초에, 누를 것 (없으면 자막만), 자막)
STEPS = [
    (0.0, None, "대기 화면: 아직 아무것도 시작하지 않았다"),
    (3.0, "#team", "'임무 개시'를 누른다 → 드론 정찰, 층 나누기, 로봇 출동이 차례로 일어난다"),
    (8.0, None, "드론이 남쪽 유리 외벽을 따라 오르며 불 · 연기 · 사람을 찾는다 (앞 카메라)"),
    (19.0, '#cams button[data-cam="down"]', "카메라 탭 '아래'를 누른다: 드론의 아래 카메라"),
    (27.0, '#cams button[data-cam="front"]', "카메라 탭 '앞'을 누른다: 다시 앞 카메라"),
    (33.0, None, "정찰이 끝나면 불이 난 층을 두 로봇에 나눠 주고 출동시킨다"),
    (45.0, '#units button[data-unit="hotdog1"]', "'Hotdog1'을 누른다: 지도 · 카메라 · 센서 · 상태가 Hotdog1 의 것으로 바뀐다"),
    (51.0, '#cams button[data-cam="chase"]', "카메라 탭 '추적'을 누른다: 로봇 뒤에서 따라가는 카메라"),
    (57.0, '#cams button[data-cam="body"]', "카메라 탭 'Body'를 누른다: 감지 상자가 얹히는 로봇 카메라"),
    (62.0, '#tabs button[data-floor="8"]', "층 탭 '8'을 누른다: '따라가기'가 풀리고 8층 지도가 보인다"),
    (68.0, "#follow", "'따라가기'를 다시 켠다: 지도가 Hotdog1 이 있는 층으로 돌아온다"),
    (73.0, "#toggle", "'일시정지'를 누른다: 고른 대상(Hotdog1)만 멈춘다"),
    (79.0, "#toggle", "'계속'을 누른다: Hotdog1 이 다시 움직인다"),
]

SETUP = r"""(() => {
  const st = document.createElement('style');
  st.textContent = '.tour-ring{position:fixed;border:4px solid #ff4d4f;border-radius:14px;z-index:9999;pointer-events:none;'
    + 'box-shadow:0 0 0 5px rgba(255,77,79,.35),0 0 18px 6px rgba(255,77,79,.45)}';
  document.head.appendChild(st);
  window.tourTap = (sel) => {
    const el = document.querySelector(sel);
    if (!el) return false;
    const r = (el.closest('label') || el).getBoundingClientRect();
    const ring = document.createElement('div');
    ring.className = 'tour-ring';
    const pad = 8;
    Object.assign(ring.style, { left: (r.left - pad - 4) + 'px', top: (r.top - pad - 4) + 'px',
      width: (r.width + 2 * pad) + 'px', height: (r.height + 2 * pad) + 'px' });
    document.body.appendChild(ring);
    setTimeout(() => el.click(), 1200);
    setTimeout(() => ring.remove(), 2400);
    return true;
  };
})()"""


def record(url: str, port: int) -> None:
    RAW.parent.mkdir(parents=True, exist_ok=True)
    cmd = [sys.executable, str(ROOT / "scripts" / "hud_capture.py"), "--url", url, "--video", str(RAW), "--times", str(TIMES),
           "--fps", str(FPS), "--duration", str(SECONDS), "--tail", "0", "--crf", "16", "--debug-port", str(port),
           "--width", str(W), "--height", str(H), "--js", SETUP]
    for t, sel, _ in STEPS:
        if sel:
            cmd += ["--after", f"{t}:tourTap({json.dumps(sel)})"]
    subprocess.run(cmd, check=True)


def frames():
    """녹화한 영상의 장면을 차례로 (PIL 그림)."""
    p = subprocess.Popen(["ffmpeg", "-loglevel", "error", "-i", str(RAW), "-f", "rawvideo", "-pix_fmt", "rgb24", "-"],
                         stdout=subprocess.PIPE)
    size = W * H * 3
    while True:
        buf = p.stdout.read(size)
        if len(buf) < size:
            break
        yield Image.frombuffer("RGB", (W, H), buf, "raw", "RGB", 0, 1)
    p.wait()


def caption(t: float) -> str:
    text = STEPS[0][2]
    for at, _, words in STEPS:
        if t >= at:
            text = words
    return text


def sheet(im: Image.Image, text: str, speed: str, sim: float | None) -> Image.Image:
    out = Image.new("RGB", (W, H + BAR), (6, 20, 31))
    out.paste(im, (0, 0))
    g = ImageDraw.Draw(out)
    g.line([(0, H), (W, H)], fill=(56, 189, 248), width=2)
    g.text((24, H + BAR // 2 + 1), text, font=font(30), fill=(255, 255, 255), anchor="lm")
    g.text((W - 24, H + BAR // 2 + 1), speed, font=font(26), fill=(253, 224, 71), anchor="rm")
    return out


def compose(gif_speed: int) -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    sim = json.loads(TIMES.read_text())["sim"] if TIMES.exists() else []
    w = 1280
    h = round((H + BAR) * w / W / 2) * 2
    real = Mp4(WORK / "hud" / "tour_real.mp4", w, h, FPS, crf=18)
    fast = Mp4(WORK / "hud" / "tour_fast.mp4", w, h, FPS, crf=18)
    for i, im in enumerate(frames()):
        t = i / FPS
        words = caption(t)
        real.write(np.asarray(sheet(im, words, "실제 속도", None).resize((w, h), Image.LANCZOS)))
        if i % gif_speed == 0:
            fast.write(np.asarray(sheet(im, words, f"{gif_speed}배속", None).resize((w, h), Image.LANCZOS)))
    real.close()
    fast.close()
    for crf in (26, 28, 30, 32):
        subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", str(WORK / "hud" / "tour_real.mp4"), "-an", "-c:v", "libx264",
                        "-preset", "slow", "-pix_fmt", "yuv420p", "-movflags", "+faststart", "-crf", str(crf),
                        str(OUT / "hud_tour.mp4")], check=True)
        mb = (OUT / "hud_tour.mp4").stat().st_size / 1e6
        if mb <= 7.5:
            break
    print("hud_tour.mp4", round(mb, 2), "MB", f"crf {crf}", f"{w}x{h}", f"{len(sim) / FPS:.1f} s",
          f"모의 시간 {sim[0]:.1f} ~ {sim[-1]:.1f} s" if sim else "")
    print("hud_tour.gif", fit_gif(WORK / "hud" / "tour_fast.mp4", OUT / "hud_tour.gif", limit=3.6,
                                  tries=((960, 8, 48), (960, 6, 48), (800, 8, 48), (800, 6, 48), (720, 6, 32))),
          f"{gif_speed}배속")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--url", default="http://127.0.0.1:8080/")
    ap.add_argument("--compose", action="store_true", help="녹화하지 않고 자막 · gif 만 다시 만든다")
    ap.add_argument("--gif-speed", type=int, default=6, help="gif 의 배속 (정수)")
    ap.add_argument("--debug-port", type=int, default=9333)
    args = ap.parse_args()
    if not args.compose:
        record(args.url, args.debug_port)
    compose(args.gif_speed)
