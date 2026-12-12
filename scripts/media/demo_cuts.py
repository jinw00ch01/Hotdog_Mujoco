#!/usr/bin/env python3
"""데모 재료(build/demo 의 추적 카메라 영상, 씨앗 1 임무)에서 README 용 짧은 장면을 잘라 낸다 (.venv 로 실행).

    ../../.venv/bin/python demo_cuts.py        # docs/assets/objects/fire_extinguish.gif, team_split.gif (+ mp4)

재료는 `scripts/demo_record.py --seed 1 --dir build/demo | tee build/demo/cams.log` 로 찍은 것이다 (실제 속도, 800x450, 30 fps).
자르는 시각은 그 기록(cams.log)의 사건 시각(모의 시간)이고, cams.json 의 t0 로 영상의 시각으로 바꾼다.
"""

import json
import subprocess

import numpy as np
from PIL import Image

from common import ASSETS, ROOT, WORK, Mp4, fit_gif, label, recode

DEMO = ROOT / "build" / "demo"
OUT = ASSETS / "objects"
CAMS = json.loads((DEMO / "cams.json").read_text())
W, H = CAMS["size"]


def frames(stream: str, start: float, seconds: float, fps: int):
    """stream 영상에서 모의 시각 start 부터 seconds 동안의 그림들 (PIL)."""
    ss = start - CAMS["streams"][stream]["t0"]
    proc = subprocess.Popen(["ffmpeg", "-loglevel", "error", "-ss", f"{ss:.3f}", "-t", f"{seconds:.3f}", "-i",
                             str(DEMO / f"{stream}.mp4"), "-vf", f"fps={fps}", "-f", "rawvideo", "-pix_fmt", "rgb24", "-"],
                            stdout=subprocess.PIPE)
    while True:
        buf = proc.stdout.read(W * H * 3)
        if len(buf) < W * H * 3:
            break
        yield Image.fromarray(np.frombuffer(buf, np.uint8).reshape(H, W, 3).copy())
    proc.wait()


def fire_extinguish(start=256.0, seconds=7.6, fps=15):
    """Hotdog1 이 8층의 보통 불(#22)에 물을 쏘아 끈다: 소화 시작 257.2초, 꺼짐 262.4초."""
    tmp = WORK / "objects" / "fire_extinguish.mp4"
    video = Mp4(tmp, W, H, fps, crf=20)
    for im in frames("hotdog1_chase", start, seconds, fps):
        label(im, "Hotdog1 추적 카메라 · 8층 · 실제 속도", (10, H - 10), size=18, anchor="ld")
        video.write(im)
    video.close()
    print("fire_extinguish.mp4", round(recode(tmp, OUT / "fire_extinguish.mp4", crf=24), 2), "MB")
    print("fire_extinguish.gif", fit_gif(tmp, OUT / "fire_extinguish.gif", limit=3.0, tries=((640, 12, 64), (640, 10, 64), (640, 10, 48))))


def team_split(start=355.0, seconds=9.2, fps=15):
    """두 대가 같은 때에 다른 층에서 불을 끈다: Hotdog2 6층 #22 (357.6 → 362.6초), Hotdog1 8층 #31 (358.4 → 363.6초)."""
    tmp = WORK / "objects" / "team_split.mp4"
    w = 640
    h = round(H * w / W / 2) * 2
    video = Mp4(tmp, 2 * w, h, fps, crf=20)
    for a, b in zip(frames("hotdog1_chase", start, seconds, fps), frames("hotdog2_chase", start, seconds, fps)):
        sheet = Image.new("RGB", (2 * w, h))
        for i, (im, text) in enumerate(((a, "Hotdog1 · 8층"), (b, "Hotdog2 · 6층"))):
            im = im.resize((w, h), Image.LANCZOS)
            label(im, text, (10, 10), size=20)
            sheet.paste(im, (i * w, 0))
        label(sheet, "추적 카메라 둘 · 같은 시각 · 실제 속도", (2 * w - 10, h - 10), size=18, anchor="rd")
        video.write(sheet)
    video.close()
    print("team_split.mp4", round(recode(tmp, OUT / "team_split.mp4", crf=24), 2), "MB")
    print("team_split.gif", fit_gif(tmp, OUT / "team_split.gif", limit=3.0, tries=((800, 10, 64), (800, 8, 64), (800, 8, 48),
                                                                                  (640, 8, 48))))


if __name__ == "__main__":
    (WORK / "objects").mkdir(parents=True, exist_ok=True)
    OUT.mkdir(parents=True, exist_ok=True)
    fire_extinguish()
    team_split()
