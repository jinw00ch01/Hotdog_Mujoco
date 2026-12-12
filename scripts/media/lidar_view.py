#!/usr/bin/env python3
"""Hotdog1 의 라이다(수평 360개 광선)와 사람 추적을 위에서 본 그림으로 그린다 (.venv 로 실행).

    MUJOCO_GL=egl ../../.venv/bin/python lidar_view.py     # docs/assets/perception/lidar.gif, people_tracker.png

재료는 perception_record.py 가 0.1초마다 적어 둔 lidar.npz (씨앗 1 임무) 이고, 바탕은 그 층의 점유 격자(hotdog/nav/gridmap.py)다.
광선은 맞은 자리까지 긋고, 15 m 안에 아무것도 맞지 않은 광선은 긋지 않는다. 사람 추적(hotdog/perception/people.py)이
보는 범위 7 m 를 원으로 그리고, 그 안에서 가리지 않고 보인 사람을 선으로 잇는다.
"""

import argparse
import json
import math
import os
import sys

import numpy as np
from PIL import Image, ImageDraw

import subprocess

from common import ASSETS, WORK, Mp4, font

from hotdog.nav.gridmap import build_grids
from hotdog.perception.people import RANGE
from hotdog.scene import make_scene

PX = 36                                  # 1 m 가 몇 픽셀인가
X0, X1, Y0, Y1 = -1.0, 25.0, -1.5, 15.0  # 그리는 범위 (m)
PAPER, WALL, RAY, HIT, ROBOT, PERSON, INK, MUTED = ((255, 255, 255), (150, 156, 164), (190, 215, 245), (37, 125, 224),
                                                    (244, 114, 48), (0, 150, 120), (25, 25, 25), (102, 102, 102))
MAX_RANGE = 15.0


def to_px(x, y):
    return (x - X0) * PX, (Y1 - y) * PX


def base_map(grid) -> Image.Image:
    w, h = int((X1 - X0) * PX), int((Y1 - Y0) * PX)
    im = Image.new("RGB", (w, h), PAPER)
    dr = ImageDraw.Draw(im)
    iy, ix = np.nonzero(grid.occ)
    for a, b in zip(ix, iy):
        x, y = grid.x0 + a * grid.res, grid.y0 + b * grid.res
        (u0, v1), (u1, v0) = to_px(x, y), to_px(x + grid.res, y + grid.res)
        dr.rectangle([u0, v0, u1, v1], fill=WALL)
    return im


def frame(base, pose, ranges, people, title) -> Image.Image:
    im = base.copy()
    dr = ImageDraw.Draw(im)
    ox, oy, _, yaw, _ = pose
    u, v = to_px(ox, oy)
    r = RANGE * PX
    dr.ellipse([u - r, v - r, u + r, v + r], outline=PERSON, width=2)
    ang = yaw - math.pi + 2 * math.pi * np.arange(len(ranges)) / len(ranges)
    hit = ranges < MAX_RANGE - 1e-3
    hx, hy = ox + ranges * np.cos(ang), oy + ranges * np.sin(ang)
    for x, y in zip(hx[hit], hy[hit]):
        dr.line([u, v, *to_px(x, y)], fill=RAY, width=1)
    for x, y in zip(hx[hit], hy[hit]):
        a, b = to_px(x, y)
        dr.ellipse([a - 2.5, b - 2.5, a + 2.5, b + 2.5], fill=HIT)
    for _, x, y in people:
        a, b = to_px(x, y)
        dr.line([u, v, a, b], fill=PERSON, width=3)
        dr.ellipse([a - 9, b - 9, a + 9, b + 9], fill=PERSON, outline=PAPER, width=2)
    tip = (u + 16 * math.cos(yaw), v - 16 * math.sin(yaw))
    left = (u + 11 * math.cos(yaw + 2.5), v - 11 * math.sin(yaw + 2.5))
    right = (u + 11 * math.cos(yaw - 2.5), v - 11 * math.sin(yaw - 2.5))
    dr.polygon([tip, left, right], fill=ROBOT, outline=INK)
    f, small = font(22), font(18)
    dr.rectangle([0, 0, im.width, 38], fill=PAPER)
    dr.text((10, 19), title, font=f, fill=INK, anchor="lm")
    x = im.width - 10
    for text, color in (("보인 사람 (7 m 안)", PERSON), ("Hotdog1", ROBOT), ("광선이 맞은 점", HIT), ("벽 · 가구", WALL)):
        tw = dr.textlength(text, font=small)
        dr.text((x - tw, 19), text, font=small, fill=INK, anchor="lm")
        dr.ellipse([x - tw - 22, 11, x - tw - 6, 27], fill=color)
        x -= tw + 36
    return im


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--start", type=float, default=226.0, help="gif 의 시작 (모의 시간, s)")
    ap.add_argument("--seconds", type=float, default=8.0)
    ap.add_argument("--still", type=float, default=235.1, help="people_tracker.png 의 시각")
    args = ap.parse_args()
    z = np.load(WORK / "perception" / "lidar.npz")
    t, pose, ranges = z["t"], z["pose"], z["ranges"]
    people = [json.loads(p) for p in z["people"]]
    scene = make_scene(lamp_shadows=False, seed=1)
    grids = build_grids(scene.model, scene.data, scene.cfg)
    out = ASSETS / "perception"
    i0, i1 = int(np.searchsorted(t, args.start)), int(np.searchsorted(t, args.start + args.seconds))
    floor = int(pose[i0, 4])
    base = base_map(grids[floor])
    tmp = WORK / "perception" / "lidar.mp4"
    w, h = base.size[0] // 2 * 2, base.size[1] // 2 * 2
    video = Mp4(tmp, w, h, 10, crf=18)
    for i in range(i0, i1):
        im = frame(base, pose[i], ranges[i], people[i], f"Hotdog1 라이다 · {floor}층 · 실제 속도")
        video.write(im.crop((0, 0, w, h)))
    video.close()
    # 선과 점뿐인 단색 그림이라 디더링 없이 적은 색으로 줄인다 (720 px, 10 fps)
    vf = ("fps=10,scale=720:-2:flags=lanczos,split[a][b];[a]palettegen=max_colors=24:stats_mode=diff[p];"
          "[b][p]paletteuse=dither=none:diff_mode=rectangle")
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", str(tmp), "-filter_complex", vf, str(out / "lidar.gif")], check=True)
    print("lidar.gif", round((out / "lidar.gif").stat().st_size / 1e6, 2), "MB", f"({t[i0]:.1f} ~ {t[i1 - 1]:.1f} s, {floor}층)")
    k = int(np.searchsorted(t, args.still))
    fl = int(pose[k, 4])
    im = frame(base if fl == floor else base_map(grids[fl]), pose[k], ranges[k], people[k],
               f"사람 추적 · {fl}층 · {t[k]:.1f}초")
    im.save(out / "people_tracker.png")
    dist = [round(math.hypot(x - pose[k, 0], y - pose[k, 1]), 2) for _, x, y in people[k]]
    print("people_tracker.png", im.size, f"t={t[k]:.2f} s  {fl}층  보인 사람 {len(people[k])}명 거리 {dist} m  "
          f"맞은 광선 {int((ranges[k] < MAX_RANGE - 1e-3).sum())}/360")
    sys.stdout.flush()
    os._exit(0)


if __name__ == "__main__":
    main()
