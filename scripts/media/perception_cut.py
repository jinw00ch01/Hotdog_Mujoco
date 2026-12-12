#!/usr/bin/env python3
"""perception_record.py 가 찍은 영상에서 README 용 구간을 잘라 gif · mp4 로 만든다 (.venv 로 실행).

    ../../.venv/bin/python perception_cut.py            # docs/assets/perception/{hotdog,drone}_detect.{gif,mp4}
    ../../.venv/bin/python perception_cut.py --find     # frames.jsonl 에서 불 · 연기 · 사람이 함께 보이는 구간을 찾아 적는다

시각은 모두 모의 시간(초)이다. 영상은 실제 속도 그대로다 (Body 카메라 20 fps, 드론 카메라 30 fps 로 찍은 것).
"""

import argparse
import json
import subprocess

import numpy as np

from common import ASSETS, WORK, fit_gif, recode

SRC = WORK / "perception"
OUT = ASSETS / "perception"
TRIES = ((800, 12, 128), (720, 12, 96), (640, 12, 96), (640, 10, 80), (640, 10, 64), (560, 10, 64), (480, 10, 64))


def rows():
    return [json.loads(line) for line in open(SRC / "frames.jsonl")]


def find(seconds=10.0, fps=20):
    data = rows()
    n = int(seconds * fps)
    for name in ("hotdog1", "hotdog2"):
        fr = [r for r in data if r["stream"] == name]
        t = np.array([r["t"] for r in fr])
        kinds = [{s["kind"] for s in r["seen"]} for r in fr]
        all3 = np.convolve([float(k == {0, 1, 2}) for k in kinds], np.ones(n), "valid")
        spray = np.convolve([float(r["spray"]) for r in fr], np.ones(n), "valid")
        fire = np.array([min([s["distance"] for s in r["seen"] if s["kind"] == 0], default=np.nan) for r in fr])
        used = []
        for i in np.argsort(-(all3 + 0.2 * np.minimum(spray, 60))):
            if all(abs(i - u) > 1.5 * n for u in used):
                used.append(i)
                print(f"{name}  {t[i]:6.1f} ~ {t[i + n - 1]:6.1f} s  {fr[i]['floor']}층  셋 다 보인 장면 {all3[i]:.0f}/{n}  "
                      f"물 쏜 장면 {spray[i]:.0f}  불까지 {np.nanmax(fire[i:i + n]):.1f} → {np.nanmin(fire[i:i + n]):.1f} m")
            if len(used) >= 4:
                break


def first_time(stream: str) -> float:
    for line in open(SRC / "frames.jsonl"):
        r = json.loads(line)
        if r["stream"] == stream:
            return r["t"]
    raise KeyError(stream)


def concat(parts, dst, crf=24):
    """parts: (영상, 시작, 길이) 들을 차례로 이어 붙인다 (같은 크기 · fps)."""
    args, graph = [], ""
    for i, (src, start, seconds) in enumerate(parts):
        args += ["-ss", f"{start:.3f}", "-t", f"{seconds:.3f}", "-i", str(src)]
        graph += f"[{i}:v]"
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", *args, "-filter_complex", f"{graph}concat=n={len(parts)}:v=1[v]",
                    "-map", "[v]", "-an", "-c:v", "libx264", "-preset", "slow", "-pix_fmt", "yuv420p", "-movflags",
                    "+faststart", "-crf", str(crf), str(dst)], check=True)
    return round(dst.stat().st_size / 1e6, 2)


def hotdog(robot: str, start: float, seconds: float, lead: float, tail: float):
    t0 = first_time(robot)
    src = SRC / f"{robot}.mp4"
    print("hotdog_detect.mp4", recode(src, OUT / "hotdog_detect.mp4", crf=25, start=start - lead - t0, duration=seconds + lead + tail), "MB",
          f"({start - lead:.1f} ~ {start + seconds + tail:.1f} s)")
    print("hotdog_detect.gif", fit_gif(src, OUT / "hotdog_detect.gif", start=start - t0, duration=seconds, limit=3.9,
                                     tries=((640, 10, 48), (640, 8, 48), (640, 8, 32))), f"({start:.1f} ~ {start + seconds:.1f} s)")


def drone(front, down, scan_end: float):
    t0 = first_time("drone")
    f, d = SRC / "drone_front.mp4", SRC / "drone_down.mp4"
    whole = [(f, 0.0, front[1] - t0), (d, front[1] - t0, down[1] - front[1]), (f, down[1] - t0, scan_end - down[1])]
    print("drone_detect.mp4", concat(whole, OUT / "drone_detect.mp4", crf=31), "MB",
          f"(앞 {t0:.1f} ~ {front[1]:.1f}, 아래 {front[1]:.1f} ~ {down[1]:.1f}, 앞 {down[1]:.1f} ~ {scan_end:.1f} s)")
    tmp = SRC / "drone_gif.mp4"
    concat([(f, front[0] - t0, front[1] - front[0]), (d, down[0] - t0, down[1] - down[0])], tmp, crf=18)
    print("drone_detect.gif", fit_gif(tmp, OUT / "drone_detect.gif", limit=3.4, tries=((640, 10, 48), (640, 8, 48), (640, 8, 32))),
          f"(앞 {front[0]:.1f} ~ {front[1]:.1f} s, 아래 {down[0]:.1f} ~ {down[1]:.1f} s)")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--find", action="store_true")
    ap.add_argument("--robot", default="hotdog2")
    ap.add_argument("--start", type=float, default=286.0, help="Body 카메라 gif 의 시작 (불 · 연기 · 사람이 함께 보이고 불로 걸어가는 구간)")
    ap.add_argument("--seconds", type=float, default=8.5)
    ap.add_argument("--lead", type=float, default=6.5, help="mp4 는 gif 보다 이만큼 앞에서 시작한다")
    ap.add_argument("--tail", type=float, default=7.0, help="mp4 는 gif 보다 이만큼 뒤에 끝난다")
    ap.add_argument("--front", type=float, nargs=2, default=(8.8, 12.9), help="드론 gif: 앞 카메라 구간 (상승하며 외벽을 훑는다)")
    ap.add_argument("--down", type=float, nargs=2, default=(16.2, 19.6), help="드론 gif: 아래 카메라 구간 (옥상 위)")
    ap.add_argument("--scan-end", type=float, default=34.5, help="드론 mp4 의 끝 (정찰 끝)")
    args = ap.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    if args.find:
        find()
    else:
        hotdog(args.robot, args.start, args.seconds, args.lead, args.tail)
        drone(args.front, args.down, args.scan_end)
