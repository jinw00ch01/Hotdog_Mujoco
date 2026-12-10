#!/usr/bin/env python3
"""학습한 보행 정책을 건물 장면에서 창 없이 시험한다 (.venv 로 실행, PyTorch 필요 없음).

    python scripts/walk_test.py                      # 1층 계단 앞에서 2층까지 올라가기
    python scripts/walk_test.py --floors 3           # 1층에서 4층까지
    python scripts/walk_test.py --start 3 --down     # 3층에서 2층으로 내려가기
    python scripts/walk_test.py --lobby              # 로비 평지에서 앞/옆/회전 명령 따라가기
    python scripts/walk_test.py --video out.mp4      # 추적 카메라 영상 저장 (ffmpeg 필요)

넘어졌는지, 몇 층까지 갔는지, 걸린 시간을 출력하고 성공하면 0, 실패하면 1 로 끝난다.
"""

import argparse
import os
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import mujoco
import numpy as np

from hotdog.control.route import RouteFollower, stair_route
from hotdog.control.walk import DEFAULT_POLICY, WalkController, WalkPolicy
from hotdog.scene import make_scene


def yaw_of(q):
    w, x, y, z = q
    return float(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


class Video:
    def __init__(self, scene, path: Path, width=960, height=540, fps=30):
        from hotdog.render import FilamentRenderer

        self.scene, self.fps = scene, fps
        self.renderer = FilamentRenderer(scene.model, width, height)
        self.proc = subprocess.Popen(
            ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{width}x{height}",
             "-r", str(fps), "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "23", str(path)],
            stdin=subprocess.PIPE)
        self.next_t = 0.0

    def maybe_frame(self, data):
        if data.time + 1e-9 < self.next_t:
            return
        self.next_t += 1.0 / self.fps
        self.scene.chase.update(data)
        self.proc.stdin.write(self.renderer.render(data, self.scene.chase.name).tobytes())

    def close(self):
        self.proc.stdin.close()
        self.proc.wait()
        self.renderer.close()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--policy", type=Path, default=DEFAULT_POLICY)
    ap.add_argument("--start", type=int, default=1, help="시작 층")
    ap.add_argument("--floors", type=int, default=1, help="오르거나 내려갈 층 수")
    ap.add_argument("--down", action="store_true")
    ap.add_argument("--lobby", action="store_true", help="계단 대신 로비 평지에서 명령 따라가기")
    ap.add_argument("--speed", type=float, default=0.6)
    ap.add_argument("--timeout", type=float, default=40.0, help="한 층에 주는 시간 (초)")
    ap.add_argument("--no-hazards", action="store_true")
    ap.add_argument("--video", type=Path)
    args = ap.parse_args()

    spawn = "lobby" if args.lobby else ("stairs" if args.start == 1 else f"{args.start}f")
    scene = make_scene(hazards=not args.no_hazards, classic=args.video is None, lamp_shadows=False, spawn=spawn)
    m, d, robot, cfg = scene.model, scene.data, scene.robot, scene.cfg
    ctl = WalkController(robot, WalkPolicy(args.policy))
    video = Video(scene, args.video) if args.video else None
    q = robot.base_qadr
    up_body = m.body("go2/base").id

    def run(seconds, command_fn):
        """seconds 동안 진행. 넘어지면 False."""
        end = d.time + seconds
        while d.time < end:
            cmd = command_fn()
            if cmd is None:
                return True
            ctl.command[:] = cmd
            ctl.step(d)
            mujoco.mj_step(m, d)
            if video:
                video.maybe_frame(d)
            if d.xmat[up_body][8] < 0.3:
                return False
        return True

    t0 = time.time()
    ok = True
    if args.lobby:
        p0 = robot.base_pos(d).copy()
        for name, cmd, secs in (("서 있기", (0, 0, 0), 2), ("앞으로 0.8 m/s", (0.8, 0, 0), 4),
                                ("뒤로 0.5 m/s", (-0.5, 0, 0), 3), ("왼쪽 옆걸음 0.4 m/s", (0, 0.4, 0), 3),
                                ("왼쪽 회전 1 rad/s", (0, 0, 1.0), 3)):
            pa, ya = robot.base_pos(d).copy(), yaw_of(d.qpos[q + 3:q + 7])
            ok = run(secs, lambda c=cmd: np.array(c, dtype=float))
            pb, yb = robot.base_pos(d), yaw_of(d.qpos[q + 3:q + 7])
            dy = np.remainder(yb - ya + np.pi, 2 * np.pi) - np.pi
            rot = np.array([[np.cos(ya), np.sin(ya)], [-np.sin(ya), np.cos(ya)]])
            local = rot @ (pb - pa)[:2]
            # 첫 0.5 초는 속도가 붙는 시간이라 빼고 평균 속도를 어림한다
            print(f"{name:>18s}: 몸 기준 이동 앞 {local[0]:+.2f} m, 옆 {local[1]:+.2f} m, 회전 {np.degrees(dy):+.0f}도 "
                  f"({secs} 초){'' if ok else '  넘어짐'}", flush=True)
            if not ok:
                break
        print(f"전체 이동 {np.linalg.norm((robot.base_pos(d) - p0)[:2]):.2f} m")
    else:
        step = -1 if args.down else 1
        floor = args.start
        for k in range(args.floors):
            to = floor + step
            if not 1 <= to <= cfg.floors:
                break
            route = RouteFollower(stair_route(cfg, floor, to), speed=args.speed)
            t_floor = d.time

            def cmd():
                if route.done:
                    return None
                return route.command(robot.base_pos(d), yaw_of(d.qpos[q + 3:q + 7]))

            ok = run(args.timeout, cmd) and route.done
            z = robot.base_pos(d)[2] - cfg.floor_z(to)
            reached = route.done and abs(z - 0.3) < 0.25
            print(f"{floor}층 → {to}층: {'도착' if reached else '실패'}  ({d.time - t_floor:.1f} 초, "
                  f"경로 점 {route.index}/{len(route.points)}, 바닥에서 몸통 높이 {z:.2f} m)", flush=True)
            ok = ok and reached
            if not ok:
                break
            floor = to
    if video:
        video.close()
        print(f"영상: {args.video}")
    print(f"모의 시간 {d.time:.1f} 초, 실제 {time.time() - t0:.1f} 초, {'성공' if ok else '실패'}", flush=True)
    sys.stdout.flush()
    os._exit(0 if ok else 1)


if __name__ == "__main__":
    main()
