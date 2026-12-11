#!/usr/bin/env python3
"""데모 영상의 재료를 찍는다: 임무를 한 번 돌리면서 드론과 Go2 두 대의 카메라를 저마다의 영상 파일로 남긴다.

    .venv/bin/python scripts/demo_record.py --seed 1 --dir build/demo | tee build/demo/cams.log

찍는 것 (모두 실제 속도, 초당 30장):

    drone_front.mp4    드론 앞 카메라 (외벽을 훑는 카메라)
    drone_view.mp4     드론을 뒤에서 비추는 카메라
    hotdog1_body.mp4   Hotdog1 의 몸체 정면 카메라        hotdog1_chase.mp4   Hotdog1 을 뒤에서 따라가는 추적 카메라
    hotdog2_body.mp4   Hotdog2 의 몸체 정면 카메라        hotdog2_chase.mp4   Hotdog2 를 뒤에서 따라가는 추적 카메라
    cams.json          영상마다 첫 장면의 모의 시각 (잘라 붙일 때 사건의 시각을 영상의 시각으로 바꾸는 데 쓴다)

드론의 영상은 정찰을 마치고 --drone-tail 초 뒤까지, 로봇의 영상은 정찰이 끝나기 --robot-lead 초 전부터 임무가 끝날 때까지다.
사건 기록은 표준 출력으로 나온다 (scripts/mission.py 와 같은 줄). 잘라 붙이기는 scripts/make_demo.py 가 한다.
임무 자체는 scripts/mission.py --seed N 과 같다 (드론 정찰 → 층 나누기 → Go2 두 대, 카메라 감지).
"""

import argparse
import json
import math
import os
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import mujoco
import numpy as np

from hotdog.mission.report import print_summary, succeeded
from hotdog.mission.scout import ScoutRunner, print_scout_summary
from hotdog.mission.team import Team
from hotdog.mission.water import DROPS
from hotdog.render import FilamentRenderer
from hotdog.scene import make_scene

SCOUT_LIMIT = 120.0


class Stream:
    """카메라 하나의 영상 파일. frame(rgb) 을 부를 때마다 한 장이 들어간다."""

    def __init__(self, path: Path, width: int, height: int, fps: int, crf: int):
        self.path, self.t0, self.frames = path, None, 0
        self.proc = subprocess.Popen(
            ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{width}x{height}",
             "-r", str(fps), "-i", "-", "-c:v", "libx264", "-preset", "veryfast", "-pix_fmt", "yuv420p",
             "-crf", str(crf), str(path)], stdin=subprocess.PIPE)

    def frame(self, rgb: np.ndarray, t: float):
        if self.t0 is None:
            self.t0 = t
        self.proc.stdin.write(rgb.tobytes())
        self.frames += 1

    def close(self):
        self.proc.stdin.close()
        self.proc.wait()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seed", type=int, default=1, help="화재 시나리오의 씨앗")
    ap.add_argument("--dir", type=Path, default=Path("build/demo"), help="영상을 둘 곳")
    ap.add_argument("--size", default="800x450", help="영상 하나의 크기 (가로x세로)")
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--crf", type=int, default=18, help="압축 품질 (작을수록 좋고 크다)")
    ap.add_argument("--drone-tail", type=float, default=12.0, help="정찰을 마친 뒤 드론을 더 찍는 시간 (초)")
    ap.add_argument("--robot-lead", type=float, default=6.0, help="정찰이 끝나기 전부터 로봇을 찍는 시간 (초)")
    ap.add_argument("--timeout", type=float, default=0.0, help="모의 시간 한도 (초). 0 이면 층마다 15분")
    args = ap.parse_args()
    width, height = (int(v) for v in args.size.lower().split("x"))
    args.dir.mkdir(parents=True, exist_ok=True)

    scene = make_scene(classic=False, lamp_shadows=False, spawn="entrance", water_drops=DROPS, seed=args.seed, robots=2)
    team = Team(scene, verbose=True, detector="camera")
    m, d = scene.model, scene.data
    sc = scene.scenario
    print(f"화재 층: {', '.join(f'{f}층' for f in sc.fire_floors)} (seed {sc.seed})  불 {len(sc.fires)}곳, "
          f"사람 {len(sc.people)}명", flush=True)
    renderer = FilamentRenderer(m, width, height)
    drone = scene.drone
    views = [scene.view(i) for i in range(len(scene.robots))]

    def stream(name):
        return Stream(args.dir / f"{name}.mp4", width, height, args.fps, args.crf)

    drone_streams = {"front": stream("drone_front"), "view": stream("drone_view")}
    robot_streams = [{"body": stream(f"hotdog{i + 1}_body"), "chase": stream(f"hotdog{i + 1}_chase")}
                     for i in range(len(views))]
    follow = mujoco.MjvCamera()                 # 드론을 뒤 위에서 비춘다. 방향은 드론이 보는 쪽을 천천히 따라간다
    follow.distance, follow.elevation = 2.3, -16.0
    heading = [None]

    def drone_frame(t):
        drone_streams["front"].frame(renderer.render(d, drone.front_cam), t)
        rot = d.xmat[drone.body].reshape(3, 3)
        yaw = math.degrees(math.atan2(rot[1, 0], rot[0, 0]))
        if heading[0] is None:
            heading[0] = yaw
        heading[0] += 0.06 * ((yaw - heading[0] + 180.0) % 360.0 - 180.0)
        follow.lookat[:] = d.xpos[drone.body]
        follow.azimuth = heading[0] + 22.0               # 조금 비껴서 보아야 기체의 모양이 보인다
        drone_streams["view"].frame(renderer.render(d, follow, update=False), t)

    def robot_frame(t):
        first = True
        for v, s in zip(views, robot_streams):
            s["body"].frame(renderer.render(d, v.robot.body_cam, update=first), t)
            v.chase.update(d)
            s["chase"].frame(renderer.render(d, v.chase.name, update=False), t)
            first = False

    state = {"next": 0.0, "drone_until": math.inf, "robots_from": math.inf}

    def step():
        scout.control()
        team.control()
        scene.step()
        if d.time + 1e-9 < state["next"]:
            return
        state["next"] += 1.0 / args.fps
        team.animator.update(d.time)
        if d.time <= state["drone_until"]:
            drone_frame(d.time)
        if d.time >= state["robots_from"]:
            robot_frame(d.time)

    t0 = time.time()
    scout = ScoutRunner(scene, animator=team.animator, verbose=True)
    scout.start()
    # 정찰이 언제 끝날지는 미리 모른다. 로봇 영상은 정찰 진행률로 어림해 조금 일찍 켠다 (출입구 앞에 서 있는 모습)
    while not scout.scan_done and d.time < SCOUT_LIMIT:
        if state["robots_from"] == math.inf and scout.progress >= 0.9:
            state["robots_from"] = d.time
        step()
    state["drone_until"] = d.time + args.drone_tail
    state["robots_from"] = min(state["robots_from"], d.time)
    found = scout.fire_floors()
    team.set_targets(found)
    print(f"수색할 층: {', '.join(f'{f}층' for f in team.targets)}", flush=True)
    t_mission = d.time
    limit = t_mission + (args.timeout or (900.0 * len(team.targets) + 60.0 * team.targets[-1]))
    team.start()
    while not team.finished and d.time < limit:
        step()
    t_end = d.time
    for _ in range(int(4.0 / m.opt.timestep)):          # 끝난 모습을 4초 더 담는다
        step()
    wall = time.time() - t0
    times = {}
    for name, s in [("drone_front", drone_streams["front"]), ("drone_view", drone_streams["view"])] + \
            [(f"hotdog{i + 1}_{k}", s) for i, r in enumerate(robot_streams) for k, s in r.items()]:
        s.close()
        times[name] = {"t0": s.t0, "frames": s.frames}
    (args.dir / "cams.json").write_text(json.dumps({"fps": args.fps, "size": [width, height], "seed": args.seed,
                                                    "streams": times}, indent=2))
    renderer.close()
    s = team.summary()
    s["mission_time"] = float(t_end - t_mission)
    s["scout"] = scout.summary()
    s["scout"]["drone_height"] = float(drone.pos(d)[2])
    scout.close()
    team.close()
    print_scout_summary(s["scout"], scene.cfg.floors)
    print_summary(s, wall)
    (args.dir / "cams_result.json").write_text(json.dumps(s, ensure_ascii=False, indent=2))
    ok = succeeded(s) and not s["scout"]["fire_floors_missed"]
    print("성공" if ok else "실패", flush=True)
    sys.stdout.flush()
    os._exit(0 if ok else 1)


if __name__ == "__main__":
    main()
