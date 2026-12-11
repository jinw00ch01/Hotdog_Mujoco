#!/usr/bin/env python3
"""건물 계단을 조금씩 다른 조건으로 여러 번 오르내려, 넘어지거나 선 채로 굳는 일이 얼마나 나는지 센다 (.venv).

    python scripts/stair_soak.py                         # 32번, 한 번에 1층 → 10층 → 1층
    python scripts/stair_soak.py --trials 200 --jobs 16
    python scripts/stair_soak.py --policy 다른정책.npz --no-unstick

한두 번 올라 보는 것(walk_test.py)으로는 드물게 나는 일이 드러나지 않는다. 물리가 결정적이라 같은 자리에서 같은
속도로 출발하면 매번 같은 걸음이 나오므로, 출발 자리 · 방향 · 걷는 속도를 조금씩 바꿔 가며 여러 번 돌린다.

굳음: 가라는 명령이 있는데 3초 동안 5 cm 도 못 가고 돌지도 않은 것. 그 뒤 1초 동안 서 있으라고 했다가 이어 간다
(임무와 같은 복구).
굳은 동안의 관절 속도도 적는다 (0 에 가까우면 조각상처럼 선 것, 크면 제자리에서 버둥거린 것).
넘어지거나 굳은 일이 한 번도 없으면 0, 있으면 1 로 끝난다.
"""

import argparse
import math
import multiprocessing as mp
import os
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import mujoco
import numpy as np

FREEZE_WINDOW = 3.0        # 이 시간 동안 (s)
FREEZE_DIST = 0.05         # 이만큼도 못 가면 굳은 것 (m)
UNSTICK_TIME = 1.0         # 굳으면 이만큼 서 있다가 다시 간다 (s)
STATUE_SPEED = 0.05        # 굳은 동안 관절 속도 평균이 이보다 작으면 "조각상" (rad/s)
TURN_ARM = 0.2             # 제자리에서 1 rad 돈 것을 이만큼 간 것으로 친다 (m/rad)

_scene = None              # 일꾼 프로세스마다 장면을 한 번만 만든다


def _init(policy: str, unstick: bool):
    global _scene
    from hotdog.control.walk import WalkController, WalkPolicy
    from hotdog.scene import make_scene

    scene = make_scene(hazards=False, classic=True, lamp_shadows=False, spawn="stairs")
    ctl = WalkController(scene.robot, WalkPolicy(policy))
    if not unstick and hasattr(ctl, "unstick"):
        ctl.unstick = False
    _scene = (scene, ctl, scene.data.qpos.copy())


def yaw_of(q) -> float:
    w, x, y, z = q
    return float(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def _trial(job: tuple) -> dict:
    """한 번: 계단 앞에서 floors 개 층을 오르고 (down 이면) 다시 내려온다."""
    from hotdog.control.route import RouteFollower, stair_route

    seed, index, floors, down, timeout, speeds = job
    scene, ctl, qpos0 = _scene
    m, d, robot, cfg = scene.model, scene.data, scene.robot, scene.cfg
    rng = np.random.default_rng([seed, index])
    q = robot.base_qadr
    mujoco.mj_resetData(m, d)
    d.qpos[:] = qpos0
    d.qpos[q:q + 2] += rng.uniform(-1, 1, 2) * (0.15, 0.12)
    yaw = rng.uniform(-0.4, 0.4)
    d.qpos[q + 3:q + 7] = (math.cos(yaw / 2), 0, 0, math.sin(yaw / 2))
    mujoco.mj_forward(m, d)
    ctl.reset()
    speed = float(rng.uniform(*speeds))
    base = m.body(robot.base_body).id
    out = dict(index=index, speed=speed, flights=0, fell=None, timeout=None, freezes=[], unsticks=0)

    legs = list(range(1, floors + 1)) + (list(range(-floors, 0)) if down else [])
    floor = 1
    for leg in legs:
        to = floor + (1 if leg > 0 else -1)
        route = RouteFollower(stair_route(cfg, floor, to), speed=speed)
        end = d.time + timeout
        trail = [(d.time, robot.base_pos(d).copy(), yaw_of(d.qpos[q + 3:q + 7]))]     # 0.5초마다의 자리와 방향
        hold_until, jv, jn = -1.0, 0.0, 0
        while not route.done:
            if d.time >= end:
                out["timeout"] = (floor, to)
                return out
            if d.time < hold_until:
                ctl.command[:] = 0.0
            else:
                ctl.command[:] = route.command(robot.base_pos(d), yaw_of(d.qpos[q + 3:q + 7]))
            ctl.step(d)
            mujoco.mj_step(m, d)
            if d.xmat[base][8] < 0.3:
                out["fell"] = (floor, to, round(d.time, 1))
                return out
            jv += float(np.abs(d.qvel[robot.leg_vadr]).mean())
            jn += 1
            if d.time - trail[-1][0] >= 0.5:
                trail.append((d.time, robot.base_pos(d).copy(), yaw_of(d.qpos[q + 3:q + 7])))
                keep = int(FREEZE_WINDOW / 0.5) + 1
                trail = trail[-keep:]
                # 제자리에서 도는 것(계단참, 맨 위층에서 돌아서기)은 굳은 것이 아니므로 돈 각도도 움직임으로 친다
                turned = abs(math.remainder(trail[-1][2] - trail[0][2], math.tau))
                moved = float(np.linalg.norm(trail[-1][1] - trail[0][1])) + TURN_ARM * turned
                if len(trail) == keep and d.time >= hold_until and moved < FREEZE_DIST and not route.done:
                    # 멈춘 구간의 뒤쪽 절반 동안의 관절 속도로 조각상인지 가린다
                    p = robot.base_pos(d)
                    out["freezes"].append(dict(floor=floor, to=to, t=round(d.time, 1), x=round(float(p[0]), 2),
                                               y=round(float(p[1]), 2), z=round(float(p[2]), 2),
                                               joint_speed=round(jv / max(jn, 1), 3), point=route.index))
                    hold_until = d.time + UNSTICK_TIME
                    trail = [(hold_until, p.copy(), yaw_of(d.qpos[q + 3:q + 7]))]
                jv, jn = 0.0, 0
        out["flights"] += 2
        floor = to
    out["unsticks"] = int(getattr(ctl, "unsticks", 0))
    return out


def main():
    from hotdog.control.walk import DEFAULT_POLICY

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--policy", type=Path, default=DEFAULT_POLICY)
    ap.add_argument("--trials", type=int, default=32)
    ap.add_argument("--floors", type=int, default=9, help="한 번에 오르는 층 수")
    ap.add_argument("--no-down", action="store_true", help="오르기만 한다")
    ap.add_argument("--jobs", type=int, default=min(16, os.cpu_count() or 1))
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--timeout", type=float, default=90.0, help="한 층에 주는 시간 (초)")
    ap.add_argument("--no-unstick", action="store_true", help="보행 제어기의 굳음 풀기를 끄고 잰다")
    ap.add_argument("--speed", type=float, nargs=2, default=(0.5, 0.7), metavar=("LO", "HI"), help="걷는 속도 범위 (m/s)")
    ap.add_argument("--json", type=Path, help="시험마다의 결과를 이 파일에 적는다")
    args = ap.parse_args()

    t0 = time.time()
    jobs = [(args.seed, i, args.floors, not args.no_down, args.timeout, tuple(args.speed)) for i in range(args.trials)]
    with mp.get_context("spawn").Pool(args.jobs, initializer=_init,
                                      initargs=(str(args.policy), not args.no_unstick)) as pool:
        results = []
        for r in pool.imap_unordered(_trial, jobs):
            results.append(r)
            for f in r["freezes"]:
                kind = "조각상" if f["joint_speed"] < STATUE_SPEED else "버둥거림"
                print(f"  {r['index']:3d}번  {f['floor']}층 → {f['to']}층  {f['t']:6.1f} s  ({f['x']}, {f['y']}, {f['z']})"
                      f"  경로 점 {f['point']}  관절 속도 {f['joint_speed']:.3f} rad/s  {kind}", flush=True)
            if r["fell"]:
                print(f"  {r['index']:3d}번  넘어짐 {r['fell']}", flush=True)
            if r["timeout"]:
                print(f"  {r['index']:3d}번  시간 초과 {r['timeout']}", flush=True)
    if args.json:
        import json
        args.json.write_text(json.dumps(sorted(results, key=lambda r: r["index"]), ensure_ascii=False, indent=1))
    flights = sum(r["flights"] for r in results)
    freezes = [f for r in results for f in r["freezes"]]
    statues = sum(1 for f in freezes if f["joint_speed"] < STATUE_SPEED)
    falls = sum(1 for r in results if r["fell"])
    timeouts = sum(1 for r in results if r["timeout"])
    unsticks = sum(r["unsticks"] for r in results)
    print(f"{args.policy.name}: {len(results)}번, 계단 구간 {flights}개  넘어짐 {falls}  시간 초과 {timeouts}"
          f"  굳음 {len(freezes)} (조각상 {statues}, 버둥거림 {len(freezes) - statues})"
          f"  제어기가 푼 횟수 {unsticks}  실제 {time.time() - t0:.0f}초")
    sys.stdout.flush()
    os._exit(0 if not (falls or timeouts or freezes) else 1)


if __name__ == "__main__":
    main()
