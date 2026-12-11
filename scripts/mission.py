#!/usr/bin/env python3
"""화재 수색 · 진압 임무를 창 없이 처음부터 끝까지 돌린다 (.venv 로 실행).

    python scripts/mission.py                    # 2~3개 층에 무작위로 불. 드론이 찾은 층을 Go2 두 대가 나눠 맡는다
    python scripts/mission.py --robots 1         # Go2 한 대가 다 한다
    python scripts/mission.py --seed 1           # 같은 씨앗이면 같은 층에 같은 불 (씨앗 1 은 6층과 8층)
    python scripts/mission.py --no-scout         # 드론 없이, 시나리오가 아는 화재 층으로 바로 간다
    python scripts/mission.py --scenario all     # 모든 층에 불이 두세 곳씩. 드론 없이 1층부터 10층까지 다 수색한다
    python scripts/mission.py --scenario all --floors 2     # 2층까지만
    python scripts/mission.py --targets 3 5      # 수색할 층을 직접 정한다 (드론 없이)
    python scripts/mission.py --no-return        # 꼭대기 층에서 끝낸다
    python scripts/mission.py --map out.png      # 층마다 지도 위에 지나간 길을 그린 그림
    python scripts/mission.py --video out.mp4    # 추적 카메라 영상, 실제 속도 (ffmpeg 필요, --video-speed 4 는 4배속).
                                                 # 두 대면 화면을 둘로 나눠 같이 담는다 (--video-robot 1 은 Hotdog1 만)
    python scripts/mission.py --detector truth   # 로봇은 카메라 그림 대신 정답 위치로 감지 (드론은 늘 카메라 그림으로 본다)

먼저 정찰 드론이 건물 남쪽 외벽을 1층부터 옥상까지 훑어 불이 난 층을 찾는다 (hotdog/mission/scout.py. 35초쯤).
그동안 로봇은 출입구 앞에 서 있다가, 드론이 알려 준 층으로 간다. 드론은 그 뒤로도 건물 앞에 떠서 지켜본다.
로봇이 두 대(Hotdog1, Hotdog2)면 찾은 층을 나눠 맡는다 (hotdog/mission/team.py). 가장 높은 층을 맡은 Hotdog1 이 먼저
출발하고, 계단은 한 구간에 한 대씩 쓰며, 마주 오면 한쪽이 층 안에서 기다린다.
로봇은 수색할 층까지 계단으로 올라가서 방과 로비를 돌며 둘러보고, 불을 보면 다가가서
물대포로 끄고, 사람을 보면 위치를 알리고, 다 본 층은 계단으로 다음 층에 간다. 계단 앞에서는 위쪽 계단참을 올려다보고
불이 있으면 끄고 나서 올라간다. 임무 상태기계와 경로 계획은 C++ (cpp/) 이다.
불 · 연기 · 사람은 Body 카메라 그림에서 찾는다 (hotdog/perception/camera.py).
끝나면 결과를 견줘 보고, 드론이 화재 층을 빠짐없이 찾았고 로봇이 모든 불을 끄고 모든 사람을 찾았으면 0, 아니면 1 로 끝난다.
"""

import argparse
import json
import os
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import mujoco

from hotdog.mission.report import print_summary, succeeded
from hotdog.mission.team import Team
from hotdog.mission.water import DROPS
from hotdog.scene import make_scene

SCOUT_LIMIT = 120.0      # 드론 정찰이 이보다 오래 걸리면 그만 기다린다 (모의 시간, 초)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--floors", type=int, default=0, help="이 층까지만 간다 (0 이면 꼭대기까지)")
    ap.add_argument("--seed", type=int, help="화재 시나리오의 씨앗 (같으면 같은 층에 같은 불. 없으면 매번 다르다)")
    ap.add_argument("--scenario", default="random", choices=["random", "all"],
                    help="random: 2~3개 층에 불 (기본). all: 모든 층에 불이 두세 곳씩 있는 예전 시나리오")
    ap.add_argument("--targets", type=int, nargs="*", help="수색할 층 (기본: 드론이 찾은 화재 층)")
    ap.add_argument("--robots", type=int, default=2, choices=[1, 2], help="Go2 의 수 (기본 2: 층을 나눠 맡는다)")
    ap.add_argument("--no-scout", action="store_true",
                    help="드론 정찰 없이 시나리오가 아는 화재 층을 수색한다 (--scenario all 과 --targets 는 늘 드론 없이)")
    ap.add_argument("--no-movers", action="store_true",
                    help="움직이는 사람 없이 (불과 제자리 사람만 있는 9단계까지의 시나리오)")
    ap.add_argument("--no-return", action="store_true", help="다 끝난 뒤 출입구로 돌아오지 않는다")
    ap.add_argument("--speed", type=float, default=0.0, help="걷는 속도 m/s (0 이면 기본값)")
    ap.add_argument("--timeout", type=float, default=0.0, help="모의 시간 한도 (초). 0 이면 층마다 15분")
    ap.add_argument("--map", type=Path, help="지나간 길을 그린 그림 파일")
    ap.add_argument("--map-floors", type=int, nargs="*", help="그림에 넣을 층 (기본: 수색한 모든 층)")
    ap.add_argument("--map-scale", type=int, default=4, help="격자 한 칸(10 cm)을 그림의 몇 픽셀로")
    ap.add_argument("--video", type=Path, help="추적 카메라 영상 파일")
    ap.add_argument("--video-speed", type=float, default=1.0,
                    help="영상 빨리 감기 배수 (1 이면 실제 속도, 4 면 4배속이고 화면에 x4 라고 적힌다)")
    ap.add_argument("--video-size", default="960x540", help="영상 크기 (가로x세로)")
    ap.add_argument("--video-robot", type=int, default=0,
                    help="영상에 담을 로봇 (1 또는 2). 0 이면 모든 로봇을 화면을 나눠 같이 담는다")
    ap.add_argument("--json", type=Path, help="결과 요약을 JSON 으로 저장")
    ap.add_argument("--detector", default="camera", choices=["camera", "truth"],
                    help="camera: Body 카메라 그림에서 찾는다 (기본). truth: 정답 위치에서 가림만 따진다")
    ap.add_argument("--quiet", action="store_true")
    args = ap.parse_args()

    filament = args.video is not None or args.detector == "camera"
    scene = make_scene(classic=not filament, lamp_shadows=False, spawn="entrance", water_drops=DROPS,
                       scenario=None if args.scenario == "random" else args.scenario, seed=args.seed,
                       robots=args.robots, movers=not args.no_movers)
    team = Team(scene, top_floor=args.floors or None, return_home=not args.no_return,
                walk_speed=args.speed or None, verbose=not args.quiet, detector=args.detector)
    if args.targets is not None:
        team.set_targets(args.targets)
    sc = scene.scenario
    if sc.fire_floors:
        print(f"화재 층: {', '.join(f'{f}층' for f in sc.fire_floors)} (seed {sc.seed})  "
              f"불 {len(sc.fires)}곳 (큰불 {sum(f.big for f in sc.fires)}, 계단 {sum(f.stairs for f in sc.fires)}), "
              f"사람 {len(sc.people)}명", flush=True)
    video = None
    if args.video:
        from hotdog.render import ChaseVideo
        width, height = (int(v) for v in args.video_size.lower().split("x"))
        video = ChaseVideo(scene.view(max(args.video_robot, 1) - 1), args.video, width=width, height=height,
                           speed=args.video_speed, split=args.video_robot == 0)
    m, d = scene.model, scene.data

    def step():
        """물리 스텝 하나: 드론과 로봇의 제어를 먼저 하고 한 번만 밟는다."""
        if scout:
            scout.control()
        team.control()
        scene.step()
        if video:
            team.animator.update(d.time)
            video.maybe_frame(d)

    t0 = time.time()
    scout = None
    if not args.no_scout and args.scenario == "random" and args.targets is None and scene.drone is not None:
        from hotdog.mission.scout import ScoutRunner
        scout = ScoutRunner(scene, animator=team.animator, verbose=not args.quiet)
        scout.start()
        while not scout.scan_done and d.time < SCOUT_LIMIT:
            step()                              # 로봇은 그동안 출입구 앞에 서 있다
        found = scout.fire_floors()
        if not found:
            print("드론이 불이 난 층을 찾지 못했다. 모든 층을 수색한다.", flush=True)
        team.set_targets(found)
    print(f"수색할 층: {', '.join(f'{f}층' for f in team.targets)}", flush=True)
    t_mission = d.time
    limit = t_mission + (args.timeout or (900.0 * len(team.targets) + 60.0 * team.targets[-1]))
    team.start()
    while not team.finished and d.time < limit:
        step()
    wall = time.time() - t0
    if video:
        video.close()
        print(f"영상: {args.video}")
    s = team.summary()
    s["mission_time"] = float(d.time - t_mission)          # 로봇이 출발해서 끝낼 때까지 (time 은 정찰까지 더한 것)
    if scout:
        s["scout"] = scout.summary()
        s["scout"]["drone_height"] = float(scene.drone.pos(d)[2])
        scout.close()
    team.close()
    if scout:
        from hotdog.mission.scout import print_scout_summary
        print_scout_summary(s["scout"], scene.cfg.floors)
    print_summary(s, wall)
    if args.map:
        from hotdog.mission.report import draw_map
        draw_map(team, args.map_floors or None, scale=args.map_scale).save(args.map)
        print(f"지도: {args.map}")
    if args.json:
        args.json.write_text(json.dumps(s, ensure_ascii=False, indent=2))
    ok = succeeded(s) and not (scout and (s["scout"]["fire_floors_missed"] or s["scout"]["scan_time"] is None))
    print("성공" if ok else "실패", flush=True)
    sys.stdout.flush()
    os._exit(0 if ok else 1)


if __name__ == "__main__":
    main()
