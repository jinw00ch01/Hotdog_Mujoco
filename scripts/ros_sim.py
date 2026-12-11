#!/usr/bin/env python3
"""시뮬레이터를 ROS 2 노드로 돌린다 (.venv 로 실행, ROS 2 Jazzy 환경이 잡혀 있어야 한다).

    source /opt/ros/jazzy/setup.bash && source build/ros2/install/setup.bash
    python scripts/ros_sim.py                       # 실제 속도로, 임무 노드의 명령을 받아 움직인다
    python scripts/ros_sim.py --rate 0              # 낼 수 있는 가장 빠른 속도로
    python scripts/ros_sim.py --detector truth --no-camera --no-chase     # 그림을 하나도 그리지 않는다

보통은 scripts/ros_up.sh 가 임무 노드, HUD 와 함께 띄운다. 토픽 목록은 hotdog/ros/sim.py 맨 위에 있다.
임무 상태기계는 이 프로세스에 없다: C++ 임무 노드(ros2 run hotdog_mission mission_node)가 hotdog/odom 과
hotdog/detections 를 받아 hotdog/cmd_vel 과 hotdog/cannon 을 낸다.
--exit-when-done 을 주면 임무가 끝났을 때 결과를 견줘 보고, 성공이면 0, 아니면 1 로 끝난다.
"""

import argparse
import json
import os
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from hotdog.ros import env


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--floors", type=int, default=0, help="이 층까지 수색 (0 이면 꼭대기까지). 임무 노드의 top_floor 와 같게")
    ap.add_argument("--no-return", action="store_true", help="임무 노드가 복귀하지 않을 때 (return_home:=false)")
    ap.add_argument("--scenario", default="random", choices=["random", "all"],
                    help="random: 2~3개 층에 불 (기본). all: 모든 층에 불이 두세 곳씩 있는 예전 시나리오")
    ap.add_argument("--seed", type=int, help="화재 시나리오의 씨앗 (같으면 같은 층에 같은 불. 없으면 매번 다르다)")
    ap.add_argument("--detector", default="camera", choices=["camera", "truth"],
                    help="camera: Body 카메라 그림에서 찾는다 (기본). truth: 정답 위치에서 가림만 따진다")
    ap.add_argument("--rate", type=float, default=1.0, help="실제 시간에 대한 배속 (1 이면 실제 속도, 0 이면 가장 빠르게)")
    ap.add_argument("--no-lockstep", action="store_true", help="임무 노드의 답을 기다리지 않고 진행한다")
    ap.add_argument("--no-camera", action="store_true", help="Body 카메라 그림을 내보내지 않는다")
    ap.add_argument("--no-chase", action="store_true", help="추적 카메라 그림을 내보내지 않는다")
    ap.add_argument("--camera-hz", type=float, default=10.0, help="카메라 그림을 내보내는 빈도 (모의 시간 기준)")
    ap.add_argument("--spawn", default="entrance", help="로봇을 놓을 곳 (entrance, lobby, 2f ...)")
    ap.add_argument("--timeout", type=float, default=0.0, help="모의 시간 한도 (초). 0 이면 끝없이")
    ap.add_argument("--exit-when-done", action="store_true", help="임무가 끝나면 결과를 적고 끝낸다")
    ap.add_argument("--no-wait", action="store_true", help="임무 노드를 기다리지 않고 바로 시작한다")
    ap.add_argument("--json", type=Path, help="결과 요약을 JSON 으로 저장")
    ap.add_argument("--quiet", action="store_true")
    args, _ = ap.parse_known_args()          # ros2 launch 가 붙이는 --ros-args 는 rclpy 가 읽는다

    env.setup()
    import rclpy

    from hotdog.mission.report import print_summary, succeeded
    from hotdog.ros.sim import RosSim

    rclpy.init(args=sys.argv)
    node = rclpy.create_node("hotdog_sim")
    sim = RosSim(node, detector=args.detector, top_floor=args.floors or None, return_home=not args.no_return,
                 spawn=args.spawn, rate=args.rate, lockstep=not args.no_lockstep,
                 camera_hz=0.0 if args.no_camera else args.camera_hz, chase_hz=0.0 if args.no_chase else args.camera_hz,
                 verbose=not args.quiet, scenario=None if args.scenario == "random" else args.scenario, seed=args.seed)
    sc = sim.scene.scenario
    if sc.fire_floors:
        node.get_logger().info(f"화재 층: {', '.join(f'{f}층' for f in sc.fire_floors)} (seed {sc.seed}), "
                               f"수색할 층: {', '.join(f'{f}층' for f in sim.runner.targets)}")
    log = node.get_logger()
    if not args.no_wait:
        log.info("임무 노드를 기다립니다 (hotdog/odom 구독, hotdog/cannon 발행).")
        if not sim.wait_for_mission():
            log.warn("임무 노드가 보이지 않습니다. 명령이 올 때까지 로봇은 서 있습니다.")
    log.info(f"시작: 감지기 {args.detector}, 배속 {'최대' if args.rate <= 0 else args.rate}, "
             f"발맞춤 {'끔' if args.no_lockstep else '켬'}")
    wall = sim.run(limit=args.timeout, exit_when_done=args.exit_when_done)
    s = sim.runner.summary()
    if sim.done_at is not None:
        s["time"] = float(sim.done_at)       # 임무가 끝난 뒤에도 시뮬레이션은 계속 돌았을 수 있다
    b = sim.brain
    s["ros_ticks"], s["ros_missed"], s["ros_wait_ms"] = b.ticks, b.missed, 1000.0 * b.wait_time / max(b.ticks, 1)
    sim.close()
    print_summary(s, wall)
    print(f"  ROS 2: 제어 틱 {b.ticks}번 가운데 답을 못 받은 틱 {b.missed}번, 답을 기다린 시간 평균 {s['ros_wait_ms']:.2f} ms, "
          f"내보낸 카메라 그림 {sim.images}장")
    if args.json:
        args.json.write_text(json.dumps(s, ensure_ascii=False, indent=2))
    ok = succeeded(s)
    print("성공" if ok else "실패", flush=True)
    sys.stdout.flush()
    os._exit(0 if ok else 1)


if __name__ == "__main__":
    main()
