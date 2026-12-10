#!/usr/bin/env python3
"""건물과 로봇을 MuJoCo 뷰어로 본다.

    python scripts/view.py                 # 출입구 앞에서 시작
    python scripts/view.py --spawn stairs  # entrance | lobby | stairs | 2f | 3f
    python scripts/view.py --no-hazards    # 불 · 연기 · 사람 없이
    python scripts/view.py --cutaway       # 외벽을 반투명하게 (계단실이 보인다)

뷰어 안에서 숫자 키 1~5 를 누르면 시작 위치를 바꾼다 (1 출입구, 2 로비, 3 계단 앞, 4 2층, 5 3층).
로봇은 아직 걷지 못하고 제자리에 서 있기만 한다.
"""

import argparse
import os
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import mujoco
import mujoco.viewer

from hotdog.control.stand import StandController
from hotdog.scene import make_scene, set_cutaway, spawn_points


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--spawn", default="entrance")
    ap.add_argument("--no-hazards", action="store_true")
    ap.add_argument("--cutaway", action="store_true", help="외벽을 반투명하게")
    ap.add_argument("--duration", type=float, default=0.0, help="초. 0 이면 창을 닫을 때까지")
    args = ap.parse_args()

    scene = make_scene(hazards=not args.no_hazards, spawn=args.spawn)
    model, data = scene.model, scene.data
    if args.cutaway:
        set_cutaway(model)
    controller = StandController(scene.robot)
    names = list(spawn_points(scene.cfg))
    pending = []

    def on_key(key):
        idx = key - ord("1")
        if 0 <= idx < len(names):
            pending.append(names[idx])

    with mujoco.viewer.launch_passive(model, data, key_callback=on_key) as viewer:
        viewer.cam.lookat[:] = scene.robot.base_pos(data)
        viewer.cam.distance, viewer.cam.azimuth, viewer.cam.elevation = 6.0, 120, -20
        start = wall0 = time.time()
        sim0 = data.time
        while viewer.is_running():
            if pending:
                scene.reset(pending.pop())
                viewer.cam.lookat[:] = scene.robot.base_pos(data)
                wall0, sim0 = time.time(), data.time
            # 실제 시간에 맞춰 물리를 진행하고, 화면은 약 60 Hz 로 갱신
            steps = 0
            while data.time - sim0 < time.time() - wall0 and steps < 50:
                controller.step(data)
                mujoco.mj_step(model, data)
                steps += 1
            viewer.sync()
            if args.duration and time.time() - start > args.duration:
                break
            time.sleep(1 / 120)

    # 이 노트북에서는 GLFW 가 프로세스 종료 때 세그폴트를 낸다(수업용 mujoco_env 도 같음).
    # 창은 이미 닫혔으므로 정리 단계를 건너뛰고 바로 끝낸다.
    sys.stdout.flush()
    os._exit(0)


if __name__ == "__main__":
    main()
