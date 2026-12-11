#!/usr/bin/env python3
"""정찰 드론만 날려 본다 (.venv 로 실행).

    python scripts/drone_scan.py --seed 1              # 6층과 8층에 불이 난 시나리오를 한 번 정찰한다
    python scripts/drone_scan.py --seeds 1 2 3 4 5     # 여러 시나리오를 차례로 (사건은 적지 않고 요약만)
    python scripts/drone_scan.py --image out.png       # 드론 카메라에 감지 상자를 그린 그림 여섯 장을 한 장으로
    python scripts/drone_scan.py --video out.mp4       # 드론 앞 카메라 영상, 실제 속도 (ffmpeg 필요)

드론(Skydio X2)은 출입구 옆 이착륙장에서 떠서 남쪽 유리 외벽 앞을 1층 높이부터 꼭대기까지 올라가며 창 너머를 보고,
옥상 위를 지나며 아래를 보고, 반대쪽 열로 내려오며 한 번 더 본 뒤, 불이 난 층들이 보이는 자리에 떠서 지켜본다.
Go2 는 그동안 출입구 앞에 서 있다. 끝나면 드론이 보고한 화재 층을 시나리오의 정답과 견주고,
모든 시나리오에서 화재 층을 정확히 맞혔으면 0, 아니면 1 로 끝난다.
"""

import argparse
import json
import math
import os
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import mujoco
import numpy as np

from hotdog.control.walk import WalkController
from hotdog.mission import core
from hotdog.mission.scout import ScoutRunner, print_scout_summary
from hotdog.scene import make_scene

STATES_EN = ["idle", "takeoff", "ascend", "roof", "descend", "watch"]     # 그림에 적는 이름 (기본 글꼴에 한글이 없다)


def shot_plan(scene, scout: ScoutRunner):
    """그림을 찍을 때를 차례로: 올라가며 화재 층 두 곳 앞, 옥상 위, 내려오며 두 곳 앞, 지켜보는 자리."""
    cfg, drone = scene.cfg, scene.drone
    floors = scene.scenario.fire_floors or [2, cfg.floors - 1]
    lo, hi = (min(floors) - 0.5) * cfg.floor_height, (max(floors) - 0.5) * cfg.floor_height
    z = lambda d: float(drone.pos(d)[2])
    near = lambda d: (math.dist(drone.pos(d), (scout.out.x, scout.out.y, scout.out.z)) < 0.6
                      and float(np.linalg.norm(drone.vel(d))) < 0.3)             # 다 와서 멈췄을 때
    level = lambda d: (near(d) and float(np.linalg.norm(drone.vel(d))) < 0.1
                       and float(drone.rot(d)[2, 2]) > 0.9997)                   # 수평까지 됐을 때 (기울기 1.4도 안)
    up = lambda d: scout.state == core.SCOUT_ASCEND and scout.out.leg >= 2
    down = lambda d: scout.state == core.SCOUT_DESCEND and scout.out.leg >= 5
    return [lambda d: up(d) and z(d) >= lo,
            lambda d: up(d) and z(d) >= hi,
            lambda d: scout.state == core.SCOUT_ROOF and near(d),
            lambda d: down(d) and z(d) <= hi,
            lambda d: down(d) and z(d) <= lo,
            lambda d: scout.state == core.SCOUT_WATCH and level(d)]      # 옥상 위는 1.5초만 머물러서 수평까지 기다리지 않는다


def run(seed, args, verbose: bool) -> dict:
    scenario = None if args.scenario == "random" else args.scenario
    scene = make_scene(lamp_shadows=False, spawn="entrance", scenario=scenario, seed=seed)
    m, d, sc = scene.model, scene.data, scene.scenario
    if sc.fire_floors:
        print(f"화재 층: {', '.join(f'{f}층' for f in sc.fire_floors)} (seed {sc.seed})  "
              f"불 {len(sc.fires)}곳, 창밖 연기 {len(sc.plumes)}줄기, 사람 {len(sc.people)}명", flush=True)
    walk = WalkController(scene.robot)                  # Go2 는 서서 기다린다
    scout = ScoutRunner(scene, verbose=verbose)
    video = None
    if args.video:
        from hotdog.render import ChaseVideo
        width, height = (int(v) for v in args.video_size.lower().split("x"))
        video = ChaseVideo(scene, args.video, width=width, height=height, camera=scene.drone.front_cam,
                           speed=args.video_speed)
    shots, tiles = (shot_plan(scene, scout) if args.image else []), []
    scout.start()
    t0 = time.time()
    done_at = None
    while d.time < args.timeout:
        scout.control()
        walk.step(d, 0.0, 0.0)
        mujoco.mj_step(m, d)
        if video:
            video.maybe_frame(d)
        if shots and shots[0](d):
            shots.pop(0)
            tiles.append(shot(scout, d))
        if scout.scan_done and done_at is None:
            done_at = d.time
        if done_at is not None and d.time - done_at >= args.watch and not shots:
            break
    if video:
        video.close()
    s = scout.summary()
    s.update(seed=sc.seed, sim_time=float(d.time), wall_time=time.time() - t0,
             drone_height=float(scene.drone.pos(d)[2]))
    print_scout_summary(s, scene.cfg.floors)
    if args.image and tiles:
        sheet(tiles, args.image)
        print(f"그림: {args.image}")
    scout.close()
    return s


def shot(scout: ScoutRunner, data):
    """지금 드론 카메라 그림에 감지 상자를 그린 것. 옥상 위에서는 아래 카메라, 그 밖에는 앞 카메라."""
    from hotdog.perception.camera import annotate

    det, drone = scout.detector, scout.scene.drone
    cam = drone.down_cam if scout.state == core.SCOUT_ROOF else drone.front_cam
    seen = [s for s in det.observe(data) if s.camera == cam]
    im = annotate(det.image(data, cam), seen)
    from PIL import ImageDraw

    dr = ImageDraw.Draw(im)
    label = f"{STATES_EN[scout.state]}  z {float(drone.pos(data)[2]):.0f} m  t {data.time:.0f} s"
    dr.rectangle([6, im.height - 24, 12 + dr.textlength(label), im.height - 6], fill=(0, 0, 0))
    dr.text((9, im.height - 21), label, fill=(255, 255, 255))
    return im


def sheet(tiles, path: Path, cols: int = 3, width: int = 640):
    from PIL import Image

    tiles = [t.resize((width, round(t.height * width / t.width))) for t in tiles]
    h = tiles[0].height
    rows = (len(tiles) + cols - 1) // cols
    out = Image.new("RGB", (cols * width + (cols - 1) * 6, rows * h + (rows - 1) * 6), (255, 255, 255))
    for i, t in enumerate(tiles):
        out.paste(t, ((i % cols) * (width + 6), (i // cols) * (h + 6)))
    out.save(path)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seed", type=int, help="화재 시나리오의 씨앗 (없으면 매번 다르다)")
    ap.add_argument("--seeds", type=int, nargs="+", help="씨앗 여러 개를 차례로 돌린다")
    ap.add_argument("--scenario", default="random", choices=["random", "all"],
                    help="random: 2~3개 층에 불 (기본). all: 모든 층에 불이 두세 곳씩 있는 예전 시나리오")
    ap.add_argument("--watch", type=float, default=3.0, help="정찰을 마친 뒤 지켜보는 자리에서 더 돌리는 시간 (초)")
    ap.add_argument("--timeout", type=float, default=150.0, help="모의 시간 한도 (초)")
    ap.add_argument("--image", type=Path, help="드론 카메라 그림 여섯 장을 붙인 그림 파일")
    ap.add_argument("--video", type=Path, help="드론 앞 카메라 영상 파일")
    ap.add_argument("--video-speed", type=float, default=1.0, help="영상 배속 (1 이 실제 속도)")
    ap.add_argument("--video-size", default="960x540", help="영상 크기 (가로x세로)")
    ap.add_argument("--json", type=Path, help="결과 요약을 JSON 으로 저장")
    ap.add_argument("--quiet", action="store_true", help="사건을 적지 않는다")
    args = ap.parse_args()

    seeds = args.seeds or [args.seed]
    results = [run(seed, args, verbose=not args.quiet and len(seeds) == 1) for seed in seeds]
    ok = [not r["fire_floors_missed"] and not r["fire_floors_false"] and r["scan_time"] is not None for r in results]
    if len(results) > 1:
        print(f"\n시나리오 {len(results)}가지 가운데 {sum(ok)}가지에서 화재 층을 정확히 맞혔다. "
              f"정찰 시간 {min(r['scan_time'] or 0 for r in results):.1f} ~ {max(r['scan_time'] or 0 for r in results):.1f} 초")
    if args.json:
        args.json.write_text(json.dumps(results if len(results) > 1 else results[0], ensure_ascii=False, indent=2))
    print("성공" if all(ok) else "실패", flush=True)
    sys.stdout.flush()
    os._exit(0 if all(ok) else 1)       # Filament 를 쓴 프로세스는 끝낼 때 멈추는 일이 있어 바로 나간다


if __name__ == "__main__":
    main()
