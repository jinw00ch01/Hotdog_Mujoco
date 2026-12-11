#!/usr/bin/env python3
"""카메라 감지기를 정답과 견줘 본다 (.venv 로 실행, 창 없음).

    python scripts/perception_test.py                 # 층마다 무작위 자리 60곳에서 본다
    python scripts/perception_test.py --poses 200     # 층마다 200곳
    python scripts/perception_test.py --image out.png # 감지 상자를 그린 Body 카메라 그림 몇 장

로봇을 건물 안 빈 자리에 아무 방향으로 세워 놓고 Body 카메라 그림에서 불 · 연기 · 사람을 찾는다.
찾은 것의 위치와 크기를 시나리오의 정답과 견주고, 그림 없이 가림만 따지는 정답 감지기와 얼마나 같은 것을 보는지 센다.
"""

import argparse
import os
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import mujoco
import numpy as np

from hotdog.mission.core import FIRE, PERSON, SMOKE
from hotdog.nav.gridmap import build_grids
from hotdog.perception.camera import CameraDetector, annotate
from hotdog.perception.truth import FIRE_FOOTPRINT, PERSON_LYING, PERSON_STANDING, TruthDetector
from hotdog.scene import Spawn, make_scene

NAMES = {FIRE: "불", SMOKE: "연기", PERSON: "사람"}


def free_poses(grid, count: int, rng, margin: float = 0.45):
    """지도에서 벽과 가구로부터 margin 넘게 떨어진 빈 칸을 count 개 고른다."""
    occ = grid.occ.astype(bool)
    k = int(round(margin / grid.res))
    blocked = occ.copy()
    for dy in range(-k, k + 1):                      # 막힌 칸을 margin 만큼 부풀린다
        for dx in range(-k, k + 1):
            if dx * dx + dy * dy <= k * k:
                blocked |= np.roll(np.roll(occ, dy, 0), dx, 1)
    iy, ix = np.nonzero(~blocked)
    pick = rng.choice(len(ix), size=min(count, len(ix)), replace=False)
    return [(grid.x0 + (ix[i] + 0.5) * grid.res, grid.y0 + (iy[i] + 0.5) * grid.res, rng.uniform(-np.pi, np.pi))
            for i in pick]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--poses", type=int, default=60, help="층마다 볼 자리 수")
    ap.add_argument("--seed", type=int, default=0, help="볼 자리를 고르는 씨앗")
    ap.add_argument("--scenario", default="random", choices=["random", "all"],
                    help="random: 2~3개 층에 불 (기본). all: 모든 층에 불이 두세 곳씩 있는 예전 시나리오")
    ap.add_argument("--fire-seed", type=int, default=1, help="화재 시나리오의 씨앗 (--scenario random 일 때)")
    ap.add_argument("--image", type=Path, help="감지 상자를 그린 그림을 모아 저장할 파일")
    args = ap.parse_args()

    scene = make_scene(lamp_shadows=False, scenario=None if args.scenario == "random" else args.scenario,
                       seed=args.fire_seed)
    m, d, cfg, sc = scene.model, scene.data, scene.cfg, scene.scenario
    camera, truth = CameraDetector(scene), TruthDetector(scene)
    grids = build_grids(m, d, cfg)
    rng = np.random.default_rng(args.seed)
    true = {f.name: (f.x, f.y, FIRE_FOOTPRINT * f.scale) for f in sc.fires}
    true.update({s.name: (s.x, s.y, s.radius) for s in sc.smokes})
    true.update({p.name: (p.x, p.y, PERSON_LYING if p.lying else PERSON_STANDING) for p in sc.people})

    pos_err = {k: [] for k in NAMES}
    size_err = {k: [] for k in NAMES}
    both = {k: 0 for k in NAMES}
    only_camera = {k: 0 for k in NAMES}
    only_truth = {k: 0 for k in NAMES}
    kind_of = {n: k for k, n in zip(camera.kinds, camera.names)}
    shots, frames, spent = [], 0, 0.0
    for floor in range(1, cfg.floors + 1):
        for x, y, yaw in free_poses(grids[floor], args.poses, rng):
            scene.reset(Spawn(float(x), float(y), floor, float(yaw)))
            t = time.perf_counter()
            seen = camera.observe(d)
            spent += time.perf_counter() - t
            frames += 1
            truth.seen.clear()
            truth.detect(d)
            names = {s.name for s in seen}
            for s in seen:
                tx, ty, tsize = true[s.name]
                pos_err[s.kind].append(float(np.hypot(s.x - tx, s.y - ty)))
                size_err[s.kind].append(s.size - tsize)
                (both if s.name in truth.seen else only_camera)[s.kind] += 1
            for name in truth.seen - names:
                only_truth[kind_of[name]] += 1
            solid = [s for s in seen if s.kind != SMOKE]
            if args.image and solid:
                # 여러 종류가 함께, 너무 가깝지도 멀지도 않게(2~6 m) 보이는 그림을 고른다
                spread = float(np.mean([abs(s.distance - 4.0) for s in solid]))
                shots.append((len({s.kind for s in seen}) + (any(s.kind == PERSON for s in seen)), spread,
                              (float(x), float(y), floor, float(yaw))))

    if sc.fire_floors:
        print(f"화재 층: {', '.join(f'{f}층' for f in sc.fire_floors)} (seed {sc.seed})  불 {len(sc.fires)}곳 "
              f"(큰불 {sum(f.big for f in sc.fires)}, 계단 {sum(f.stairs for f in sc.fires)}), 사람 {len(sc.people)}명")
    print(f"자리 {frames}곳 (층마다 {args.poses}곳), 그림 한 장에 평균 {spent / frames * 1e3:.1f} ms\n")
    print("종류   감지 수  위치 오차 (m) 중앙값 / 90% / 최대    크기 오차 (m) 평균    정답 감지기와 둘 다 / 카메라만 / 정답만")
    for k, name in NAMES.items():
        e = np.array(pos_err[k]) if pos_err[k] else np.zeros(1)
        print(f"{name:4s} {len(pos_err[k]):7d}   {np.median(e):6.2f} / {np.percentile(e, 90):5.2f} / {e.max():5.2f}"
              f"           {np.mean(size_err[k]) if size_err[k] else 0.0:+6.2f}"
              f"            {both[k]:5d} / {only_camera[k]:5d} / {only_truth[k]:5d}")

    if args.image and shots:
        from PIL import Image

        shots.sort(key=lambda s: (-s[0], s[1]))
        chosen, floors_used = [], set()
        for s in shots:                                # 층이 겹치지 않게 여섯 장
            if s[2][2] not in floors_used:
                chosen.append(s)
                floors_used.add(s[2][2])
            if len(chosen) == 6:
                break
        tiles = []
        for _, _, (x, y, floor, yaw) in chosen:
            scene.reset(Spawn(x, y, floor, yaw))
            tiles.append(annotate(camera.image(d), camera.observe(d)))
        w, h = tiles[0].size
        cols = 3
        rows = (len(tiles) + cols - 1) // cols
        sheet = Image.new("RGB", (cols * w + (cols - 1) * 6, rows * h + (rows - 1) * 6), (255, 255, 255))
        for i, im in enumerate(tiles):
            sheet.paste(im, ((i % cols) * (w + 6), (i // cols) * (h + 6)))
        sheet.save(args.image)
        print(f"\n그림: {args.image}")
    camera.close()
    sys.stdout.flush()
    os._exit(0)


if __name__ == "__main__":
    main()
