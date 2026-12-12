#!/usr/bin/env python3
"""카메라가 어림한 위치 · 거리를 시나리오의 정답과 견줘 csv 로 남기고 (--measure, .venv), 그림으로 그린다 (--plot, .venv-rl).

    MUJOCO_GL=egl ../../.venv/bin/python perception_error.py --measure     # docs/assets/perception/distance_error.csv
    ../../.venv-rl/bin/python perception_error.py --plot                    # docs/assets/perception/distance_error.png

씨앗 1 시나리오다. Hotdog 는 층마다 빈 자리에 아무 방향으로 세우고 (scripts/perception_test.py 와 같은 방법),
드론은 남쪽 외벽 앞(앞 카메라)과 옥상 위(아래 카메라)에 띄운다. 거리는 카메라에서 물체까지의 수평 거리다:
어림 = 감지기가 준 (x, y) 까지, 정답 = 시나리오의 (x, y) 까지. 창밖 연기는 정답 자리가 한 점이 아니라서 뺀다.
"""

import argparse
import csv
import math
import os
import sys

import numpy as np

from common import ASSETS

OUT = ASSETS / "perception"
CSV = OUT / "distance_error.csv"
FIELDS = ["unit", "camera", "kind", "name", "floor", "cam_x", "cam_y", "cam_z", "est_x", "est_y", "true_x", "true_y",
          "est_ground_distance", "true_ground_distance", "position_error", "shown_distance", "est_size", "true_size",
          "pixels"]
KINDS = ["불", "연기", "사람"]


def measure(args):
    import mujoco

    from perception_poses import drone_poses, free_poses, roof_poses

    from hotdog.mission.core import FIRE, PERSON, SMOKE
    from hotdog.nav.gridmap import build_grids
    from hotdog.perception.aerial import AerialDetector
    from hotdog.perception.camera import CameraDetector
    from hotdog.perception.truth import FIRE_FOOTPRINT, PERSON_LYING, PERSON_STANDING
    from hotdog.scene import Spawn, make_scene

    scene = make_scene(lamp_shadows=False, seed=args.fire_seed)
    m, d, cfg, sc = scene.model, scene.data, scene.cfg, scene.scenario
    body, air = CameraDetector(scene), AerialDetector(scene)
    rng = np.random.default_rng(args.seed)
    fixed = {f.name: (f.x, f.y, FIRE_FOOTPRINT * f.scale) for f in sc.fires}
    fixed.update({s.name: (s.x, s.y, s.radius) for s in sc.smokes})
    people = {p.name: (m.body(p.name).id, PERSON_LYING if p.lying else PERSON_STANDING) for p in sc.people}
    rows = []

    def add(unit, cam_name, seen):
        cam = d.cam_xpos[m.camera(cam_name).id]
        for s in seen:
            if s.outside:
                continue
            if s.name in people:
                bid, size = people[s.name]
                tx, ty = float(d.xpos[bid][0]), float(d.xpos[bid][1])
            else:
                tx, ty, size = fixed[s.name]
            est, true = math.hypot(s.x - cam[0], s.y - cam[1]), math.hypot(tx - cam[0], ty - cam[1])
            rows.append([unit, cam_name, KINDS[s.kind], s.name, s.floor, *(round(float(v), 3) for v in cam),
                         round(s.x, 3), round(s.y, 3), round(tx, 3), round(ty, 3), round(est, 3), round(true, 3),
                         round(math.hypot(s.x - tx, s.y - ty), 3), round(s.distance, 3), round(s.size, 3), round(size, 3),
                         s.pixels])

    grids = build_grids(m, d, cfg)
    frames = dict(hotdog=0, drone_front=0, drone_down=0)
    for floor in range(1, cfg.floors + 1):
        for x, y, yaw in free_poses(grids[floor], args.poses, rng):
            scene.reset(Spawn(float(x), float(y), floor, float(yaw)))
            add("hotdog", scene.robot.body_cam, body.observe(d))
            frames["hotdog"] += 1
    scene.reset("entrance")
    front, down = scene.drone.front_cam, scene.drone.down_cam
    for x, y, z, yaw in drone_poses(cfg, args.drone_poses, rng):
        scene.drone.reset(d, (x, y, z), yaw)
        mujoco.mj_forward(m, d)
        add("drone", front, air.observe(d, cameras=(front,)))
        frames["drone_front"] += 1
    for x, y, z, yaw in roof_poses(cfg, args.roof_poses, rng):
        scene.drone.reset(d, (x, y, z), yaw)
        mujoco.mj_forward(m, d)
        add("drone", down, air.observe(d, cameras=(down,)))
        frames["drone_down"] += 1
    with open(CSV, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(FIELDS)
        w.writerows(rows)
    print(f"화재 층 {sc.fire_floors} (seed {sc.seed}), 불 {len(sc.fires)} 연기 {len(sc.smokes)} 사람 {len(sc.people)}")
    print(f"자리: {frames}  →  감지 {len(rows)}건  {CSV.relative_to(ASSETS.parents[1])}")
    summary(rows)
    body.close()
    air.close()
    sys.stdout.flush()
    os._exit(0)


def summary(rows):
    print("기체     카메라      종류   감지   위치 오차 (m) 중앙값 / 90% / 최대   거리 오차 (어림 - 정답, m) 중앙값 / 절댓값 90%")
    keys = sorted({(r[0], r[1].split("/")[-1], r[2]) for r in rows})
    for unit, cam, kind in keys:
        sel = [r for r in rows if (r[0], r[1].split("/")[-1], r[2]) == (unit, cam, kind)]
        e = np.array([float(r[14]) for r in sel])
        g = np.array([float(r[12]) - float(r[13]) for r in sel])
        print(f"{unit:7s}  {cam:10s}  {kind:3s}  {len(sel):5d}   {np.median(e):5.2f} / {np.percentile(e, 90):5.2f} / {e.max():5.2f}"
              f"              {np.median(g):+5.2f} / {np.percentile(np.abs(g), 90):5.2f}")


def plot():
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib import font_manager

    for f in ("NanumGothic.ttf", "NanumGothicBold.ttf"):
        font_manager.fontManager.addfont(f"/usr/share/fonts/truetype/nanum/{f}")
    plt.rcParams.update({"font.family": "NanumGothic", "axes.unicode_minus": False, "font.size": 10})
    BLUE, ORANGE, INK, MUTED, GRID = "#257de0", "#f47230", "#191919", "#666666", "#e6e6e6"
    rows = list(csv.DictReader(open(CSV)))
    units = [("hotdog", "Hotdog Body 카메라", BLUE, 10.0), ("drone", "드론 앞 · 아래 카메라", ORANGE, 30.0)]
    fig, axes = plt.subplots(2, 3, figsize=(11.5, 7.4), dpi=150)
    for i, (unit, title, color, far) in enumerate(units):
        for j, kind in enumerate(KINDS):
            ax = axes[i, j]
            sel = [r for r in rows if r["unit"] == unit and r["kind"] == kind]
            t = np.array([float(r["true_ground_distance"]) for r in sel])
            e = np.array([float(r["est_ground_distance"]) for r in sel])
            err = np.array([float(r["position_error"]) for r in sel])
            ax.plot([0, far], [0, far], color=MUTED, lw=1, zorder=1)
            ax.scatter(t, e, s=9, color=color, alpha=0.45, linewidths=0, zorder=2)
            ax.set_xlim(0, far)
            ax.set_ylim(0, far)
            ax.set_aspect("equal")
            ax.grid(color=GRID, lw=0.8)
            ax.set_axisbelow(True)
            for side in ("top", "right"):
                ax.spines[side].set_visible(False)
            for side in ("left", "bottom"):
                ax.spines[side].set_color(MUTED)
            ax.tick_params(colors=MUTED, labelsize=9)
            ax.set_title(f"{title} · {kind}", fontsize=11, color=INK, loc="left", fontweight="bold")
            if len(sel):
                ax.text(0.04, 0.96, f"감지 {len(sel)}건\n위치 오차 중앙값 {np.median(err):.2f} m\n90% {np.percentile(err, 90):.2f} m",
                        transform=ax.transAxes, va="top", ha="left", fontsize=9.5, color=INK, linespacing=1.5)
            if j == 0:
                ax.set_ylabel("어림한 수평 거리 (m)", color=INK)
            if i == 1:
                ax.set_xlabel("정답 수평 거리 (m)", color=INK)
    axes[0, 2].text(0.97, 0.05, "회색 선: 어림 = 정답", transform=axes[0, 2].transAxes, ha="right", fontsize=9, color=MUTED)
    fig.suptitle("카메라가 어림한 거리와 정답 거리 (씨앗 1 시나리오, 무작위 자리)", fontsize=13, color=INK, x=0.012, ha="left",
                 fontweight="bold")
    fig.tight_layout(rect=(0, 0, 1, 0.965))
    fig.savefig(OUT / "distance_error.png", facecolor="white")
    print(f"docs/assets/perception/distance_error.png  {(OUT / 'distance_error.png').stat().st_size / 1e6:.2f} MB")
    summary([[r[k] for k in FIELDS] for r in rows])


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--measure", action="store_true")
    ap.add_argument("--plot", action="store_true")
    ap.add_argument("--fire-seed", type=int, default=1)
    ap.add_argument("--seed", type=int, default=0, help="자리를 고르는 씨앗")
    ap.add_argument("--poses", type=int, default=200, help="Hotdog: 층마다 자리 수")
    ap.add_argument("--drone-poses", type=int, default=400, help="드론: 남쪽 외벽 앞 자리 수 (앞 카메라)")
    ap.add_argument("--roof-poses", type=int, default=100, help="드론: 옥상 위 자리 수 (아래 카메라)")
    args = ap.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    if args.measure:
        measure(args)
    if args.plot:
        plot()
