#!/usr/bin/env python3
"""창 없이 미리보기 그림을 docs/images/ 에 만든다 (장면이 제대로 만들어졌는지 확인용)."""

import os
import sys
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "egl")
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import mujoco
import numpy as np
from PIL import Image

from hotdog.control.stand import StandController
from hotdog.scene import make_scene, set_cutaway


def free_cam(lookat, distance, azimuth, elevation):
    cam = mujoco.MjvCamera()
    cam.lookat[:] = lookat
    cam.distance, cam.azimuth, cam.elevation = distance, azimuth, elevation
    return cam


def main():
    out = ROOT / "docs" / "images"
    out.mkdir(parents=True, exist_ok=True)
    scene = make_scene(spawn="stairs")
    model, data, cfg = scene.model, scene.data, scene.cfg
    controller = StandController(scene.robot)
    renderer = mujoco.Renderer(model, height=720, width=1280)

    def settle(seconds=1.0):
        for _ in range(int(seconds / model.opt.timestep)):
            controller.step(data)
            mujoco.mj_step(model, data)

    def shot(name, camera, points=None):
        renderer.update_scene(data, camera=camera)
        if points is not None:                      # 라이다가 맞은 점을 작은 공으로 그린다
            scn = renderer.scene
            for pt in points[: scn.maxgeom - scn.ngeom]:
                mujoco.mjv_initGeom(scn.geoms[scn.ngeom], mujoco.mjtGeom.mjGEOM_SPHERE,
                                    np.array([0.05, 0, 0]), pt, np.eye(3).flatten(),
                                    np.array([0.1, 1.0, 1.0, 1.0], dtype=np.float32))
                scn.ngeom += 1
        Image.fromarray(renderer.render()).save(out / name)
        print("saved", out / name)

    settle()
    shot("overview.png", "overview")
    shot("front_cam_stairs.png", scene.robot.front_cam)

    # 층별 평면도: 그 층 천장보다 위에 있는 것을 모두 숨기고 위에서 내려다본다
    rgba0, mat0 = model.geom_rgba.copy(), model.geom_matid.copy()
    for floor in range(1, cfg.floors + 1):
        ceiling = cfg.floor_z(floor) + cfg.floor_height - cfg.slab - 0.05
        hide = (data.geom_xpos[:, 2] > ceiling) | (model.geom_size[:, 2] > cfg.floor_height)
        hide[model.geom("ground").id] = False
        model.geom_matid[hide] = -1
        model.geom_rgba[hide, 3] = 0
        top = free_cam([cfg.size_x / 2, cfg.size_y / 2, cfg.floor_z(floor)], 21.0, 90, -90)
        if floor == 1:
            scene.reset("lobby")
            settle()
            scene.robot.lidar.scan(data)
            shot("lidar_floor1.png", top, points=scene.robot.lidar.points())
        else:
            shot(f"floor{floor}.png", top)
        model.geom_rgba[:], model.geom_matid[:] = rgba0, mat0

    scene.reset("stairs")
    settle()
    set_cutaway(model)
    shot("stairs.png", free_cam([cfg.stair_x0 + 1.0, cfg.size_y - 1.4, 2.2], 10.0, -115, -28))


if __name__ == "__main__":
    main()
