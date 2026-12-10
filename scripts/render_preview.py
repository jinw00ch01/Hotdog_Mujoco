#!/usr/bin/env python3
"""창 없이 미리보기 그림을 docs/images/ 에 만든다 (장면이 제대로 만들어졌는지 확인용)."""

import os
import sys
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "egl")
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import mujoco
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

    def shot(name, camera):
        renderer.update_scene(data, camera=camera)
        Image.fromarray(renderer.render()).save(out / name)
        print("saved", out / name)

    settle()
    shot("overview.png", "overview")
    shot("front_cam_stairs.png", scene.robot.front_cam)
    set_cutaway(model)
    shot("stairs.png", free_cam([cfg.stair_x0 + 1.0, cfg.size_y - 1.2, 2.2], 9.5, -115, -28))


if __name__ == "__main__":
    main()
