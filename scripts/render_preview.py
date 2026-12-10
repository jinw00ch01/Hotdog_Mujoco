#!/usr/bin/env python3
"""창 없이 미리보기 그림을 docs/images/ 에 만든다 (Filament PBR 렌더러, GPU 필요)."""

import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import mujoco
import numpy as np
from PIL import Image

from hotdog.control.stand import StandController
from hotdog.render import FilamentRenderer, free_camera
from hotdog.scene import make_scene, set_markers


def main():
    out = ROOT / "docs" / "images"
    out.mkdir(parents=True, exist_ok=True)
    scene = make_scene(spawn="stairs", lidar_markers=360)
    model, data, cfg = scene.model, scene.data, scene.cfg
    controller = StandController(scene.robot)
    renderer = FilamentRenderer(model, 1280, 720)

    def settle(seconds=1.0):
        for _ in range(int(seconds / model.opt.timestep)):
            controller.step(data)
            mujoco.mj_step(model, data)

    def shot(name, camera):
        mujoco.mj_forward(model, data)
        renderer.render(data, camera)                       # 첫 장은 그림자 지도가 덜 채워질 수 있다
        Image.fromarray(renderer.render(data, camera)).save(out / name)
        print("saved", out / name)

    lobby = cfg.rooms()["lobby"]
    ex = sum(cfg.entrance) / 2
    settle()
    shot("body_cam_stairs.png", scene.robot.body_cam)
    scene.chase.reset(data)
    shot("chase_cam_stairs.png", scene.chase.name)
    shot("stairs.png", free_camera([cfg.stair_x0 + 0.35, cfg.size_y - 1.6, 1.3], 3.6, -8, -10))

    scene.reset("lobby")
    settle()
    shot("overview.png", "overview")
    scene.chase.reset(data)
    shot("chase_cam_lobby.png", scene.chase.name)
    shot("street.png", free_camera([ex, -1.0, 1.6], 11.0, 115, -8))
    shot("lobby.png", free_camera([ex, 5.0, 0.9], 6.0, 70, -16))
    shot("corridor.png", free_camera([8.0, cfg.size_y / 2, 1.2], 7.5, 180, -8))
    shot("office_fire_2f.png", free_camera([8.4, 2.9, cfg.floor_z(2) + 0.7], 6.0, 78, -20))
    shot("lobby_fire_3f.png", free_camera([lobby[0] + 4.0, 4.4, cfg.floor_z(3) + 0.8], 6.5, 65, -14))

    # 층별 평면도: 그 층 천장보다 위에 있는 것을 모두 치우고 위에서 내려다본다
    pos0 = model.geom_pos.copy()
    mujoco.mj_forward(model, data)
    xpos0 = data.geom_xpos.copy()
    half_h = np.einsum("gk,gk->g", np.abs(data.geom_xmat.reshape(-1, 3, 3)[:, 2, :]), model.geom_size)
    for floor in range(1, cfg.floors + 1):
        ceiling = cfg.floor_z(floor) + cfg.floor_height - cfg.slab - 0.05
        hide = (xpos0[:, 2] > ceiling) | (half_h > cfg.floor_height)
        hide[model.geom("ground").id] = False
        model.geom_pos[hide, 2] += 500.0
        top = free_camera([cfg.size_x / 2, cfg.size_y / 2, cfg.floor_z(floor)], 21.0, 90, -90)
        if floor == 1:
            scene.robot.lidar.scan(data)
            points = scene.robot.lidar.points()
            set_markers(model, points)
            shot("lidar_floor1.png", top)
            set_markers(model, [])
        else:
            shot(f"floor{floor}.png", top)
        model.geom_pos[:] = pos0
    renderer.close()


if __name__ == "__main__":
    main()
    sys.stdout.flush()
    os._exit(0)          # Filament/GLFW 정리 단계의 종료 크래시를 피한다
