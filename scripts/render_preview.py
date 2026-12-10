#!/usr/bin/env python3
"""창 없이 미리보기 그림을 docs/images/ 에 만든다 (Filament PBR 렌더러, GPU 필요)."""

import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import mujoco
import numpy as np
from PIL import Image, ImageDraw

from hotdog.control.stand import StandController
from hotdog.render import FilamentRenderer, LampShadows, free_camera
from hotdog.scene import make_scene, set_markers


def main():
    out = ROOT / "docs" / "images"
    out.mkdir(parents=True, exist_ok=True)
    scene = make_scene(spawn="stairs", lidar_markers=360)
    model, data, cfg = scene.model, scene.data, scene.cfg
    controller = StandController(scene.robot)
    renderer = FilamentRenderer(model, 1280, 720)
    shadows = LampShadows(model, 6)

    def settle(seconds=1.0):
        for _ in range(int(seconds / model.opt.timestep)):
            controller.step(data)
            mujoco.mj_step(model, data)

    def frame(camera):
        mujoco.mj_forward(model, data)
        # 그림자는 보는 곳 가까운 천장등에만: 자유 카메라는 바라보는 점, 로봇 카메라는 로봇 자리
        shadows.focus(camera.lookat if isinstance(camera, mujoco.MjvCamera) else scene.robot.base_pos(data))
        renderer.render(data, camera)                       # 첫 장은 그림자 지도가 덜 채워질 수 있다
        return renderer.render(data, camera)

    def shot(name, camera):
        Image.fromarray(frame(camera)).save(out / name)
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
    shot("lobby_fire_7f.png", free_camera([lobby[0] + 4.0, 4.4, cfg.floor_z(7) + 0.8], 6.5, 65, -14))
    top_z = cfg.floors * cfg.floor_height                  # 길 건너 인도에서 올려다본 모습
    shot("tower.png", free_camera([cfg.size_x / 2 - 2, 0.0, top_z * 0.48], 34.2, 150, 19))

    # 층별 평면도: 그 층 천장보다 위에 있는 것을 모두 치우고 위에서 내려다본다
    # 잠든 상자의 도형도 옮겨야 하므로 여기서부터는 잠자기 옵션을 끈다 (켜 두면 위치를 다시 계산하지 않는다)
    model.opt.enableflags &= ~int(mujoco.mjtEnableBit.mjENBL_SLEEP)
    pos0 = model.geom_pos.copy()
    mujoco.mj_forward(model, data)
    xpos0 = data.geom_xpos.copy()
    half_h = np.einsum("gk,gk->g", np.abs(data.geom_xmat.reshape(-1, 3, 3)[:, 2, :]), model.geom_size)
    plans = []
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
            plans.append(Image.fromarray(frame(top)).resize((640, 360), Image.LANCZOS))
        model.geom_pos[:] = pos0
    # 2층부터 꼭대기 층까지의 평면도를 한 장에 (세 칸씩)
    cols = 3
    sheet = Image.new("RGB", (640 * cols, 360 * -(-len(plans) // cols)))
    for k, im in enumerate(plans):
        ImageDraw.Draw(im).text((12, 8), f"{k + 2}F", fill=(255, 255, 255), font_size=30)
        sheet.paste(im, (640 * (k % cols), 360 * (k // cols)))
    sheet.save(out / "floors.png")
    print("saved", out / "floors.png")
    renderer.close()


if __name__ == "__main__":
    main()
    sys.stdout.flush()
    os._exit(0)          # Filament/GLFW 정리 단계의 종료 크래시를 피한다
