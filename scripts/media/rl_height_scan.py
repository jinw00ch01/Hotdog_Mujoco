#!/usr/bin/env python3
"""보행 정책이 보는 발밑 높이 스캔 15 x 9 = 135점을 건물 계단 위의 로봇 둘레에 점으로 찍어 그린다 (.venv 로 실행)."""

import os

import mujoco
import numpy as np
from PIL import Image

from common import ASSETS, label

from hotdog.control.route import RouteFollower, stair_route
from hotdog.control.walk import WalkController, WalkPolicy
from hotdog.render import FilamentRenderer
from hotdog.scene import make_scene, set_markers


def yaw_of(q):
    w, x, y, z = q
    return float(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


scene = make_scene(lamp_shadows=False, spawn="stairs", seed=1, lidar_markers=135)
m, d, robot, cfg = scene.model, scene.data, scene.robot, scene.cfg
first = m.geom("marker0").id
m.geom_size[first:first + 135, 0] = 0.022                     # 점을 작게 (렌더러를 만들기 전에 바꿔야 반영된다)
ctl = WalkController(robot, WalkPolicy())
route = RouteFollower(stair_route(cfg, 1, 2), speed=0.7)
q = robot.base_qadr
STOP = 4.6                                                    # 계단 첫 구간 중간쯤 (초)
while d.time < STOP:
    ctl.command[:] = route.command(robot.base_pos(d), yaw_of(d.qpos[q + 3:q + 7]))
    ctl.step(d)
    mujoco.mj_step(m, d)
pos, yaw = robot.base_pos(d), yaw_of(d.qpos[q + 3:q + 7])
scan = ctl.height_scan(d)
c, s = np.cos(yaw), np.sin(yaw)
pts = np.stack([pos[0] + c * ctl.scan_pts[:, 0] - s * ctl.scan_pts[:, 1],
                pos[1] + s * ctl.scan_pts[:, 0] + c * ctl.scan_pts[:, 1],
                pos[2] - ctl.policy.base_height - scan + 0.015], -1)
set_markers(m, pts)
mujoco.mj_forward(m, d)
ren = FilamentRenderer(m, 1280, 720)
scene.chase.offset = np.array([-1.45, 0.0, 1.5])           # 추적 카메라를 조금 더 높이 (벽에 가리면 스스로 당겨 온다)
scene.chase.reset(d)
im = Image.fromarray(ren.render(d, scene.chase.name))
label(im, "발밑 높이 스캔 135점 (앞뒤 -0.6 ~ 0.8 m, 좌우 ±0.4 m, 10 cm 간격)", (16, 14), size=22)
out = ASSETS / "rl" / "height_scan.png"
im.save(out)
print(out, "t", round(d.time, 2), "pos", pos.round(2), "scan min/max", scan.min().round(3), scan.max().round(3))
ren.close()
import sys
sys.stdout.flush()
os._exit(0)
