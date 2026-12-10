"""물줄기를 곧은 선으로 본 간단한 소화 규칙.

노즐이 불을 겨누고 있고(원뿔 안), 닿는 거리이고, 사이에 벽이 없으면 그 불의 HP 를 일정한 속도로 줄인다.
물 구슬을 실제로 쏘는 소화(4단계)가 들어오기 전까지 임무 흐름을 돌려 보기 위한 것이다.
"""

from __future__ import annotations

import math

import mujoco
import numpy as np

from ..scene import Scene
from ..world.firefield import FireField


class DirectSpray:
    RANGE = 4.5          # m
    CONE = 0.15          # rad
    RATE = 25.0          # 1 초에 줄이는 HP

    def __init__(self, scene: Scene, fires: FireField):
        self.scene, self.fires = scene, fires
        self.base = scene.model.body(scene.robot.base_body).id
        self._group = np.array([1, 0, 0, 0, 0, 0], dtype=np.uint8)
        self._geomid = np.zeros(1, dtype=np.int32)
        self.sprayed = 0.0           # 물을 쏜 시간 (s)
        self.on_target = 0.0         # 그 가운데 불에 맞은 시간 (s)

    def apply(self, data: mujoco.MjData, dt: float) -> list[str]:
        """dt 초 동안 쏜다. 이번에 꺼진 불의 이름들을 돌려준다."""
        cfg, robot = self.scene.cfg, self.scene.robot
        pos = data.site_xpos[robot.nozzle_site]
        axis = data.site_xmat[robot.nozzle_site].reshape(3, 3)[:, 0]
        self.sprayed += dt
        out, hit_any = [], False
        for name, f in self.fires.fires.items():
            if not self.fires.burning(name):
                continue
            target = np.array([f.x, f.y, cfg.floor_z(f.floor) + 0.4 * f.scale])
            d = target - pos
            dist = float(np.linalg.norm(d))
            if dist > self.RANGE or dist < 1e-6:
                continue
            angle = math.acos(float(np.clip(axis @ d / dist, -1.0, 1.0)))
            if angle > self.CONE + math.atan2(0.3 * f.scale, dist):
                continue
            hit = mujoco.mj_ray(self.scene.model, data, pos, d / dist, self._group, 1, self.base, self._geomid)
            if 0 <= hit < dist - 0.05:
                continue
            hit_any = True
            if self.fires.douse(name, self.RATE * dt, data.time):
                out.append(name)
        if hit_any:
            self.on_target += dt
        return out
