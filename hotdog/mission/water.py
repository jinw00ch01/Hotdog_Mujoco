"""물대포: 노즐에서 물 구슬을 쏘고, 맞은 불의 HP 를 줄인다.

구슬 하나하나의 운동과 "불에 맞았는가" 는 C++ (cpp/include/hotdog/water.hpp)이 계산한다. 건물의 모양은 MuJoCo 가
알고 있으므로, 여기서는 구슬이 이번에 지나간 선분마다 광선을 쏘아 벽 · 바닥 · 가구에 닿았는지를 알려 준다.
C++ 이 내놓은 불의 HP 는 FireField 에 옮겨 적고, 날고 있는 알갱이는 장면의 공(WaterPool)으로 그린다.
"""

from __future__ import annotations

import mujoco
import numpy as np

from ..scene import Scene, WaterPool
from ..world.firefield import FireField
from . import core

# 물이 노즐을 떠나는 속도 (m/s). 임무의 조준 계산도 이 값을 쓴다. 계단 앞에서 4 m 떨어진, 1.35 m 높은 계단참의
# 불까지 닿아야 해서 8.5 다 (7.4 아래면 닿지 않는다)
WATER_SPEED = 8.5
DROPS = 96               # 화면에 그릴 물 구슬의 수 (make_scene 의 water_drops)
HIT_RADIUS = 0.38        # 불의 부피: 반지름과 높이 (불의 scale 에 곱한다). 불꽃 덩어리의 크기와 같다
HIT_HEIGHT = 1.0


class WaterJet:
    def __init__(self, scene: Scene, fires: FireField, speed: float = WATER_SPEED, seed: int = 1):
        self.scene, self.fires = scene, fires
        m = scene.model
        config = core.default_water_config()
        config.speed = speed
        config.seed = seed
        self.core = core.WaterCore(config)
        self.config = config
        cfg = scene.cfg
        self.names: list[str] = []
        for name, f in fires.fires.items():
            self.core.add_fire(f.x, f.y, cfg.floor_z(f.floor) + f.dz, HIT_RADIUS * f.scale, HIT_HEIGHT * f.scale,
                               fires.hp[name])
            self.names.append(name)
        self.pool = WaterPool(m, scene.water_tag)             # 로봇마다 제 알갱이 도형을 쓴다
        self.shared = False                                   # 다른 물대포도 같은 불을 끄는가 (로봇이 여러 대일 때)
        self.site = scene.robot.nozzle_site
        self.barrel = int(m.site_bodyid[self.site])           # 포신 자신에게는 맞지 않는다
        self._group = np.array([1, 0, 0, 0, 0, 0], dtype=np.uint8)
        self._geomid = np.zeros(1, dtype=np.int32)
        self._normal = np.zeros(3)
        self._vel = np.zeros(6)
        self.active = False                                   # 날고 있는 알갱이가 있는가

    def close(self):
        self.core.close()

    def step(self, data: mujoco.MjData, dt: float, spraying: bool) -> list[str]:
        """dt 초만큼 진행한다. spraying 이면 그동안 물을 쏜다. 이번에 꺼진 불의 이름들을 돌려준다."""
        if not spraying and not self.active:
            return []
        m = self.scene.model
        if self.shared:                 # 다른 로봇이 그동안 깎아 놓은 HP 에서 이어 간다
            for fire, name in enumerate(self.names):
                self.core.set_fire_hp(fire, self.fires.hp[name])
        nozzle = data.site_xpos[self.site]
        axis = data.site_xmat[self.site].reshape(3, 3)[:, 0]
        mujoco.mj_objectVelocity(m, data, mujoco.mjtObj.mjOBJ_SITE, self.site, self._vel, 0)
        seg = self.core.begin(dt, spraying, nozzle, axis, self._vel[3:])
        fraction = np.full(len(seg), -1.0)
        normal = np.zeros((len(seg), 3))
        for i, s in enumerate(seg):
            x = mujoco.mj_ray(m, data, s[:3], s[3:] - s[:3], self._group, 1, self.barrel, self._geomid, self._normal)
            if 0.0 <= x <= 1.0:
                fraction[i] = x
                normal[i] = self._normal
        out = []
        for fire in self.core.end(fraction, normal):
            name = self.names[fire]
            if self.fires.set_hp(name, self.core.fire_hp(fire), data.time):
                out.append(name)
        xyz, kind = self.core.particles()
        self.active = len(xyz) > 0
        self.pool.show(xyz, kind)
        return out

    def clear(self):
        """날고 있는 물을 치운다."""
        self.core.clear()
        self.pool.clear()
        self.active = False

    def reset(self):
        """물을 치우고, 불의 HP 를 FireField 에 적힌 값으로 되돌린다 (불을 되살린 뒤에 부른다)."""
        self.clear()
        for fire, name in enumerate(self.names):
            self.core.set_fire_hp(fire, self.fires.hp[name])

    @property
    def stats(self) -> core.WaterStats:
        return self.core.stats()
