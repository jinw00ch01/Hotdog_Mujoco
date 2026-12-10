"""라이다: 로봇 위 lidar 사이트에서 광선을 쏴 거리를 잰다.

MJCF rangefinder 센서를 수백 개 두면 매 물리 스텝(500 Hz)마다 전부 계산되어 느리다.
그래서 필요한 때(보통 10 Hz)에만 mj_multiRay 로 한 번에 계산한다.
불 · 연기 같은 시각 전용 도형과 로봇 자신은 맞지 않는다 (geom group 0 만 대상).
"""

from __future__ import annotations

import mujoco
import numpy as np


class Lidar:
    def __init__(self, model: mujoco.MjModel, site: str, n_rays: int = 360,
                 fov: float = 2 * np.pi, max_range: float = 15.0,
                 elevations: tuple[float, ...] = (0.0,), exclude_body: str | None = None):
        """elevations 에 각도(rad)를 여러 개 주면 그만큼 층이 있는 3D 라이다가 된다."""
        self.model = model
        self.site_id = model.site(site).id
        self.max_range = max_range
        self.angles = -fov / 2 + fov * np.arange(n_rays) / n_rays
        self.elevations = np.asarray(elevations, dtype=float)
        az, el = np.meshgrid(self.angles, self.elevations)          # (층, 광선)
        self._local = np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)], -1)
        self.shape = az.shape
        n = az.size
        self._dist = np.zeros(n)
        self._geomid = np.zeros(n, dtype=np.int32)
        self._group = np.array([1, 0, 0, 0, 0, 0], dtype=np.uint8)
        self._exclude = model.body(exclude_body).id if exclude_body else -1

    def scan(self, data: mujoco.MjData) -> np.ndarray:
        """거리 (층, 광선) [m]. 아무것도 맞지 않으면 max_range."""
        pos = data.site_xpos[self.site_id]
        rot = data.site_xmat[self.site_id].reshape(3, 3)
        self._world = self._local.reshape(-1, 3) @ rot.T
        mujoco.mj_multiRay(self.model, data, pos, self._world.flatten(), self._group, True,
                           self._exclude, self._geomid, self._dist, None, self._dist.size,
                           self.max_range)
        dist = np.where((self._dist < 0) | (self._dist > self.max_range), self.max_range, self._dist)
        self.origin = pos.copy()
        self.ranges = dist.reshape(self.shape)
        return self.ranges

    def points(self) -> np.ndarray:
        """마지막 scan 에서 실제로 맞은 점들의 세계 좌표 (N, 3)."""
        flat = self.ranges.reshape(-1)
        hit = flat < self.max_range - 1e-6
        return self.origin + self._world[hit] * flat[hit, None]
