"""감지기를 재 볼 자리를 고른다: 건물 안 빈 칸(Hotdog), 남쪽 외벽 앞과 옥상 위(드론). 다른 스크립트가 불러 쓴다."""

from __future__ import annotations

import math

import numpy as np


def free_poses(grid, count: int, rng, margin: float = 0.45):
    """지도에서 벽과 가구로부터 margin 넘게 떨어진 빈 칸을 count 개 고른다 (scripts/perception_test.py 와 같은 방법)."""
    occ = grid.occ.astype(bool)
    k = int(round(margin / grid.res))
    blocked = occ.copy()
    for dy in range(-k, k + 1):
        for dx in range(-k, k + 1):
            if dx * dx + dy * dy <= k * k:
                blocked |= np.roll(np.roll(occ, dy, 0), dx, 1)
    iy, ix = np.nonzero(~blocked)
    pick = rng.choice(len(ix), size=min(count, len(ix)), replace=False)
    return [(grid.x0 + (ix[i] + 0.5) * grid.res, grid.y0 + (iy[i] + 0.5) * grid.res, rng.uniform(-np.pi, np.pi))
            for i in pick]


def drone_poses(cfg, count: int, rng, standoff=(7.0, 15.0)):
    """남쪽 외벽에서 standoff (m) 떨어져 북쪽을 보는 자리 count 개: (x, y, z, yaw). 높이는 1층 ~ 옥상."""
    out = []
    for _ in range(count):
        x = rng.uniform(1.0, cfg.size_x - 1.0)
        y = -rng.uniform(*standoff)
        z = rng.uniform(1.5, cfg.floor_z(cfg.roof_level) + 1.5)
        out.append((float(x), float(y), float(z), math.pi / 2 + float(rng.uniform(-0.25, 0.25))))
    return out


def roof_poses(cfg, count: int, rng, height=(4.0, 9.0)):
    """옥상 위 height (m) 에 떠서 아래를 보는 자리 count 개: (x, y, z, yaw)."""
    z0 = cfg.floor_z(cfg.roof_level)
    return [(float(rng.uniform(2.0, cfg.size_x - 2.0)), float(rng.uniform(2.0, cfg.size_y - 2.0)),
             float(z0 + rng.uniform(*height)), math.pi / 2) for _ in range(count)]
