"""층마다의 2차원 점유 격자 지도.

모델 안의 충돌 도형(벽 · 가구 · 계단) 가운데, 그 층 바닥에서 로봇 몸 높이 사이에 걸치는 것의 발자국을
격자에 칠한다. 소방 로봇이 받아 든 건물 평면도 + 가구 배치도에 해당한다. 불과 사람은 넣지 않는다.
임무 중에 찾으면 그때 접근 금지 구역으로 더한다 (C++ 쪽 GridMap).

층마다 두 겹을 만든다.
    occ  : 바닥에서 로봇 키 사이에 걸치는 것. 지나갈 수 없는 칸.
    high : 허리 높이 위까지 올라오는 것 (벽, 장, 선반). 시야와 물줄기를 가리는 칸.
격자는 모든 층이 같은 범위를 쓴다: (x0, y0) 에서 시작하고 한 칸은 RES 미터. occ[iy, ix] = 1 이면 막힌 칸.
"""

from __future__ import annotations

from dataclasses import dataclass

import mujoco
import numpy as np

from ..world.building import BuildingConfig

RES = 0.1
BAND = (0.06, 0.75)          # 바닥에서 이 높이 사이에 걸치는 도형만 장애물로 본다 (로봇 키 약 0.55 m)
HIGH_BAND = (0.85, 1.25)     # 이 높이에 걸치는 도형은 시야를 가린다
MARGIN = (1.0, 4.0, 1.0, 1.0)   # 건물 바깥으로 넓히는 폭: 서, 남(출입구 앞 거리), 동, 북


@dataclass
class FloorGrid:
    floor: int
    occ: np.ndarray              # (ny, nx) uint8
    high: np.ndarray             # (ny, nx) uint8
    x0: float
    y0: float
    res: float = RES

    @property
    def shape(self):
        return self.occ.shape

    def cell(self, x: float, y: float) -> tuple[int, int]:
        return int((x - self.x0) / self.res), int((y - self.y0) / self.res)

    def is_free(self, x: float, y: float) -> bool:
        ix, iy = self.cell(x, y)
        ny, nx = self.occ.shape
        return 0 <= ix < nx and 0 <= iy < ny and not self.occ[iy, ix]


def _footprints(model: mujoco.MjModel, data: mujoco.MjData, skip_bodies: set[int]):
    """충돌하는 도형마다 (z 범위, 발자국) 을 돌려준다. 발자국은 ("disc", cx, cy, r) 또는 ("poly", 꼭짓점 4개)."""
    out = []
    corners = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)], dtype=float)
    for g in range(model.ngeom):
        if model.geom_contype[g] == 0 and model.geom_conaffinity[g] == 0:
            continue
        if model.geom_type[g] == mujoco.mjtGeom.mjGEOM_PLANE or model.geom_bodyid[g] in skip_bodies:
            continue
        pos, rot = data.geom_xpos[g], data.geom_xmat[g].reshape(3, 3)
        center, half = model.geom_aabb[g, :3], model.geom_aabb[g, 3:]
        pts = pos + (center + corners * half) @ rot.T
        z0, z1 = pts[:, 2].min(), pts[:, 2].max()
        vertical = abs(rot[2, 2]) > 0.999
        if model.geom_type[g] in (mujoco.mjtGeom.mjGEOM_CYLINDER, mujoco.mjtGeom.mjGEOM_SPHERE) and vertical:
            out.append((z0, z1, ("disc", pos[0], pos[1], float(model.geom_size[g, 0]))))
        elif vertical:
            # z 축 둘레로만 돌아간 도형: 발자국은 돌아간 직사각형 그대로
            c = pos + center @ rot.T
            ax, ay = rot[:2, 0] * half[0], rot[:2, 1] * half[1]
            out.append((z0, z1, ("poly", np.array([c[:2] + ax + ay, c[:2] - ax + ay, c[:2] - ax - ay, c[:2] + ax - ay]))))
        else:
            lo, hi = pts[:, :2].min(0), pts[:, :2].max(0)
            out.append((z0, z1, ("poly", np.array([[hi[0], hi[1]], [lo[0], hi[1]], [lo[0], lo[1]], [hi[0], lo[1]]]))))
    return out


def _paint(occ: np.ndarray, x0: float, y0: float, res: float, shape) -> None:
    ny, nx = occ.shape
    if shape[0] == "disc":
        _, cx, cy, r = shape
        lo, hi = np.array([cx - r, cy - r]), np.array([cx + r, cy + r])
    else:
        poly = shape[1]
        lo, hi = poly.min(0), poly.max(0)
    ix0, iy0 = max(int((lo[0] - x0) / res), 0), max(int((lo[1] - y0) / res), 0)
    ix1, iy1 = min(int((hi[0] - x0) / res) + 1, nx), min(int((hi[1] - y0) / res) + 1, ny)
    if ix0 >= ix1 or iy0 >= iy1:
        return
    # 칸의 네 귀와 가운데 가운데 하나라도 도형 안이면 막힌 칸 (얇은 벽도 빠지지 않게 칸을 반 칸 부풀려 본다)
    xs = x0 + (np.arange(ix0, ix1) + 0.5) * res
    ys = y0 + (np.arange(iy0, iy1) + 0.5) * res
    gx, gy = np.meshgrid(xs, ys)
    pad = res * 0.5
    if shape[0] == "disc":
        inside = (gx - cx) ** 2 + (gy - cy) ** 2 <= (r + pad) ** 2
    else:
        inside = np.ones_like(gx, dtype=bool)
        n = len(poly)
        for k in range(n):                       # 반시계 방향 꼭짓점: 모든 변의 왼쪽에 있으면 안
            a, b = poly[k], poly[(k + 1) % n]
            edge = b - a
            length = np.hypot(*edge) + 1e-12
            inside &= (edge[0] * (gy - a[1]) - edge[1] * (gx - a[0])) / length >= -pad
    occ[iy0:iy1, ix0:ix1] |= inside.astype(np.uint8)


def unmapped_bodies(model: mujoco.MjModel, prefixes=("go2/", "go2b/", "drone/", "person_")) -> set[int]:
    """지도에 넣지 않는 것: 로봇들과 드론, 사람."""
    return {b for b in range(model.nbody) if model.body(b).name.startswith(prefixes)}


def build_grids(model: mujoco.MjModel, data: mujoco.MjData, cfg: BuildingConfig, res: float = RES,
                band=BAND, high_band=HIGH_BAND, roof: bool = False) -> dict[int, FloorGrid]:
    """모든 층의 점유 격자. data 는 mj_forward 가 끝난 상태여야 한다 (도형의 세계 좌표를 쓴다).

    roof=True 면 옥상(roof_level 층)의 지도도 만든다 (로봇은 옥상에 가지 않고, 대피하는 사람이 쓴다).
    """
    x0, y0 = -MARGIN[0], -MARGIN[1]
    nx = int(round((cfg.size_x + MARGIN[0] + MARGIN[2]) / res))
    ny = int(round((cfg.size_y + MARGIN[1] + MARGIN[3]) / res))
    shapes = _footprints(model, data, unmapped_bodies(model))
    grids = {}
    for floor in range(1, (cfg.roof_level if roof else cfg.floors) + 1):
        zf = cfg.floor_z(floor)
        occ = np.zeros((ny, nx), dtype=np.uint8)
        high = np.zeros((ny, nx), dtype=np.uint8)
        for z0, z1, shape in shapes:
            if z1 > zf + band[0] and z0 < zf + band[1]:
                _paint(occ, x0, y0, res, shape)
            if z1 > zf + high_band[0] and z0 < zf + high_band[1]:
                _paint(high, x0, y0, res, shape)
        grid = FloorGrid(floor, occ, high, x0, y0, res)
        # 계단실은 층 지도에서 막아 둔다. 계단은 정해 둔 계단 경로로만 지난다 (윗층에서는 내려가는 구멍이기도 하다)
        ix, iy = grid.cell(cfg.stair_x0, cfg.stair_y0)
        occ[iy:, ix:] = 1
        if floor > 1:                            # 2층부터는 건물 밖이 허공이다
            jx0, jy0 = grid.cell(0.0, 0.0)
            jx1, jy1 = grid.cell(cfg.size_x, cfg.size_y)
            occ[:jy0, :] = 1
            occ[jy1:, :] = 1
            occ[:, :jx0] = 1
            occ[:, jx1:] = 1
        grids[floor] = grid
    return grids
