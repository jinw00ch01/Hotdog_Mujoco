"""학습 지형: 난이도(행) x 종류(열) 로 나눈 칸들을 하나의 높이맵(hfield)에 그린다.

종류
- flat: 평지
- rough: 울퉁불퉁한 바닥
- stairs_up: 가운데가 가장 낮은 계단 구덩이. 가운데에서 출발하면 어느 쪽으로 가든 계단을 올라간다.
- stairs_down: 가운데가 가장 높은 계단 피라미드. 가운데에서 출발하면 계단을 내려간다.

계단의 단 높이는 난이도에 따라 4 cm 에서 18 cm 까지 (건물 계단은 15 cm), 디딤판은 26~34 cm (건물은 28 cm).
칸 가장자리는 모두 높이 0 이라 옆 칸으로 걸어 나가도 절벽이 없다.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

KINDS = ("flat", "rough", "stairs_up", "stairs_down")


@dataclass
class TerrainConfig:
    tile: float = 8.0                 # 한 칸의 한 변 (m)
    res: float = 0.05                 # 높이맵 간격 (m)
    levels: int = 10                  # 난이도 단계 수 (행)
    columns: tuple = ("flat", "rough", "rough") + ("stairs_up",) * 12 + ("stairs_down",) * 5
    border: float = 4.0               # 지도 바깥 테두리 평지 (m)
    platform: float = 1.0             # 계단 가운데 평평한 곳의 반 폭 (m)
    riser: tuple = (0.04, 0.18)       # 난이도 0 과 최고 난이도의 단 높이 (m)
    tread: tuple = (0.26, 0.34)       # 디딤판 깊이 범위 (m)
    seed: int = 0


@dataclass
class Terrain:
    cfg: TerrainConfig
    heights: np.ndarray               # (행, 열) 높이 (m), 행 = y, 열 = x
    x0: float                         # heights[0, 0] 의 세계 좌표
    y0: float
    origins: np.ndarray               # (levels, columns, 3) 각 칸 가운데의 세계 좌표 (z = 지면 높이)
    kinds: list = field(default_factory=list)

    @property
    def size(self) -> tuple[float, float]:
        rows, cols = self.heights.shape
        return (cols - 1) * self.cfg.res, (rows - 1) * self.cfg.res

    def hfield_xml(self, name: str = "terrain") -> tuple[str, str]:
        """(asset XML, geom XML). 높이 값은 compile 뒤에 fill_hfield 로 넣는다."""
        rows, cols = self.heights.shape
        sx, sy = self.size
        lo, hi = float(self.heights.min()), float(self.heights.max())
        cx, cy = self.x0 + sx / 2, self.y0 + sy / 2
        asset = (f'<hfield name="{name}" nrow="{rows}" ncol="{cols}" '
                 f'size="{sx / 2:.4f} {sy / 2:.4f} {max(hi - lo, 1e-3):.4f} 0.5"/>')
        geom = f'<geom name="{name}" type="hfield" hfield="{name}" pos="{cx:.4f} {cy:.4f} {lo:.4f}"/>'
        return asset, geom

    def fill_hfield(self, model, name: str = "terrain") -> None:
        h = model.hfield(name)
        lo, hi = self.heights.min(), self.heights.max()
        data = (self.heights - lo) / max(hi - lo, 1e-3)
        model.hfield_data[h.adr[0]:h.adr[0] + data.size] = data.ravel()

    def height_at(self, x, y):
        """세계 좌표 (x, y) 의 지면 높이 (가까운 격자 값)."""
        rows, cols = self.heights.shape
        c = np.clip(np.round((np.asarray(x) - self.x0) / self.cfg.res).astype(int), 0, cols - 1)
        r = np.clip(np.round((np.asarray(y) - self.y0) / self.cfg.res).astype(int), 0, rows - 1)
        return self.heights[r, c]


def _stairs(n: int, res: float, platform: float, riser: float, tread: float, up: bool) -> np.ndarray:
    """한 칸(n x n 격자)의 피라미드 계단. up=True 면 가운데가 가장 낮다."""
    half = (n - 1) * res / 2
    coord = np.arange(n) * res - half
    r = np.maximum(np.abs(coord)[None, :], np.abs(coord)[:, None])     # 가운데에서의 체비쇼프 거리
    steps = int((half - platform) // tread)
    k = np.clip(np.ceil((r - platform) / tread), 0, steps)                # 가운데에서 몇 번째 단인가
    return (-(steps - k) if up else (steps - k)) * riser


def generate(cfg: TerrainConfig | None = None) -> Terrain:
    cfg = cfg or TerrainConfig()
    rng = np.random.default_rng(cfg.seed)
    n = int(round(cfg.tile / cfg.res))
    b = int(round(cfg.border / cfg.res))
    rows, cols = cfg.levels * n + 2 * b + 1, len(cfg.columns) * n + 2 * b + 1
    heights = np.zeros((rows, cols), dtype=np.float32)
    origins = np.zeros((cfg.levels, len(cfg.columns), 3))
    for lv in range(cfg.levels):
        d = lv / max(cfg.levels - 1, 1)
        for ci, kind in enumerate(cfg.columns):
            if kind == "flat":
                tile = np.zeros((n, n))
            elif kind == "rough":
                amp = 0.01 + 0.05 * d
                coarse = rng.uniform(-amp, amp, size=(n // 4 + 2, n // 4 + 2))
                tile = np.kron(coarse, np.ones((4, 4)))[:n, :n]            # 20 cm 크기의 울퉁불퉁함
                tile[n // 2 - 10:n // 2 + 10, n // 2 - 10:n // 2 + 10] = 0  # 출발 자리는 평평하게
            else:
                riser = cfg.riser[0] + (cfg.riser[1] - cfg.riser[0]) * d
                tread = rng.uniform(*cfg.tread)
                tile = _stairs(n, cfg.res, cfg.platform, riser, tread, up=(kind == "stairs_up"))
            r0, c0 = b + lv * n, b + ci * n
            heights[r0:r0 + n, c0:c0 + n] = tile
            origins[lv, ci] = [(c0 + n / 2) * cfg.res, (r0 + n / 2) * cfg.res, 0.0]
    x0 = y0 = 0.0
    t = Terrain(cfg, heights, x0, y0, origins, list(cfg.columns))
    origins[..., 2] = t.height_at(origins[..., 0], origins[..., 1])
    return t
