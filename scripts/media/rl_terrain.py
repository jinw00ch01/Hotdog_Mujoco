#!/usr/bin/env python3
"""학습 지형(hotdog/rl/terrain.py, 씨앗 0)의 높이 표를 위에서 본 그림으로 그리고 열 · 행을 적는다 (.venv-rl 로 실행)."""

import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib import font_manager
from matplotlib.colors import LightSource

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from hotdog.rl.terrain import TerrainConfig, generate  # noqa: E402

for f in ("NanumGothic.ttf", "NanumGothicBold.ttf"):
    font_manager.fontManager.addfont(f"/usr/share/fonts/truetype/nanum/{f}")
plt.rcParams.update({"font.family": "NanumGothic", "axes.unicode_minus": False})
INK, MUTED = "#191919", "#666666"

cfg = TerrainConfig()
t = generate(cfg)
h = t.heights
sx, sy = t.size
shade = LightSource(azdeg=315, altdeg=40).shade(h, cmap=plt.cm.gray, vert_exag=6, dx=cfg.res, dy=cfg.res,
                                                 blend_mode="soft", vmin=h.min() - 1.5, vmax=h.max() + 0.6)
fig, ax = plt.subplots(figsize=(15, 8.6), dpi=130)
ax.imshow(shade, origin="lower", extent=(0, sx, 0, sy), interpolation="bilinear")
b, tile = cfg.border, cfg.tile
names = {"flat": "평지", "rough": "울퉁불퉁", "stairs_up": "오르는 계단 (구덩이)", "stairs_down": "내려가는 계단 (피라미드)"}
start = 0
kinds = list(cfg.columns)
while start < len(kinds):                              # 같은 종류가 이어진 열을 한 묶음으로 적는다
    end = start
    while end + 1 < len(kinds) and kinds[end + 1] == kinds[start]:
        end += 1
    x0, x1 = b + start * tile, b + (end + 1) * tile
    ax.annotate("", (x0 + 0.4, sy + 1.2), (x1 - 0.4, sy + 1.2), arrowprops=dict(arrowstyle="-", color=INK, lw=1.5),
                annotation_clip=False)
    n = end - start + 1
    ax.text((x0 + x1) / 2, sy + 2.2, f"{names[kinds[start]]}\n{n}열" if n > 1 else f"{names[kinds[start]]}\n1열",
            ha="center", va="bottom", fontsize=11, color=INK)
    start = end + 1
for lv in range(cfg.levels):
    d = lv / (cfg.levels - 1)
    riser = cfg.riser[0] + (cfg.riser[1] - cfg.riser[0]) * d
    amp = 0.01 + 0.05 * d
    ax.text(-1.0, b + (lv + 0.5) * tile, f"난이도 {lv}   단 {riser * 100:.1f} cm · 요철 ±{amp * 100:.1f} cm", ha="right",
            va="center", fontsize=10, color=INK)
for k in range(len(kinds) + 1):
    ax.plot([b + k * tile] * 2, [b, sy - b], color="#257de0", lw=0.5, alpha=0.5)
for k in range(cfg.levels + 1):
    ax.plot([b, sx - b], [b + k * tile] * 2, color="#257de0", lw=0.5, alpha=0.5)
ax.set_xlim(0, sx)
ax.set_ylim(0, sy)
ax.set_xlabel(f"x (m)   한 칸 {tile:g} m x {tile:g} m, 높이 간격 {cfg.res * 100:g} cm, 디딤판 {cfg.tread[0] * 100:g} ~ "
              f"{cfg.tread[1] * 100:g} cm (칸마다 무작위), 테두리 평지 {cfg.border:g} m", color=MUTED)
ax.set_yticks([])
ax.tick_params(colors=MUTED)
for s in ax.spines.values():
    s.set_visible(False)
fig.suptitle(f"학습 지형: 종류 {len(kinds)}열 x 난이도 {cfg.levels}행 = {len(kinds) * cfg.levels}칸 "
             f"({sx:g} m x {sy:g} m, 위에서 본 높이 표에 음영을 준 그림)", x=0.01, ha="left", fontsize=13, color=INK)
fig.tight_layout(rect=(0, 0, 1, 0.96))
out = ROOT / "docs" / "assets" / "rl" / "terrain.png"
fig.savefig(out, facecolor="white")
print(out, h.shape, f"{sx} x {sy} m", "min", h.min(), "max", h.max())
for lv in range(cfg.levels):
    d = lv / (cfg.levels - 1)
    print(lv, round(cfg.riser[0] + (cfg.riser[1] - cfg.riser[0]) * d, 4), round(0.01 + 0.05 * d, 4))
