"""임무 결과 그림: 층마다 지도 위에 지나간 길, 살필 곳, 불, 사람을 그린다."""

from __future__ import annotations

import numpy as np
from PIL import Image, ImageDraw

from . import core

SCALE = 4                # 격자 한 칸을 그림의 몇 픽셀로 (기본값)
SOUTH = 2.6              # 건물 남쪽으로 이만큼까지만 그린다 (m)
STATE_COLOR = {core.SEARCH: (40, 110, 220), core.SCAN: (40, 110, 220), core.APPROACH: (235, 140, 20),
               core.EXTINGUISH: (220, 40, 40), core.STAIRS: (120, 60, 180), core.RETURN: (110, 110, 110),
               core.RECOVER: (0, 0, 0)}


def draw_floor(runner, floor: int, scale: int = SCALE) -> Image.Image:
    g = runner.grids[floor]
    ny, nx = g.occ.shape
    img = np.full((ny, nx, 3), 245, dtype=np.uint8)
    img[g.occ > 0] = (150, 150, 150)
    img[(g.occ > 0) & (g.high > 0)] = (60, 60, 60)
    im = Image.fromarray(img[::-1]).resize((nx * scale, ny * scale), Image.NEAREST)
    k = scale / SCALE
    dr = ImageDraw.Draw(im)

    def px(x, y):
        return (x - g.x0) / g.res * scale, (ny - (y - g.y0) / g.res) * scale

    def dot(x, y, r, **kw):
        cx, cy = px(x, y)
        r *= k
        dr.ellipse([cx - r, cy - r, cx + r, cy + r], **kw)

    # 지나간 길 (상태마다 색)
    tr = runner.track
    for i in range(1, len(tr.xy)):
        if tr.floor[i] != floor or tr.floor[i - 1] != floor:
            continue
        dr.line([px(*tr.xy[i - 1]), px(*tr.xy[i])], fill=STATE_COLOR.get(tr.state[i], (40, 110, 220)), width=2)
    for x, y, scan, state in runner.core.viewpoints(floor):
        color = {0: (160, 160, 160), 1: (30, 160, 70), 2: (200, 0, 200)}[state]
        dot(x, y, 6, outline=color, width=2)
    sc = runner.scene.scenario
    for f in sc.fires:
        if f.floor == floor:
            burning = runner.fires.burning(f.name)
            dot(f.x, f.y, 7, fill=(230, 60, 20) if burning else None, outline=(230, 60, 20), width=2)
    for p in sc.people:
        if p.floor == floor:
            found = p.name in runner.detector.seen
            dot(p.x, p.y, 6, fill=(20, 140, 230) if found else None, outline=(20, 140, 230), width=2)
    dr.text((6, 4), f"{floor}F", fill=(0, 0, 0))
    bottom = int(px(0.0, -SOUTH)[1])
    return im.crop((0, 0, im.width, min(bottom, im.height)))


def draw_map(runner, floors: list[int] | None = None, columns: int = 2, scale: int = SCALE) -> Image.Image:
    """층마다 지도 위에 지나간 길을 그린다.

    빨강 원: 불 (속이 빈 것은 꺼진 불), 파랑 원: 사람 (속이 찬 것은 찾은 사람), 초록 고리: 둘러본 곳.
    길의 색: 파랑 수색, 주황 불로 접근, 빨강 소화, 보라 계단으로 가는 길과 계단, 회색 복귀.
    """
    floors = floors or list(range(1, int(runner.core.config.top_floor) + 1))
    tiles = [draw_floor(runner, f, scale) for f in floors]
    w, h = tiles[0].size
    columns = min(columns, len(tiles))
    rows = (len(tiles) + columns - 1) // columns
    out = Image.new("RGB", (columns * w + (columns - 1) * 8, rows * h + (rows - 1) * 8), (255, 255, 255))
    for i, t in enumerate(tiles):
        out.paste(t, ((i % columns) * (w + 8), (i // columns) * (h + 8)))
    return out
