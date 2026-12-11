"""실내 마감: 방 용도에 맞는 바닥재, 천장, 천장등.

모두 충돌이 없는 얇은 판(visual)이라 물리에는 영향을 주지 않는다. 등은 조명 기구 모양의
발광 판과 그 아래의 실제 광원으로 이루어진다.
"""

from __future__ import annotations

from .building import BuildingConfig, _Xml

# 방 용도(layout.py 의 배치 함수 이름) -> 바닥재
FLOOR_FINISH = {
    "store": "tile", "cafe": "tile", "kitchen_room": "tile", "break_room": "tile",
    "office": "carpet", "meeting": "carpet", "control_room": "carpet", "study": "carpet",
    "bedroom": "wood_floor", "living_room": "wood_floor",
    "storage": "concrete", "server_room": "tile_dark",
}
T = 0.004                 # 마감 판 두께
LAMP_INTENSITY = 3500      # 천장등 하나의 광도 (cd)
LAMP_COLOR = "1.0 0.95 0.86"
ROOF_ASSEMBLY = (14.5, 6.0)   # 옥상 대피 장소(바닥에 그린 원)의 가운데 (x, y)


def lamp_positions(cfg: BuildingConfig) -> list[tuple[str, float, float]]:
    """한 층의 천장등 위치 (이름, x, y)."""
    rooms = cfg.rooms()
    out = []
    for name, (x0, x1, y0, y1) in rooms.items():
        if name in ("corridor", "lobby", "stair_front"):
            continue
        out.append((name.lower(), (x0 + x1) / 2, (y0 + y1) / 2))
    x0, x1, y0, y1 = rooms["corridor"]
    n = max(1, round((x1 - x0) / 5.6))
    out += [(f"corridor{k}", x0 + (k + 0.5) * (x1 - x0) / n, (y0 + y1) / 2) for k in range(n)]
    x0, x1, y0, y1 = rooms["lobby"]
    out += [(f"lobby{k}", (x0 + x1) / 2, y0 + (k + 0.5) * (y1 - y0) / 3) for k in range(3)]
    x0, x1, y0, y1 = rooms["stair_front"]
    out.append(("stair_front", (x0 + x1) / 2, (y0 + y1) / 2))
    return out


def interior_xml(cfg: BuildingConfig, lamp_shadows: bool = True) -> str:
    from .layout import floor_plan

    x = _Xml()
    BX, BY, H = cfg.size_x, cfg.size_y, cfg.floor_height
    xa, sy0, xr, tp = cfg.stair_x0, cfg.stair_y0, cfg.rooms_x1, cfg.partition
    rooms = cfg.rooms()
    lights = []
    for f in range(1, cfg.floors + 1):
        z0 = cfg.floor_z(f)
        plan = floor_plan(f)
        # 바닥재
        for name, (x0, x1, y0, y1) in rooms.items():
            use = plan[name].__name__ if name in plan else ""
            x.box(f"f{f}_finish_{name}", x0, x1, y0, y1, z0, z0 + T, FLOOR_FINISH.get(use, "tile"), cls="visual")
        x.box(f"f{f}_finish_gap", xr, xa, sy0 - tp, sy0, z0, z0 + T, "tile", cls="visual")
        if f == 1:
            x.box("f1_finish_stairwell", xa, BX, sy0, BY, z0, z0 + T, "concrete", cls="visual")
        zc = z0 + H - cfg.slab                       # 천장 높이
        x.box(f"f{f}_ceiling_west", 0, xa, 0, BY, zc - T, zc, "ceiling", cls="visual")
        x.box(f"f{f}_ceiling_east", xa, BX, 0, sy0, zc - T, zc, "ceiling", cls="visual")
        # 천장등
        for name, lx, ly in lamp_positions(cfg):
            zl = zc - T - 0.03
            x.box(f"f{f}_lamp_{name}", lx - 0.3, lx + 0.3, ly - 0.3, ly + 0.3, zl, zl + 0.03, "lamp_on", cls="visual")
            x.box(f"f{f}_lamp_{name}_rim", lx - 0.33, lx + 0.33, ly - 0.33, ly + 0.33, zl + 0.012, zl + 0.031,
                  "frame", cls="visual")
            lights.append(
                f'<light name="f{f}_lamp_{name}" type="point" pos="{lx:.3f} {ly:.3f} {zl - 0.3:.3f}" '
                f'diffuse="{LAMP_COLOR}" attenuation="1 0.05 0.03" range="9" '
                f'intensity="{LAMP_INTENSITY}" bulbradius="0.2" castshadow="{str(lamp_shadows).lower()}"/>')
        # 계단실 벽등
        zs = z0 + 2.2
        x.box(f"f{f}_stair_lamp", BX - 0.05, BX - 0.01, BY - 1.9, BY - 0.8, zs, zs + 0.12, "lamp_on", cls="visual")
        lights.append(
            f'<light name="f{f}_stair_lamp" type="point" pos="{BX - 0.35:.3f} {BY - 1.35:.3f} {zs:.3f}" '
            f'diffuse="{LAMP_COLOR}" attenuation="1 0.05 0.03" range="8" intensity="{LAMP_INTENSITY * 0.6:.0f}" '
            f'castshadow="false"/>')
    # 옥상: 방수 바닥, 대피 장소 표시(가운데 원과 H), 옥탑 안의 등
    zr = cfg.floor_z(cfg.roof_level)
    x.box("roof_finish_west", 0, xa, 0, BY, zr, zr + T, "roof_deck", cls="visual")
    x.box("roof_finish_east", xa, BX, 0, sy0 - tp, zr, zr + T, "roof_deck", cls="visual")
    cx, cy = ROOF_ASSEMBLY
    x.lines.append(f'<geom name="roof_pad" class="visual" type="cylinder" material="roof_pad" '
                   f'pos="{cx} {cy} {zr + T + 0.001:.4f}" size="3.2 0.001"/>')
    x.lines.append(f'<geom name="roof_pad_ring" class="visual" type="cylinder" material="marking" '
                   f'pos="{cx} {cy} {zr + T:.4f}" size="3.45 0.001"/>')
    for name, x0, x1, y0, y1 in (("l", -1.0, -0.6, -1.3, 1.3), ("r", 0.6, 1.0, -1.3, 1.3), ("m", -0.6, 0.6, -0.2, 0.2)):
        x.box(f"roof_pad_h_{name}", cx + x0, cx + x1, cy + y0, cy + y1, zr + T + 0.002, zr + T + 0.004, "marking",
              cls="visual")
    zs = zr + 2.1
    x.box("roof_stair_lamp", BX - 0.05, BX - 0.01, BY - 1.9, BY - 0.8, zs, zs + 0.12, "lamp_on", cls="visual")
    lights.append(
        f'<light name="roof_stair_lamp" type="point" pos="{BX - 0.35:.3f} {BY - 1.35:.3f} {zs:.3f}" '
        f'diffuse="{LAMP_COLOR}" attenuation="1 0.05 0.03" range="8" intensity="{LAMP_INTENSITY * 0.6:.0f}" '
        f'castshadow="false"/>')
    return "\n    ".join(x.lines + lights)
