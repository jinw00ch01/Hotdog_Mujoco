"""가구 · 집기 · 거리 소품.

모든 소품은 기본 도형(상자 · 원기둥 · 타원체)으로 만든다. 소품 좌표계는 바닥 중심이 원점이고
"앞"이 +x 다 (의자는 앉은 사람이 보는 방향, 책상은 사람이 앉는 쪽, 장은 문이 있는 쪽).
상자(box)만 자유롭게 움직이는 물체이고 나머지는 고정이다.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from .building import BuildingConfig

WOOD = "0.58 0.43 0.28 1"
DARKWOOD = "0.36 0.26 0.18 1"
WHITE = "0.92 0.92 0.90 1"
GRAY = "0.62 0.64 0.67 1"
DARK = "0.16 0.16 0.18 1"
BLACK = "0.05 0.05 0.06 1"
RED = "0.80 0.10 0.08 1"
GREEN = "0.18 0.50 0.22 1"
BLUE = "0.20 0.35 0.65 1"
FABRIC = "0.35 0.42 0.52 1"
CARDBOARD = "0.72 0.56 0.36 1"
GLASS = "0.5 0.75 0.9 0.55"


@dataclass
class Prop:
    kind: str
    floor: int
    x: float
    y: float
    yaw: float = 0.0
    dz: float = 0.0
    size: tuple[float, float, float] | None = None   # building 전용: 반치수
    color: str | None = None


# --- 도형 조각 -----------------------------------------------------------------

def _b(cx, cy, cz, hx, hy, hz, rgba, cls="structure", extra=""):
    return (f'<geom class="{cls}" type="box" pos="{cx:.3f} {cy:.3f} {cz:.3f}" '
            f'size="{hx:.3f} {hy:.3f} {hz:.3f}" rgba="{rgba}" {extra}/>')


def _c(cx, cy, z0, z1, r, rgba, cls="structure"):
    return (f'<geom class="{cls}" type="cylinder" pos="{cx:.3f} {cy:.3f} {(z0 + z1) / 2:.3f}" '
            f'size="{r:.3f} {(z1 - z0) / 2:.3f}" rgba="{rgba}"/>')


def _e(cx, cy, cz, rx, ry, rz, rgba, cls="visual"):
    return (f'<geom class="{cls}" type="ellipsoid" pos="{cx:.3f} {cy:.3f} {cz:.3f}" '
            f'size="{rx:.3f} {ry:.3f} {rz:.3f}" rgba="{rgba}"/>')


def _wheel(x, y, r, rgba=BLACK):
    return (f'<geom class="structure" type="cylinder" fromto="{x:.3f} {y - 0.12:.3f} {r:.3f} '
            f'{x:.3f} {y + 0.12:.3f} {r:.3f}" size="{r:.3f}" rgba="{rgba}"/>')


def _legs(hx, hy, z1, r=0.025, rgba=GRAY):
    return [_c(sx * hx, sy * hy, 0, z1, r, rgba) for sx in (-1, 1) for sy in (-1, 1)]


# --- 실내 소품 -----------------------------------------------------------------

def desk(p):
    return [
        _b(0, 0, 0.72, 0.35, 0.70, 0.02, WOOD),
        _b(0, 0.68, 0.35, 0.33, 0.02, 0.35, WOOD), _b(0, -0.68, 0.35, 0.33, 0.02, 0.35, WOOD),
        _b(-0.33, 0, 0.45, 0.015, 0.68, 0.25, WOOD),
        _b(-0.18, 0, 0.79, 0.08, 0.12, 0.01, DARK, "visual"),               # 모니터 받침
        _b(-0.18, 0, 1.00, 0.015, 0.28, 0.17, BLACK, "visual"),             # 모니터
        _b(0.12, 0, 0.75, 0.07, 0.20, 0.008, DARK, "visual"),               # 키보드
    ]


def chair(p):
    c = p.color or BLUE
    return [_b(0, 0, 0.45, 0.22, 0.22, 0.03, c), _b(-0.21, 0, 0.75, 0.025, 0.22, 0.27, c),
            _c(0, 0, 0.05, 0.42, 0.03, GRAY), _c(0, 0, 0, 0.05, 0.25, DARK)]


def cabinet(p):
    return [_b(0, 0, 0.9, 0.225, 0.45, 0.9, p.color or GRAY),
            _b(0.226, 0, 0.9, 0.002, 0.006, 0.85, DARK, "visual"),
            _b(0.23, 0.06, 1.0, 0.006, 0.01, 0.08, DARK, "visual"),
            _b(0.23, -0.06, 1.0, 0.006, 0.01, 0.08, DARK, "visual")]


def bookshelf(p):
    out = [_b(0, 0, 1.0, 0.18, 0.5, 1.0, DARKWOOD)]
    colors = ["0.7 0.2 0.2 1", "0.2 0.4 0.7 1", "0.85 0.7 0.2 1", "0.25 0.55 0.35 1"]
    for z, col in zip((0.3, 0.75, 1.2, 1.65), colors):
        out.append(_b(0.181, 0, z, 0.004, 0.45, 0.14, col, "visual"))
    return out


def rack(p):
    """편의점 진열대 (양면)."""
    out = [_b(0, 0, 0.75, 0.25, 0.9, 0.75, WHITE)]
    colors = ["0.85 0.3 0.2 1", "0.95 0.8 0.2 1", "0.2 0.6 0.8 1", "0.3 0.7 0.3 1"]
    for z, col in zip((0.25, 0.6, 0.95, 1.3), colors):
        out += [_b(0.252, 0, z, 0.004, 0.85, 0.11, col, "visual"),
                _b(-0.252, 0, z, 0.004, 0.85, 0.11, col, "visual")]
    return out


def showcase(p):
    """유리문 냉장 진열장."""
    return [_b(0, 0, 0.95, 0.35, 0.6, 0.95, WHITE),
            _b(0.352, 0, 1.0, 0.004, 0.55, 0.8, GLASS, "visual"),
            _b(0.356, 0, 1.0, 0.004, 0.01, 0.8, DARK, "visual")]


def fridge(p):
    return [_b(0, 0, 0.9, 0.33, 0.35, 0.9, "0.82 0.84 0.87 1"),
            _b(0.332, 0, 1.2, 0.003, 0.34, 0.006, DARK, "visual"),
            _b(0.34, 0.28, 1.0, 0.01, 0.012, 0.25, DARK, "visual")]


def vending(p):
    return [_b(0, 0, 0.92, 0.4, 0.5, 0.92, p.color or RED),
            _b(0.402, 0.1, 1.15, 0.004, 0.33, 0.5, "0.9 0.95 1 0.7", "visual"),
            _b(0.402, 0, 0.35, 0.004, 0.3, 0.1, BLACK, "visual")]


def counter(p):
    return [_b(0, 0, 0.5, 0.3, 1.2, 0.5, p.color or DARKWOOD), _b(0, 0, 1.02, 0.33, 1.23, 0.02, WHITE)]


def kitchen(p):
    return [_b(0, 0, 0.43, 0.3, 1.2, 0.43, WHITE), _b(0, 0, 0.88, 0.32, 1.22, 0.02, DARK),
            _c(0.02, 0.75, 0.90, 0.915, 0.10, BLACK, "visual"), _c(0.02, 0.45, 0.90, 0.915, 0.10, BLACK, "visual"),
            _b(0.02, -0.6, 0.905, 0.2, 0.3, 0.004, GRAY, "visual"),
            _b(-0.2, 0, 1.75, 0.15, 1.2, 0.3, WHITE)]                       # 상부장


def sofa(p):
    c = p.color or FABRIC
    return [_b(0, 0, 0.22, 0.4, 0.9, 0.22, c), _b(-0.33, 0, 0.6, 0.08, 0.9, 0.22, c),
            _b(0, 0.82, 0.5, 0.4, 0.08, 0.1, c), _b(0, -0.82, 0.5, 0.4, 0.08, 0.1, c)]


def coffee_table(p):
    return [_b(0, 0, 0.4, 0.3, 0.5, 0.02, WOOD)] + _legs(0.25, 0.45, 0.38)


def table(p):
    """회의 탁자 (긴 쪽이 y)."""
    return [_b(0, 0, 0.73, 0.55, 1.2, 0.025, WOOD)] + _legs(0.45, 1.05, 0.705, r=0.035)


def dining_table(p):
    return [_b(0, 0, 0.73, 0.45, 0.7, 0.025, WOOD)] + _legs(0.38, 0.6, 0.705, r=0.03)


def round_table(p):
    return [_c(0, 0, 0.70, 0.74, 0.4, WHITE), _c(0, 0, 0.03, 0.70, 0.04, GRAY), _c(0, 0, 0, 0.03, 0.25, DARK)]


def stool(p):
    return [_c(0, 0, 0.43, 0.47, 0.17, p.color or DARKWOOD), _c(0, 0, 0.03, 0.43, 0.025, GRAY),
            _c(0, 0, 0, 0.03, 0.16, DARK)]


def bed(p):
    return [_b(0, 0, 0.15, 1.0, 0.5, 0.15, DARKWOOD), _b(0, 0, 0.4, 0.98, 0.48, 0.1, WHITE),
            _b(-0.98, 0, 0.55, 0.03, 0.5, 0.4, DARKWOOD),
            _b(-0.7, 0, 0.54, 0.18, 0.3, 0.04, "0.95 0.95 0.98 1", "visual"),
            _b(0.25, 0, 0.505, 0.7, 0.485, 0.008, p.color or BLUE, "visual")]


def plant(p):
    return [_c(0, 0, 0, 0.35, 0.17, "0.65 0.38 0.25 1"), _c(0, 0, 0.35, 0.7, 0.03, DARKWOOD, "visual"),
            _e(0, 0, 0.95, 0.3, 0.3, 0.45, GREEN)]


def trash(p):
    return [_c(0, 0, 0, 0.6, 0.18, "0.3 0.32 0.35 1")]


def extinguisher(p):
    return [_c(0, 0, 0, 0.45, 0.07, RED), _c(0, 0, 0.45, 0.52, 0.025, BLACK),
            _b(0.05, 0, 0.5, 0.05, 0.01, 0.01, BLACK, "visual")]


def gas_cylinder(p):
    return [_c(0, 0, 0, 1.0, 0.16, "0.75 0.76 0.72 1"), _c(0, 0, 1.0, 1.1, 0.07, "0.9 0.75 0.1 1"),
            _c(0, 0, 0.6, 0.68, 0.162, RED, "visual")]


def box(p):
    h = (p.size or (0.2, 0.2, 0.2))
    return [f'<geom type="box" pos="0 0 {h[2]:.3f}" size="{h[0]:.3f} {h[1]:.3f} {h[2]:.3f}" '
            f'rgba="{p.color or CARDBOARD}" mass="1.5" friction="0.8"/>']


def copier(p):
    return [_b(0, 0, 0.5, 0.3, 0.35, 0.5, WHITE), _b(0, 0, 1.05, 0.32, 0.37, 0.05, "0.3 0.32 0.35 1"),
            _b(0.3, 0, 0.8, 0.004, 0.2, 0.05, BLACK, "visual")]


def water_dispenser(p):
    return [_b(0, 0, 0.5, 0.16, 0.16, 0.5, WHITE), _c(0, 0, 1.0, 1.35, 0.13, GLASS, "visual")]


def tv_stand(p):
    return [_b(0, 0, 0.25, 0.2, 0.7, 0.25, DARK), _b(0, 0, 0.95, 0.02, 0.6, 0.35, BLACK)]


def whiteboard(p):
    return [_b(0, 0, 1.4, 0.012, 0.92, 0.52, GRAY, "visual"), _b(0.006, 0, 1.4, 0.012, 0.88, 0.48, WHITE, "visual")]


def exit_sign(p):
    return [f'<geom class="visual" type="box" pos="0 0 2.28" size="0.02 0.28 0.09" material="exit_sign"/>']


def server_rack(p):
    out = [_b(0, 0, 1.0, 0.45, 0.3, 1.0, DARK)]
    for z in (0.5, 0.9, 1.3, 1.7):
        out.append(_b(0.452, 0.1, z, 0.003, 0.012, 0.012, "0.2 1 0.3 1", "visual"))
        out.append(_b(0.452, -0.1, z, 0.003, 0.15, 0.03, "0.3 0.3 0.33 1", "visual"))
    return out


def debris(p):
    """무너진 잔해: 넘어진 장과 콘크리트 조각."""
    return [
        _b(0, 0, 0.26, 0.9, 0.45, 0.225, GRAY, extra='euler="0 0.07 0.2"'),
        _b(0.9, 0.7, 0.12, 0.3, 0.22, 0.12, "0.5 0.5 0.5 1", extra='euler="0.2 0.1 0.7"'),
        _b(-0.8, 0.8, 0.1, 0.25, 0.18, 0.1, "0.45 0.45 0.46 1", extra='euler="0.1 -0.2 0.3"'),
        _b(0.6, -0.8, 0.09, 0.2, 0.3, 0.09, "0.55 0.54 0.52 1", extra='euler="-0.15 0.1 1.1"'),
        _b(-0.5, -0.7, 0.05, 0.6, 0.05, 0.05, DARKWOOD, extra='euler="0 0.05 0.5"'),
    ]


# --- 거리 소품 -----------------------------------------------------------------

def car(p):
    c = p.color or "0.75 0.76 0.8 1"
    return [_b(0, 0, 0.6, 2.1, 0.85, 0.3, c), _b(-0.15, 0, 1.12, 1.1, 0.78, 0.24, "0.15 0.2 0.25 1"),
            _wheel(1.3, 0.75, 0.32), _wheel(1.3, -0.75, 0.32), _wheel(-1.3, 0.75, 0.32), _wheel(-1.3, -0.75, 0.32)]


def fire_truck(p):
    out = [_b(-0.9, 0, 1.55, 2.7, 1.2, 1.0, RED), _b(2.7, 0, 1.3, 0.9, 1.2, 0.8, RED),
           _b(3.602, 0, 1.6, 0.004, 1.05, 0.35, "0.15 0.2 0.25 1", "visual"),
           _b(-0.9, 0, 2.63, 2.9, 0.3, 0.07, GRAY),                         # 사다리
           _b(2.7, 0, 2.16, 0.15, 0.6, 0.06, "0.2 0.4 1 1", "visual"),     # 경광등
           _b(-0.9, 1.202, 1.3, 2.4, 0.004, 0.08, WHITE, "visual"),
           _b(-0.9, -1.202, 1.3, 2.4, 0.004, 0.08, WHITE, "visual")]
    for x in (2.6, -1.6, -2.8):
        out += [_wheel(x, 1.05, 0.5), _wheel(x, -1.05, 0.5)]
    return out


def cone(p):
    return [_b(0, 0, 0.015, 0.17, 0.17, 0.015, "0.9 0.4 0.05 1"), _c(0, 0, 0.03, 0.3, 0.10, "0.95 0.45 0.05 1"),
            _c(0, 0, 0.3, 0.55, 0.05, "0.95 0.45 0.05 1"), _c(0, 0, 0.33, 0.42, 0.052, WHITE, "visual")]


def street_lamp(p):
    return [_c(0, 0, 0, 5.0, 0.07, DARK), _b(0.5, 0, 5.0, 0.5, 0.04, 0.04, DARK, "visual"),
            _b(0.9, 0, 4.95, 0.2, 0.1, 0.04, "1 0.95 0.7 1", "visual")]


def tree(p):
    return [_c(0, 0, 0, 2.2, 0.12, DARKWOOD), _e(0, 0, 3.2, 1.3, 1.3, 1.4, GREEN)]


def hydrant(p):
    return [_c(0, 0, 0, 0.6, 0.1, RED), _e(0, 0, 0.6, 0.1, 0.1, 0.08, RED, "structure"),
            _c(0, 0, 0.35, 0.42, 0.14, RED, "visual")]


def building(p):
    """주변 건물: 상자 + 층마다 창문 띠."""
    hx, hy, hz = p.size or (6.0, 6.0, 8.0)
    out = [_b(0, 0, hz, hx, hy, hz, p.color or "0.55 0.56 0.6 1")]
    z = 2.0
    while z < 2 * hz - 1.0:
        out.append(_b(0, 0, z, hx + 0.02, hy + 0.02, 0.55, "0.2 0.28 0.38 1", "visual"))
        z += 3.2
    return out


BUILDERS = {f.__name__: f for f in (
    desk, chair, cabinet, bookshelf, rack, showcase, fridge, vending, counter, kitchen, sofa,
    coffee_table, table, dining_table, round_table, stool, bed, plant, trash, extinguisher,
    gas_cylinder, box, copier, water_dispenser, tv_stand, whiteboard, exit_sign, server_rack,
    debris, car, fire_truck, cone, street_lamp, tree, hydrant, building,
)}
DYNAMIC = {"box"}

PROP_ASSETS = """
    <material name="exit_sign" rgba="0.1 0.85 0.35 1" emission="0.8"/>
    <material name="sidewalk" rgba="0.62 0.62 0.6 1"/>
    <material name="marking" rgba="0.9 0.9 0.85 1"/>
"""


def props_xml(cfg: BuildingConfig, props: list[Prop]) -> str:
    out, counts = [], {}
    for p in props:
        counts[p.kind] = counts.get(p.kind, 0) + 1
        name = f"{p.kind}_{counts[p.kind]}"
        z = cfg.floor_z(p.floor) + p.dz
        qw, qz = math.cos(p.yaw / 2), math.sin(p.yaw / 2)
        joint = f'<freejoint name="{name}"/>' if p.kind in DYNAMIC else ""
        geoms = "\n      ".join(BUILDERS[p.kind](p))
        out.append(f'<body name="{name}" pos="{p.x:.3f} {p.y:.3f} {z:.3f}" quat="{qw:.5f} 0 0 {qz:.5f}">'
                   f'{joint}\n      {geoms}\n    </body>')
    return "\n    ".join(out)


def street_xml(cfg: BuildingConfig) -> str:
    """건물 남쪽 도로: 인도, 차선, 횡단보도 (모두 지면 위에 얹은 얇은 판)."""
    x0, x1 = cfg.size_x / 2 - 60, cfg.size_x / 2 + 60
    out = []

    def tile(name, xa, xb, ya, yb, mat, h=0.006):
        out.append(f'<geom name="{name}" class="visual" type="box" material="{mat}" '
                   f'pos="{(xa + xb) / 2:.3f} {(ya + yb) / 2:.3f} {h / 2:.4f}" '
                   f'size="{(xb - xa) / 2:.3f} {(yb - ya) / 2:.3f} {h / 2:.4f}"/>')

    tile("sidewalk_near", x0, x1, -4.0, -cfg.wall, "sidewalk")
    tile("sidewalk_far", x0, x1, -18.0, -14.0, "sidewalk")
    x, k = x0, 0
    while x < x1:                                  # 중앙선
        tile(f"lane_mark{k}", x, x + 3.0, -9.08, -8.92, "marking", h=0.004)
        x, k = x + 6.0, k + 1
    for k in range(8):                             # 횡단보도
        xa = cfg.size_x + 1.5 + k * 0.9
        tile(f"crosswalk{k}", xa, xa + 0.45, -13.6, -4.4, "marking", h=0.004)
    return "\n    ".join(out)
