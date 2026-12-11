"""가구 · 집기 · 거리 소품.

모든 소품은 기본 도형(상자 · 원기둥 · 타원체)으로 만든다. 겉모습은 색(rgba)과 마감 재질
(materials.py: 나무 · 금속 · 천 · 유리 ...)의 조합이다. 소품 좌표계는 바닥 중심이 원점이고
"앞"이 +x 다 (의자는 앉은 사람이 보는 방향, 책상은 사람이 앉는 쪽, 장은 문이 있는 쪽).
상자(box)만 자유롭게 움직이는 물체이고 나머지는 고정이다.
"""

from __future__ import annotations

import math
import re
from dataclasses import dataclass

from .building import BuildingConfig
from .materials import FACADES, facade_material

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

# 색 -> 기본 마감. 따로 mat 을 주지 않으면 이 표를 따르고, 표에 없으면 무광(matte)이다.
FINISH = {WOOD: "wood", DARKWOOD: "darkwood", CARDBOARD: "cardboard", WHITE: "paint", GRAY: "steel",
          DARK: "plastic", BLACK: "rubber", RED: "gloss", GREEN: "foliage", BLUE: "fabric",
          FABRIC: "fabric", GLASS: "glassy"}
# 재질이 색까지 정하는 것 (텍스처 · 발광). 이때는 geom 의 rgba 를 쓰지 않는다.
OWN_COLOR = {"wood", "darkwood", "cardboard", "concrete", "lamp_on", "street_lamp_on", "street_lamp_off", "exit_sign",
             "led_green", "siren", "vend_light"}


def _look(rgba, mat=None):
    mat = mat or FINISH.get(rgba, "matte")
    return f'material="{mat}"' if mat in OWN_COLOR else f'material="{mat}" rgba="{rgba}"'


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

def _b(cx, cy, cz, hx, hy, hz, rgba, cls="structure", extra="", mat=None):
    return (f'<geom class="{cls}" type="box" pos="{cx:.3f} {cy:.3f} {cz:.3f}" '
            f'size="{hx:.3f} {hy:.3f} {hz:.3f}" {_look(rgba, mat)} {extra}/>')


def _c(cx, cy, z0, z1, r, rgba, cls="structure", mat=None):
    return (f'<geom class="{cls}" type="cylinder" pos="{cx:.3f} {cy:.3f} {(z0 + z1) / 2:.3f}" '
            f'size="{r:.3f} {(z1 - z0) / 2:.3f}" {_look(rgba, mat)}/>')


def _e(cx, cy, cz, rx, ry, rz, rgba, cls="visual", mat=None):
    return (f'<geom class="{cls}" type="ellipsoid" pos="{cx:.3f} {cy:.3f} {cz:.3f}" '
            f'size="{rx:.3f} {ry:.3f} {rz:.3f}" {_look(rgba, mat)}/>')


def _wheel(x, y, r, rgba=BLACK):
    return (f'<geom class="structure" type="cylinder" fromto="{x:.3f} {y - 0.12:.3f} {r:.3f} '
            f'{x:.3f} {y + 0.12:.3f} {r:.3f}" size="{r:.3f}" {_look(rgba, "rubber")}/>'
            f'<geom class="visual" type="cylinder" fromto="{x:.3f} {y - 0.125:.3f} {r:.3f} '
            f'{x:.3f} {y + 0.125:.3f} {r:.3f}" size="{r * 0.55:.3f}" {_look(GRAY, "steel")}/>')


def _legs(hx, hy, z1, r=0.025, rgba=GRAY):
    return [_c(sx * hx, sy * hy, 0, z1, r, rgba) for sx in (-1, 1) for sy in (-1, 1)]


# --- 실내 소품 -----------------------------------------------------------------

def desk(p):
    return [
        _b(0, 0, 0.72, 0.35, 0.70, 0.02, WOOD),
        _b(0, 0.68, 0.35, 0.33, 0.02, 0.35, WOOD), _b(0, -0.68, 0.35, 0.33, 0.02, 0.35, WOOD),
        _b(-0.33, 0, 0.45, 0.015, 0.68, 0.25, WOOD),
        _b(-0.18, 0, 0.79, 0.08, 0.12, 0.01, DARK, "visual"),               # 모니터 받침
        _b(-0.18, 0, 1.00, 0.015, 0.28, 0.17, BLACK, "visual", mat="screen"),  # 모니터
        _b(0.12, 0, 0.75, 0.07, 0.20, 0.008, DARK, "visual"),               # 키보드
    ]


def chair(p):
    c = p.color or BLUE
    m = "wood" if c == WOOD else "fabric"
    return [_b(0, 0, 0.45, 0.22, 0.22, 0.03, c, mat=m), _b(-0.21, 0, 0.75, 0.025, 0.22, 0.27, c, mat=m),
            _c(0, 0, 0.05, 0.42, 0.03, GRAY, mat="chrome"), _c(0, 0, 0, 0.05, 0.25, DARK)]


def cabinet(p):
    return [_b(0, 0, 0.9, 0.225, 0.45, 0.9, p.color or GRAY),
            _b(0.226, 0, 0.9, 0.002, 0.006, 0.85, DARK, "visual"),
            _b(0.23, 0.06, 1.0, 0.006, 0.01, 0.08, DARK, "visual"),
            _b(0.23, -0.06, 1.0, 0.006, 0.01, 0.08, DARK, "visual")]


def bookshelf(p):
    out = [_b(0, 0, 1.0, 0.18, 0.5, 1.0, DARKWOOD)]
    colors = ["0.7 0.2 0.2 1", "0.2 0.4 0.7 1", "0.85 0.7 0.2 1", "0.25 0.55 0.35 1"]
    for z, col in zip((0.3, 0.75, 1.2, 1.65), colors):
        out.append(_b(0.181, 0, z, 0.004, 0.45, 0.14, col, "visual", mat="paint"))
    return out


def rack(p):
    """편의점 진열대 (양면)."""
    out = [_b(0, 0, 0.75, 0.25, 0.9, 0.75, WHITE)]
    colors = ["0.85 0.3 0.2 1", "0.95 0.8 0.2 1", "0.2 0.6 0.8 1", "0.3 0.7 0.3 1"]
    for z, col in zip((0.25, 0.6, 0.95, 1.3), colors):
        out += [_b(0.252, 0, z, 0.004, 0.85, 0.11, col, "visual", mat="plastic"),
                _b(-0.252, 0, z, 0.004, 0.85, 0.11, col, "visual", mat="plastic")]
    return out


def showcase(p):
    """유리문 냉장 진열장."""
    return [_b(0, 0, 0.95, 0.35, 0.6, 0.95, WHITE),
            _b(0.352, 0, 1.0, 0.004, 0.55, 0.8, GLASS, "visual"),
            _b(0.356, 0, 1.0, 0.004, 0.01, 0.8, DARK, "visual")]


def fridge(p):
    return [_b(0, 0, 0.9, 0.33, 0.35, 0.9, "0.82 0.84 0.87 1", mat="steel"),
            _b(0.332, 0, 1.2, 0.003, 0.34, 0.006, DARK, "visual"),
            _b(0.34, 0.28, 1.0, 0.01, 0.012, 0.25, DARK, "visual")]


def vending(p):
    return [_b(0, 0, 0.92, 0.4, 0.5, 0.92, p.color or RED, mat="gloss"),
            _b(0.402, 0.1, 1.15, 0.004, 0.33, 0.5, WHITE, "visual", mat="vend_light"),   # 불 켜진 진열창
            _b(0.402, 0, 0.35, 0.004, 0.3, 0.1, BLACK, "visual", mat="screen")]


def counter(p):
    return [_b(0, 0, 0.5, 0.3, 1.2, 0.5, p.color or DARKWOOD), _b(0, 0, 1.02, 0.33, 1.23, 0.02, WHITE, mat="gloss")]


def kitchen(p):
    return [_b(0, 0, 0.43, 0.3, 1.2, 0.43, WHITE), _b(0, 0, 0.88, 0.32, 1.22, 0.02, DARK, mat="gloss"),
            _c(0.02, 0.75, 0.90, 0.915, 0.10, BLACK, "visual", mat="screen"),
            _c(0.02, 0.45, 0.90, 0.915, 0.10, BLACK, "visual", mat="screen"),
            _b(0.02, -0.6, 0.905, 0.2, 0.3, 0.004, GRAY, "visual"),
            _b(-0.2, 0, 1.75, 0.15, 1.2, 0.3, WHITE)]                       # 상부장


def sofa(p):
    c = p.color or FABRIC
    return [_b(0, 0, 0.22, 0.4, 0.9, 0.22, c, mat="fabric"), _b(-0.33, 0, 0.6, 0.08, 0.9, 0.22, c, mat="fabric"),
            _b(0, 0.82, 0.5, 0.4, 0.08, 0.1, c, mat="fabric"), _b(0, -0.82, 0.5, 0.4, 0.08, 0.1, c, mat="fabric")]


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
    return [_b(0, 0, 0.15, 1.0, 0.5, 0.15, DARKWOOD), _b(0, 0, 0.4, 0.98, 0.48, 0.1, WHITE, mat="fabric"),
            _b(-0.98, 0, 0.55, 0.03, 0.5, 0.4, DARKWOOD),
            _b(-0.7, 0, 0.54, 0.18, 0.3, 0.04, "0.95 0.95 0.98 1", "visual", mat="fabric"),
            _b(0.25, 0, 0.505, 0.7, 0.485, 0.008, p.color or BLUE, "visual", mat="fabric")]


def plant(p):
    return [_c(0, 0, 0, 0.35, 0.17, "0.65 0.38 0.25 1"), _c(0, 0, 0.35, 0.7, 0.03, DARKWOOD, "visual"),
            _e(0, 0, 0.95, 0.3, 0.3, 0.45, GREEN), _e(0.12, 0.08, 1.15, 0.2, 0.22, 0.3, "0.24 0.58 0.25 1", mat="foliage"),
            _e(-0.1, -0.1, 0.8, 0.24, 0.2, 0.28, "0.14 0.42 0.2 1", mat="foliage")]


def trash(p):
    return [_c(0, 0, 0, 0.6, 0.18, "0.3 0.32 0.35 1", mat="plastic")]


def extinguisher(p):
    return [_c(0, 0, 0, 0.45, 0.07, RED), _c(0, 0, 0.45, 0.52, 0.025, BLACK),
            _b(0.05, 0, 0.5, 0.05, 0.01, 0.01, BLACK, "visual")]


def gas_cylinder(p):
    return [_c(0, 0, 0, 1.0, 0.16, "0.75 0.76 0.72 1", mat="paint"), _c(0, 0, 1.0, 1.1, 0.07, "0.9 0.75 0.1 1", mat="steel"),
            _c(0, 0, 0.6, 0.68, 0.162, RED, "visual")]


def box(p):
    h = (p.size or (0.2, 0.2, 0.2))
    return [f'<geom type="box" pos="0 0 {h[2]:.3f}" size="{h[0]:.3f} {h[1]:.3f} {h[2]:.3f}" '
            f'{_look(p.color or CARDBOARD)} mass="1.5" friction="0.8"/>']


def copier(p):
    return [_b(0, 0, 0.5, 0.3, 0.35, 0.5, WHITE), _b(0, 0, 1.05, 0.32, 0.37, 0.05, "0.3 0.32 0.35 1", mat="plastic"),
            _b(0.3, 0, 0.8, 0.004, 0.2, 0.05, BLACK, "visual")]


def water_dispenser(p):
    return [_b(0, 0, 0.5, 0.16, 0.16, 0.5, WHITE), _c(0, 0, 1.0, 1.35, 0.13, GLASS, "visual")]


def tv_stand(p):
    return [_b(0, 0, 0.25, 0.2, 0.7, 0.25, DARK), _b(0, 0, 0.95, 0.02, 0.6, 0.35, BLACK, mat="screen")]


def whiteboard(p):
    return [_b(0, 0, 1.4, 0.012, 0.92, 0.52, GRAY, "visual"), _b(0.006, 0, 1.4, 0.012, 0.88, 0.48, WHITE, "visual", mat="gloss")]


def exit_sign(p):
    return [f'<geom class="visual" type="box" pos="0 0 2.28" size="0.02 0.28 0.09" material="exit_sign"/>']


def server_rack(p):
    out = [_b(0, 0, 1.0, 0.45, 0.3, 1.0, DARK, mat="steel")]
    for z in (0.5, 0.9, 1.3, 1.7):
        out.append(_b(0.452, 0.1, z, 0.003, 0.012, 0.012, WHITE, "visual", mat="led_green"))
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
    return [_b(0, 0, 0.6, 2.1, 0.85, 0.3, c, mat="carpaint"),
            _b(-0.15, 0, 1.12, 1.1, 0.78, 0.24, "0.06 0.08 0.1 1", mat="screen"),                 # 유리창
            _b(-0.15, 0, 1.365, 1.05, 0.74, 0.012, c, "visual", mat="carpaint"),                    # 지붕
            _b(2.102, 0.6, 0.68, 0.004, 0.18, 0.07, "0.9 0.9 0.85 1", "visual", mat="gloss"),       # 전조등
            _b(2.102, -0.6, 0.68, 0.004, 0.18, 0.07, "0.9 0.9 0.85 1", "visual", mat="gloss"),
            _b(-2.102, 0.6, 0.72, 0.004, 0.18, 0.06, "0.55 0.04 0.04 1", "visual", mat="gloss"),    # 후미등
            _b(-2.102, -0.6, 0.72, 0.004, 0.18, 0.06, "0.55 0.04 0.04 1", "visual", mat="gloss"),
            _wheel(1.3, 0.75, 0.32), _wheel(1.3, -0.75, 0.32), _wheel(-1.3, 0.75, 0.32), _wheel(-1.3, -0.75, 0.32)]


def fire_truck(p):
    out = [_b(-0.9, 0, 1.55, 2.7, 1.2, 1.0, RED, mat="carpaint"), _b(2.7, 0, 1.3, 0.9, 1.2, 0.8, RED, mat="carpaint"),
           _b(3.602, 0, 1.6, 0.004, 1.05, 0.35, "0.06 0.08 0.1 1", "visual", mat="screen"),
           _b(2.7, 1.202, 1.6, 0.6, 0.004, 0.3, "0.06 0.08 0.1 1", "visual", mat="screen"),
           _b(2.7, -1.202, 1.6, 0.6, 0.004, 0.3, "0.06 0.08 0.1 1", "visual", mat="screen"),
           _b(-0.9, 0, 2.63, 2.9, 0.3, 0.07, GRAY),                         # 사다리
           _b(2.7, 0, 2.16, 0.15, 0.6, 0.06, WHITE, "visual", mat="siren"),  # 경광등
           '<light type="point" pos="2.7 0 2.5" diffuse="0.2 0.4 1" intensity="250" range="12" castshadow="false"/>',
           _b(3.61, 0, 0.75, 0.03, 1.15, 0.12, GRAY, "visual", mat="chrome"),  # 범퍼
           _b(-0.9, 1.202, 1.3, 2.4, 0.004, 0.08, WHITE, "visual"),
           _b(-0.9, -1.202, 1.3, 2.4, 0.004, 0.08, WHITE, "visual")]
    for x in (2.6, -1.6, -2.8):
        out += [_wheel(x, 1.05, 0.5), _wheel(x, -1.05, 0.5)]
    return out


def cone(p):
    o = "0.95 0.42 0.05 1"
    return [_b(0, 0, 0.015, 0.17, 0.17, 0.015, o, mat="plastic"), _c(0, 0, 0.03, 0.3, 0.10, o, mat="plastic"),
            _c(0, 0, 0.3, 0.55, 0.05, o, mat="plastic"), _c(0, 0, 0.33, 0.42, 0.052, WHITE, "visual")]


def street_lamp(p):
    """가로등. 낮이라 꺼져 있다 (광원을 두지 않는다)."""
    return [_c(0, 0, 0, 5.0, 0.07, DARK, mat="steel"), _b(0.5, 0, 5.0, 0.5, 0.04, 0.04, DARK, "visual", mat="steel"),
            _b(0.9, 0, 4.99, 0.24, 0.12, 0.035, DARK, "visual", mat="steel"),
            _b(0.9, 0, 4.95, 0.2, 0.1, 0.012, WHITE, "visual", mat="street_lamp_off")]


def tree(p):
    return [_c(0, 0, 0, 2.2, 0.12, DARKWOOD), _e(0, 0, 3.2, 1.3, 1.3, 1.4, "0.13 0.36 0.17 1", mat="foliage"),
            _e(0.55, 0.3, 3.7, 0.85, 0.9, 0.95, "0.17 0.44 0.2 1", mat="foliage"),
            _e(-0.5, -0.35, 3.0, 0.9, 0.85, 0.9, "0.1 0.3 0.15 1", mat="foliage"),
            _e(-0.2, 0.55, 2.7, 0.8, 0.7, 0.7, "0.15 0.4 0.18 1", mat="foliage")]


def hydrant(p):
    return [_c(0, 0, 0, 0.6, 0.1, RED), _e(0, 0, 0.6, 0.1, 0.1, 0.08, RED, "structure"),
            _c(0, 0, 0.35, 0.42, 0.14, RED, "visual")]


def _facade(p) -> tuple[str, str]:
    """주변 건물의 외벽 재질 (이름, MJCF). 창문 칸 수는 건물 크기에 맞춘다."""
    hx, hy, hz = p.size or (6.0, 6.0, 8.0)
    kind = FACADES[int(abs(p.x * 7 + p.y * 3)) % len(FACADES)]
    return facade_material(kind, max(2, round((hx + hy) / 2.8)), max(2, round(2 * hz / 3.2)))


def building(p):
    """주변 건물: 창문 무늬(불 켜진 창은 발광)를 입힌 상자 + 옥상."""
    hx, hy, hz = p.size or (6.0, 6.0, 8.0)
    return [f'<geom class="structure" type="box" pos="0 0 {hz:.3f}" size="{hx:.3f} {hy:.3f} {hz:.3f}" '
            f'material="{_facade(p)[0]}"/>',
            f'<geom class="visual" type="box" pos="0 0 {2 * hz + 0.2:.3f}" size="{hx + 0.15:.3f} {hy + 0.15:.3f} 0.2" '
            f'material="roof_deck"/>',
            _b(hx * 0.4, -hy * 0.3, 2 * hz + 1.0, 1.2, 0.9, 0.6, GRAY, "visual"),                 # 옥상 설비
            _c(-hx * 0.5, hy * 0.4, 2 * hz + 0.4, 2 * hz + 1.9, 0.8, "0.5 0.52 0.5 1", "visual", mat="paint")]


def ac_unit(p):
    """옥상 실외기: 상자 + 앞면의 송풍구."""
    return [_b(0, 0, 0.08, 0.5, 0.4, 0.08, DARK, mat="steel"), _b(0, 0, 0.61, 0.55, 0.42, 0.45, WHITE, mat="paint"),
            f'<geom class="visual" type="cylinder" fromto="0.545 0 0.61 0.56 0 0.61" size="0.32" {_look(DARK, "steel")}/>',
            _b(-0.2, 0, 1.075, 0.3, 0.38, 0.015, GRAY, "visual", mat="steel")]


def water_tank(p):
    """옥상 물탱크: 받침대 위의 원통."""
    legs = [_b(sx * 0.7, sy * 0.7, 0.3, 0.06, 0.06, 0.3, DARK, mat="steel") for sx in (-1, 1) for sy in (-1, 1)]
    return legs + [_c(0, 0, 0.6, 0.68, 1.15, DARK, mat="steel"), _c(0, 0, 0.68, 2.5, 1.1, "0.78 0.8 0.78 1", mat="paint"),
                   _c(0, 0, 2.5, 2.58, 1.14, GRAY, "visual", mat="steel"),
                   _c(0, 0, 2.58, 2.7, 0.3, GRAY, "visual", mat="steel")]


def roof_vent(p):
    """옥상 환기구: 낮은 상자 + 버섯 모양 갓."""
    return [_b(0, 0, 0.2, 0.3, 0.3, 0.2, GRAY, mat="steel"), _c(0, 0, 0.4, 0.62, 0.14, GRAY, "visual", mat="steel"),
            _c(0, 0, 0.62, 0.68, 0.3, GRAY, "visual", mat="steel")]


def antenna(p):
    """옥탑 위의 안테나 기둥."""
    return [_c(0, 0, 0, 3.2, 0.04, GRAY, "visual", mat="steel"), _b(0, 0, 2.6, 0.02, 0.45, 0.02, GRAY, "visual", mat="steel"),
            _b(0, 0, 2.2, 0.02, 0.3, 0.02, GRAY, "visual", mat="steel"), _e(0, 0, 3.25, 0.06, 0.06, 0.06, RED, mat="gloss")]


BUILDERS = {f.__name__: f for f in (
    desk, chair, cabinet, bookshelf, rack, showcase, fridge, vending, counter, kitchen, sofa,
    coffee_table, table, dining_table, round_table, stool, bed, plant, trash, extinguisher,
    gas_cylinder, box, copier, water_dispenser, tv_stand, whiteboard, exit_sign, server_rack,
    debris, car, fire_truck, cone, street_lamp, tree, hydrant, building, ac_unit, water_tank, roof_vent, antenna,
)}
DYNAMIC = {"box"}


_GEOM = re.compile(r'<geom [^>]*type="(box|cylinder|ellipsoid)"[^>]*pos="([^"]+)"[^>]*size="([^"]+)"')


def prop_footprints(props: list[Prop], floor: int, below: float = 0.4) -> list[tuple[float, float, float, float, float]]:
    """그 층 소품들이 바닥에서 차지하는 네모들 (중심 x, y, 반폭, 반깊이, 방향).

    below: 이 높이(m) 아래에 걸친 도형만 센다. 로봇 카메라 높이에서 바닥 가까이를 볼 때 가리는 것들이다
    (책상 옆판은 가리고, 다리가 가는 탁자의 상판은 그 밑으로 보이므로 가리지 않는다).
    """
    out = []
    for p in props:
        if p.floor != floor:
            continue
        c, s = math.cos(p.yaw), math.sin(p.yaw)
        for kind, pos, size in _GEOM.findall("".join(BUILDERS[p.kind](p))):
            cx, cy, cz = (float(v) for v in pos.split())
            dims = [float(v) for v in size.split()]
            if kind == "cylinder":                  # size = 반지름, 반높이
                hx = hy = dims[0]
                hz = dims[1]
            else:
                hx, hy, hz = dims
            if p.dz + cz - hz >= below or hx < 0.04 and hy < 0.04:     # 위에 떠 있거나, 가는 다리
                continue
            out.append((p.x + c * cx - s * cy, p.y + s * cx + c * cy, hx, hy, p.yaw))
    return out


def segment_blocked(a: tuple[float, float], b: tuple[float, float], boxes, pad: float = 0.03) -> bool:
    """a 에서 b 로 가는 선분이 네모들(prop_footprints 의 결과) 가운데 하나라도 지나는가.

    a 가 들어 있는 네모는 세지 않는다 (보는 자리가 가구와 겹치면 실제로는 옆으로 비켜서서 본다).
    """
    for cx, cy, hx, hy, yaw in boxes:
        c, s = math.cos(yaw), math.sin(yaw)
        ax, ay = c * (a[0] - cx) + s * (a[1] - cy), -s * (a[0] - cx) + c * (a[1] - cy)     # 네모의 좌표로
        if abs(ax) <= hx + 0.3 and abs(ay) <= hy + 0.3:
            continue
        bx, by = c * (b[0] - cx) + s * (b[1] - cy), -s * (b[0] - cx) + c * (b[1] - cy)
        t0, t1 = 0.0, 1.0
        for p0, d, h in ((ax, bx - ax, hx + pad), (ay, by - ay, hy + pad)):
            if abs(d) < 1e-9:
                if abs(p0) > h:
                    t0, t1 = 1.0, 0.0
                    break
                continue
            ta, tb = (-h - p0) / d, (h - p0) / d
            t0, t1 = max(t0, min(ta, tb)), min(t1, max(ta, tb))
        if t0 < t1:
            return True
    return False


def prop_assets(props: list[Prop]) -> str:
    """소품이 쓰는 추가 재질 (주변 건물 외벽은 건물마다 창문 칸 수가 다르다)."""
    mats = dict(_facade(p) for p in props if p.kind == "building")
    return "\n    " + "\n    ".join(mats.values()) + "\n" if mats else ""


def props_xml(cfg: BuildingConfig, props: list[Prop]) -> str:
    out, counts = [], {}
    for p in props:
        counts[p.kind] = counts.get(p.kind, 0) + 1
        name = f"{p.kind}_{counts[p.kind]}"
        z = cfg.floor_z(p.floor) + p.dz
        qw, qz = math.cos(p.yaw / 2), math.sin(p.yaw / 2)
        geoms = "\n      ".join(BUILDERS[p.kind](p))
        pose = f'name="{name}" pos="{p.x:.3f} {p.y:.3f} {z:.3f}" quat="{qw:.5f} 0 0 {qz:.5f}"'
        if p.kind in DYNAMIC:
            out.append(f'<body {pose}><freejoint name="{name}"/>\n      {geoms}\n    </body>')
        else:
            # 움직이지 않는 소품은 따로 body 를 만들지 않고 world 에 바로 붙인다(frame 은 좌표 변환일 뿐이다).
            # 고정 body 가 수백 개면 충돌 검사의 넓은 단계가 그만큼 느려진다.
            out.append(f'<frame {pose}>\n      {geoms}\n    </frame>')
    return "\n    ".join(out)


def street_xml(cfg: BuildingConfig) -> str:
    """건물 남쪽 도로: 인도, 차선, 횡단보도 (모두 지면 위에 얹은 얇은 판)."""
    x0, x1 = cfg.size_x / 2 - 60, cfg.size_x / 2 + 60
    out = []

    def tile(name, xa, xb, ya, yb, mat, h=0.006):
        out.append(f'<geom name="{name}" class="visual" type="box" material="{mat}" '
                   f'pos="{(xa + xb) / 2:.3f} {(ya + yb) / 2:.3f} {h / 2:.4f}" '
                   f'size="{(xb - xa) / 2:.3f} {(yb - ya) / 2:.3f} {h / 2:.4f}"/>')

    tile("sidewalk_near", x0, x1, -4.0, -cfg.wall, "paver")
    tile("sidewalk_far", x0, x1, -18.0, -14.0, "paver")
    x, k = x0, 0
    while x < x1:                                  # 중앙선
        tile(f"lane_mark{k}", x, x + 3.0, -9.08, -8.92, "marking", h=0.004)
        x, k = x + 6.0, k + 1
    for k in range(8):                             # 횡단보도
        xa = cfg.size_x + 1.5 + k * 0.9
        tile(f"crosswalk{k}", xa, xa + 0.45, -13.6, -4.4, "marking", h=0.004)
    return "\n    ".join(out)
