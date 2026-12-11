"""층별 방 용도와 소품 배치.

방 안 좌표는 (u, v): 문이 있는 복도 쪽 벽에서 본 가로 위치 u (0 ~ 방 폭), 문 벽에서 안쪽으로 들어간 깊이 v.
yaw 0 은 +u 방향, pi/2 는 방 안쪽(+v) 방향이다. 남쪽 방은 180도 돌려서 같은 배치를 쓴다.
문은 u = 폭/2, v = 0 에 있으므로 그 앞은 비워 둔다.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from .building import BuildingConfig
from .props import Prop

PI = math.pi
IN, OUT = PI / 2, -PI / 2          # 방 안쪽을 봄 / 문 쪽을 봄


@dataclass
class RoomFrame:
    x0: float
    x1: float
    y0: float
    y1: float
    south: bool                    # 남쪽 방이면 문이 y1 쪽에 있다

    @property
    def w(self) -> float:
        return self.x1 - self.x0

    @property
    def d(self) -> float:
        return self.y1 - self.y0

    def at(self, u: float, v: float, yaw: float = 0.0) -> tuple[float, float, float]:
        if self.south:
            return self.x1 - u, self.y1 - v, yaw + PI
        return self.x0 + u, self.y0 + v, yaw


def room_frame(cfg: BuildingConfig, name: str) -> RoomFrame:
    x0, x1, y0, y1 = cfg.rooms()[name]
    return RoomFrame(x0, x1, y0, y1, south=name.startswith("S"))


class _Placer:
    def __init__(self, fr: RoomFrame, floor: int, out: list[Prop]):
        self.fr, self.floor, self.out = fr, floor, out

    def __call__(self, kind, u, v, yaw=0.0, **kw):
        x, y, wyaw = self.fr.at(u, v, yaw)
        self.out.append(Prop(kind, self.floor, x, y, wyaw, **kw))

    def workstation(self, u, v, yaw):
        """책상 + 의자. yaw 는 책상 앞(사람이 앉는 쪽) 방향."""
        self("desk", u, v, yaw)
        self("chair", u + 0.68 * math.cos(yaw), v + 0.68 * math.sin(yaw), yaw + PI)


# --- 방 종류 -------------------------------------------------------------------

def office(p: _Placer, side_door=False):
    w, d = p.fr.w, p.fr.d
    for u in (1.0, 2.8, 4.6):
        p.workstation(u, d - 0.45, OUT)
    p.workstation(w - 0.5, 2.4, PI)
    if not side_door:
        p.workstation(0.5, 2.4, 0.0)
    p("cabinet", 0.35, 0.75, 0.0)
    p("plant", w - 0.4, 0.5)
    p("trash", w - 0.4, 1.05)


def meeting(p: _Placer):
    w, d = p.fr.w, p.fr.d
    p("table", w / 2, 3.0, IN)
    for du in (-0.8, 0.0, 0.8):
        p("chair", w / 2 + du, 3.85, OUT)
        p("chair", w / 2 + du, 2.15, IN)
    p("whiteboard", w / 2, d - 0.03, OUT)
    p("plant", 0.4, d - 0.4)
    p("cabinet", w - 0.35, d - 0.9, PI)


def store(p: _Placer):
    w, d = p.fr.w, p.fr.d
    p("rack", 1.5, 3.0)
    p("rack", 4.1, 3.0)
    for u in (0.9, 2.2, 3.5):
        p("showcase", u, d - 0.42, OUT)
    p("counter", w - 0.5, 1.5, PI)
    p("vending", 0.5, 0.75, 0.0, color="0.15 0.35 0.75 1")
    p("box", 4.6, d - 0.4)


def cafe(p: _Placer):
    w, d = p.fr.w, p.fr.d
    for u, v in ((1.2, 1.6), (1.2, 3.5), (4.4, 3.5), (4.4, 1.6)):
        p("round_table", u, v)
        p("stool", u - 0.65, v)
        p("stool", u + 0.65, v)
    p("counter", 2.2, d - 0.42, OUT)
    p("fridge", 4.6, d - 0.45, OUT)
    p("plant", 0.4, d - 0.4)


def storage(p: _Placer):
    w, d = p.fr.w, p.fr.d
    for u, v in ((0.4, d - 0.4), (0.8, d - 0.4), (0.4, d - 0.85)):
        p("gas_cylinder", u, v)
    for v in (1.5, 2.5, 3.5):
        p("cabinet", w - 0.35, v, PI)
    for u, v, dz in ((1.9, d - 0.45, 0), (2.35, d - 0.45, 0), (2.1, d - 0.45, 0.4),
                     (3.4, d - 0.45, 0), (0.45, 3.7, 0), (0.45, 4.15, 0)):
        p("box", u, v, dz=dz)
    p("debris", 3.2, 2.9, 0.6)
    p("extinguisher", w - 0.25, 0.3)


def server_room(p: _Placer):
    w = p.fr.w
    for v in (1.8, 2.5, 3.2, 3.9):
        p("server_rack", 1.3, v, 0.0)
        p("server_rack", w - 1.3, v, PI)
    p("extinguisher", 0.25, 0.3)
    p("cabinet", w - 0.35, 0.75, PI)


def break_room(p: _Placer):
    w, d = p.fr.w, p.fr.d
    p("sofa", 0.55, 3.0, 0.0)
    p("coffee_table", 1.6, 3.0)
    p("fridge", w - 0.45, d - 0.45, OUT)
    p("water_dispenser", w - 1.3, d - 0.25, OUT)
    p("vending", w - 0.5, 2.4, PI)
    p("round_table", 3.4, 4.3)
    p("stool", 2.75, 4.3)
    p("stool", 4.05, 4.3)
    p("plant", 0.4, d - 0.4)
    p("trash", 0.35, 0.5)


def control_room(p: _Placer):
    w, d = p.fr.w, p.fr.d
    for u in (1.2, 2.8, 4.4):
        p.workstation(u, d - 0.45, OUT)
    p("tv_stand", 0.3, 2.6, 0.0)
    for v in (1.6, 2.6):
        p("cabinet", w - 0.35, v, PI)
    p("extinguisher", 0.25, 0.3)


def bedroom(p: _Placer):
    w, d = p.fr.w, p.fr.d
    p("bed", 1.0, d - 1.05, OUT)
    p("bed", w - 1.0, d - 1.05, OUT, color="0.6 0.25 0.3 1")
    p("coffee_table", w / 2, d - 0.4, IN)
    p("cabinet", 0.35, 1.0, 0.0, color="0.58 0.43 0.28 1")
    p.workstation(w - 0.5, 2.0, PI)
    p("plant", 0.4, 2.2)


def living_room(p: _Placer):
    w, d = p.fr.w, p.fr.d
    p("sofa", 0.55, 3.2, 0.0, color="0.5 0.35 0.3 1")
    p("coffee_table", 1.6, 3.2)
    p("tv_stand", w - 0.3, 3.2, PI)
    p("bookshelf", 2.0, d - 0.25, OUT)
    p("bookshelf", 3.2, d - 0.25, OUT)
    p("plant", w - 0.4, d - 0.4)
    p("chair", 1.6, 4.4, OUT, color="0.5 0.35 0.3 1")


def kitchen_room(p: _Placer):
    w, d = p.fr.w, p.fr.d
    p("kitchen", 2.2, d - 0.38, OUT)
    p("fridge", 4.0, d - 0.45, OUT)
    p("gas_cylinder", 5.0, d - 0.4)
    p("dining_table", 2.8, 2.7, IN)
    for du in (-0.4, 0.4):
        p("chair", 2.8 + du, 3.4, OUT, color="0.58 0.43 0.28 1")
        p("chair", 2.8 + du, 2.0, IN, color="0.58 0.43 0.28 1")
    p("trash", w - 0.4, 0.5)


def study(p: _Placer):
    w, d = p.fr.w, p.fr.d
    p.workstation(2.8, d - 0.45, OUT)
    for v in (1.5, 2.6, 3.7):
        p("bookshelf", 0.25, v, 0.0)
    p("sofa", w - 0.55, 3.0, PI)
    p("plant", w - 0.4, d - 0.4)
    p("box", 1.2, d - 0.4)


def _plan(s1, s2, s3, n1, n2, n3):
    return {"S1": s1, "S2": s2, "S3": s3, "N1": n1, "N2": n2, "N3": n3}


# 10층 주상복합: 1층 상가, 2~6층 사무실(5층은 구내식당), 7~10층 주거.
# 남쪽 끝 방(S3)은 로비 쪽에도 문이 있어, 그 벽을 비워 두는 용도(사무실 · 창고 · 주방)만 둔다.
FLOOR_PLAN = {
    1: _plan(store, cafe, storage, office, meeting, control_room),
    2: _plan(office, office, office, server_room, meeting, break_room),
    3: _plan(office, meeting, office, office, study, break_room),
    4: _plan(meeting, office, storage, storage, server_room, control_room),
    5: _plan(cafe, store, kitchen_room, meeting, break_room, storage),
    6: _plan(office, office, office, meeting, study, break_room),
    7: _plan(bedroom, living_room, kitchen_room, bedroom, study, storage),
    8: _plan(living_room, bedroom, kitchen_room, study, bedroom, storage),
    9: _plan(bedroom, living_room, kitchen_room, bedroom, bedroom, study),
    10: _plan(living_room, bedroom, kitchen_room, study, living_room, storage),
}
# 층별 로비 모습: lobby(안내 데스크) · lounge(사무 층 휴게) · hall(주거 층 현관 홀) · debris(무너진 잔해)
LOBBY_KIND = {1: "lobby", 2: "lounge", 3: "lounge", 4: "lounge", 5: "lounge", 6: "lounge",
              7: "debris", 8: "hall", 9: "hall", 10: "debris"}


def floor_plan(floor: int) -> dict:
    """그 층의 방 용도. 표에 없는 층(10층보다 높은 건물)은 2~10층을 되풀이한다."""
    return FLOOR_PLAN.get(floor) or FLOOR_PLAN[2 + (floor - 2) % 9]


def lobby_kind(floor: int) -> str:
    return LOBBY_KIND.get(floor) or LOBBY_KIND[2 + (floor - 2) % 9]


# --- 공용 공간 -----------------------------------------------------------------

def _common(cfg: BuildingConfig, floor: int, out: list[Prop]):
    BX, BY = cfg.size_x, cfg.size_y
    xr, rd, rw = cfg.rooms_x1, cfg.room_depth, cfg.room_width
    xe = BX - 0.5                      # 동쪽 벽에 붙이는 x

    def add(kind, x, y, yaw=0.0, **kw):
        out.append(Prop(kind, floor, x, y, yaw, **kw))

    # 복도: 서쪽 끝 휴게 자리, 문 옆 소화기
    add("sofa", 0.55, BY / 2, 0.0)
    add("plant", 0.4, rd + 0.45)
    add("trash", 0.4, BY - rd - 0.4)
    for k in range(cfg.rooms_per_side):
        add("extinguisher", k * rw + 1.2, rd + 0.12)
    # 계단 앞
    add("exit_sign", cfg.stair_x0 - 1.8, BY - 0.04, OUT)
    add("extinguisher", xr + 0.25, BY - 0.25)
    add("plant", xe + 0.1, 0.45)
    add("plant", xr + 0.45, 0.45)

    kind = lobby_kind(floor)
    if kind == "lobby":                # 로비: 안내 데스크, 대기 소파, 자판기
        add("counter", xe - 0.3, 5.5, PI)
        add("chair", xe + 0.2, 5.5, PI)
        add("sofa", xr + 0.6, 5.2, 0.0)
        add("sofa", xr + 0.6, 7.4, 0.0)
        add("coffee_table", xr + 1.7, 6.3)
        add("vending", xe, 8.3, PI)
        add("vending", xe, 9.4, PI, color="0.15 0.35 0.75 1")
        add("trash", xe + 0.1, 7.5)
        add("exit_sign", sum(cfg.entrance) / 2, 0.04, IN)
    elif kind == "lounge":             # 라운지
        add("copier", xe, 3.0, PI)
        add("water_dispenser", xe + 0.2, 4.0, PI)
        add("bookshelf", xe + 0.2, 8.5, PI)
        add("sofa", xr + 0.6, 6.5, 0.0)
        add("sofa", xr + 2.9, 6.5, PI)
        add("coffee_table", xr + 1.75, 6.5)
        for x in (xr + 2.0, xr + 4.5):
            add("round_table", x, 1.4)
            add("stool", x - 0.65, 1.4)
            add("stool", x + 0.65, 1.4)
    elif kind == "hall":               # 주거 층 현관 홀: 소파, 책장, 화분, 택배 상자
        add("sofa", xr + 0.6, 6.2, 0.0, color="0.45 0.4 0.33 1")
        add("coffee_table", xr + 1.7, 6.2)
        add("bookshelf", xe + 0.2, 7.9, PI)
        add("cabinet", xe + 0.15, 3.4, PI)
        add("plant", xe + 0.1, 5.6)
        add("plant", xr + 0.45, 9.4)
        for x, y, dz in ((xe - 0.1, 2.0, 0), (xe - 0.1, 2.5, 0), (xe - 0.1, 2.25, 0.4)):
            add("box", x, y, dz=dz)
    else:                              # 불이 크게 난 층: 무너진 잔해와 짐
        add("debris", xr + 3.2, 7.2, 0.9)
        add("sofa", xr + 0.6, 6.0, 0.0, color="0.5 0.35 0.3 1")
        add("bookshelf", xe + 0.2, 8.6, PI)
        add("gas_cylinder", xe + 0.1, 5.2)
        for x, y, dz in ((xe - 0.1, 1.6, 0), (xe - 0.1, 2.1, 0), (xe - 0.1, 1.85, 0.4), (xr + 1.5, 9.6, 0)):
            add("box", x, y, dz=dz)


def _street(cfg: BuildingConfig, out: list[Prop]):
    BX, BY = cfg.size_x, cfg.size_y
    ex = sum(cfg.entrance) / 2

    def add(kind, x, y, yaw=0.0, **kw):
        out.append(Prop(kind, 1, x, y, yaw, **kw))

    add("fire_truck", ex - 8.0, -6.6)
    for dx, dy in ((-2.9, -3.4), (-1.7, -4.3), (1.7, -4.3), (2.9, -3.4)):
        add("cone", ex + dx, -0.0 + dy)
    add("hydrant", ex - 3.6, -1.0)
    add("car", BX + 13.0, -5.6, color="0.2 0.25 0.5 1")
    add("car", -8.0, -5.6, color="0.85 0.85 0.85 1")
    add("car", 1.0, -12.3, PI, color="0.5 0.1 0.1 1")
    add("car", BX + 19.0, -12.3, PI, color="0.1 0.1 0.12 1")
    for x in (-18.0, 5.0, BX + 5.0, BX + 24.0):
        add("street_lamp", x, -3.6, OUT)
    for x in (-11.0, 1.5, BX + 2.5, BX + 10.0):
        add("tree", x, -2.6)
    # 주변 건물
    add("building", -8.5, BY / 2, size=(5.5, 8.0, 12.0), color="0.6 0.55 0.5 1")
    add("building", BX + 10.0, BY / 2, size=(6.0, 8.5, 10.0), color="0.5 0.53 0.58 1")
    add("building", BX / 2, BY + 20.0, size=(17.0, 6.0, 15.0), color="0.58 0.58 0.55 1")
    add("car", 5.0, BY + 5.0, color="0.85 0.85 0.85 1")          # 건물 뒤 주차장
    add("car", 12.0, BY + 5.0, PI, color="0.3 0.35 0.3 1")
    add("building", -14.0, -27.0, size=(10.0, 8.0, 14.0), color="0.52 0.5 0.5 1")
    add("building", 7.0, -29.0, size=(8.0, 9.0, 24.0), color="0.45 0.5 0.56 1")
    add("building", BX + 9.0, -27.0, size=(11.0, 8.0, 12.0), color="0.6 0.58 0.52 1")


def _roof(cfg: BuildingConfig, out: list[Prop]):
    """옥상: 서쪽에 설비(물탱크, 실외기, 환기구), 가운데와 동쪽은 대피 장소로 비워 둔다."""
    BX, BY = cfg.size_x, cfg.size_y
    roof = cfg.roof_level

    def add(kind, x, y, yaw=0.0, **kw):
        out.append(Prop(kind, roof, x, y, yaw, **kw))

    add("water_tank", 2.2, BY - 2.2)
    for k in range(4):
        add("ac_unit", 1.2 + 1.5 * k, 1.0, IN)
    add("ac_unit", 5.4, BY - 1.2, OUT)
    add("ac_unit", 6.9, BY - 1.2, OUT)
    for x, y in ((4.6, 6.0), (9.2, 3.4), (9.2, 10.4), (14.5, BY - 1.0)):
        add("roof_vent", x, y)
    add("exit_sign", cfg.stair_x0 - cfg.partition - 0.04, BY - cfg.flight_width / 2, PI)
    add("antenna", BX - 1.0, BY - 1.0, dz=cfg.penthouse + 0.15)


def default_props(cfg: BuildingConfig) -> list[Prop]:
    out: list[Prop] = []
    for floor in range(1, cfg.floors + 1):
        plan = floor_plan(floor)
        for name, fill in plan.items():
            if name not in cfg.rooms():
                continue
            placer = _Placer(room_frame(cfg, name), floor, out)
            # 남쪽 끝 방은 로비 쪽에도 문이 있어 그 벽은 비운다
            if fill is office and name == f"S{cfg.rooms_per_side}":
                fill(placer, side_door=True)
            else:
                fill(placer)
        _common(cfg, floor, out)
    _roof(cfg, out)
    _street(cfg, out)
    return out
