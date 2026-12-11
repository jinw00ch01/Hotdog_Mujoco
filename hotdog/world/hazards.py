"""불 · 연기 · 사람 (시각적 대역).

MuJoCo 는 불과 연기를 시뮬레이션하지 못하므로 빛을 내는 반투명 geom 과 광원으로 나타낸다.
불의 세기(HP)와 물줄기에 의한 소화는 이후 단계에서 규칙으로 처리한다.
"""

from __future__ import annotations

import math
import zlib
from dataclasses import dataclass, field

import mujoco
import numpy as np

from .building import BuildingConfig


@dataclass
class Fire:
    name: str
    floor: int
    x: float
    y: float
    scale: float = 1.0
    hp: float = 100.0
    dz: float = 0.0            # 그 층 바닥에서의 높이 (계단참의 불은 반 층 위에 있다)
    big: bool = False          # 큰불: 천장까지 닿는 불기둥 (_big_fire)
    stairs: bool = False       # 비상계단 안의 불


@dataclass
class Smoke:
    name: str
    floor: int
    x: float
    y: float
    radius: float = 1.5
    dz: float = 0.0
    thick: bool = False        # 큰불의 짙고 검은 연기
    source: str = ""           # 이 연기를 내는 불의 이름 (없으면 이름의 smoke 를 fire 로 바꾼 것)
    clears: bool = False       # 불이 꺼지면 연기도 모두 걷힌다 (계단의 연기)

    @property
    def fire(self) -> str:
        return self.source or self.name.replace("smoke", "fire")


@dataclass
class Plume:
    """남쪽 유리벽 창틈으로 새어 나와 외벽을 타고 오르는 연기 (건물 밖에서 화재 층을 알아보는 단서).

    그 층의 불이 다 꺼지면 걷힌다. x 는 건물 좌표, size 는 굵기의 배율이다.
    """
    name: str
    floor: int
    x: float
    size: float = 1.0


@dataclass
class Person:
    name: str
    floor: int
    x: float
    y: float
    yaw: float = 0.0
    lying: bool = False
    shirt: str = "0.15 0.35 0.75 1"
    # 움직이는 사람 (hotdog/world/crowd.py 가 움직인다). floor, x, y 는 처음 서 있는 자리다
    role: str = "still"        # still 제자리 | wander 층 안을 돌아다님 | evacuate 계단으로 대피 | roof 옥상에 대피해 있음
    start: float = 0.0         # evacuate: 대피를 시작하는 때 (s)
    speed: float = 1.0         # 걷는 속도 (m/s)
    stops: list = field(default_factory=list)      # wander: 오가는 곳들 [(x, y), ...]

    @property
    def moving(self) -> bool:
        return self.role != "still"


@dataclass
class Scenario:
    fires: list[Fire] = field(default_factory=list)
    smokes: list[Smoke] = field(default_factory=list)
    people: list[Person] = field(default_factory=list)
    plumes: list[Plume] = field(default_factory=list)
    fire_floors: list[int] = field(default_factory=list)     # 불이 난 층 (무작위 시나리오)
    seed: int | None = None

    def floors_with_fire(self) -> list[int]:
        """불이 하나라도 있는 층 (계단의 불은 빼고)."""
        return sorted({f.floor for f in self.fires if not f.stairs})


SHIRTS = ("0.15 0.35 0.75 1", "0.75 0.2 0.2 1", "0.8 0.65 0.15 1", "0.3 0.3 0.35 1", "0.2 0.5 0.6 1",
          "0.9 0.9 0.9 1", "0.75 0.45 0.15 1", "0.55 0.3 0.65 1", "0.2 0.6 0.3 1", "0.8 0.3 0.45 1")
BIG_FIRE_HP = 300.0        # 큰불은 보통 불(100)의 세 배쯤 물을 맞아야 꺼진다


def stair_fire_spot(cfg: BuildingConfig) -> tuple[float, float, float]:
    """계단참의 불 자리 (x, y, 아래층 바닥에서의 높이). 올라가는 구간(A) 끝이라 아래층 계단 앞에서 올려다보인다."""
    x_land = cfg.stair_x0 + cfg.flight_run
    return x_land + 0.8, sum(cfg.lane_a) / 2 + 0.15, cfg.riser * cfg.risers_per_flight


def random_scenario(cfg: BuildingConfig | None = None, seed: int | None = None,
                    fire_floors: list[int] | None = None, movers: bool = True) -> Scenario:
    """2~3개 층(1층 제외)을 골라 그 층 전체에 불을 낸다.

    불이 난 층은 방 대부분과 복도 · 로비에 불이 있고 그 가운데 한두 곳은 큰불이다. 그 층으로 올라가는 비상계단의
    계단참에도 불이나 연기 나는 불씨가 있어서, 물로 끄고 지나가야 한다. 남쪽 유리벽 쪽 방에는 꼭 불을 두고 창밖으로
    연기가 새어 나오게 해서 건물 밖(드론)에서도 화재 층이 보인다. 사람은 모든 층에 있다.
    seed 가 같으면 같은 시나리오가 나온다. fire_floors 를 주면 층은 고르지 않고 그 층들에 불을 낸다.

    movers: 움직이는 사람도 둔다. 층마다 돌아다니는 사람 한 명과 대피하는 사람 한두 명, 옥상에 먼저 올라와 있는
            사람 두 명이다 (움직임은 hotdog/world/crowd.py). 끄면 제자리에 있는 사람만 남고, 그 사람들과 불의
            자리는 켰을 때와 같다.
    """
    from .layout import default_props, room_frame
    from .props import prop_footprints, segment_blocked

    cfg = cfg or BuildingConfig()
    if seed is None:
        seed = int(np.random.SeedSequence().entropy % 100000)
    rng = np.random.default_rng(seed)
    if fire_floors is None:
        count = int(rng.integers(2, 4))
        fire_floors = sorted(int(f) for f in rng.choice(np.arange(2, cfg.floors + 1), size=count, replace=False))
    sc = Scenario(fire_floors=sorted(fire_floors), seed=seed)
    props = default_props(cfg)
    rooms = cfg.rooms()
    taken: dict[int, list[tuple[float, float, float]]] = {}     # 층마다 이미 놓은 것 (x, y, 반지름)

    def clearance(floor, x, y):
        """그 자리에서 가장 가까운 가구 · 이미 놓은 것까지의 거리 (m)."""
        d = min((math.hypot(p.x - x, p.y - y) - 0.55 for p in props if p.floor == floor), default=9.0)
        return min([d] + [math.hypot(px - x, py - y) - pr for px, py, pr in taken.get(floor, [])])

    footprints: dict[int, list] = {}
    flames: dict[int, list] = {}            # 층마다 불꽃이 가리는 네모 (x, y, 반폭, 반폭, 0)

    def in_sight(floor, x, y, eyes):
        """eyes(둘러보는 자리들) 가운데 한 곳에서라도 (x, y) 의 바닥 가까이가 가구 · 불에 가리지 않고 보이는가."""
        if floor not in footprints:
            footprints[floor] = prop_footprints(props, floor)
        boxes = footprints[floor] + flames.get(floor, [])
        return any(not segment_blocked(e, (x, y), boxes) for e in eyes)

    def pick(floor, x0, x1, y0, y1, need, tries=40, eyes=None):
        """네모 안에서 둘레가 need 넘게 비어 있는 자리 (없으면 가장 넓게 비어 있는 자리).

        eyes 를 주면 그 가운데 한 곳에서 보이는 자리만 고른다 (보이는 자리가 하나도 없으면 가리지 않고 고른다).
        """
        best, best_c = None, -99.0
        for _ in range(tries):
            x, y = float(rng.uniform(x0, x1)), float(rng.uniform(y0, y1))
            c = clearance(floor, x, y)
            seen = eyes is None or in_sight(floor, x, y, eyes)
            score = c if seen else c - 50.0
            if score > best_c:
                best, best_c = (x, y), score
            if seen and c >= need and rng.random() < 0.5:
                break
        if best_c < -40.0:                      # 가구가 빽빽한 방: 둘러보는 자리 가까이에서 다시 찾는다
            ex, ey = eyes[0]
            for _ in range(tries):
                x = float(np.clip(ex + rng.uniform(-2.2, 2.2), x0 - 0.4, x1 + 0.4))
                y = float(np.clip(ey + rng.uniform(-2.2, 2.2), min(y0, ey) - 0.4, max(y1, ey) + 0.4))
                c = clearance(floor, x, y)
                if c > best_c + 50.0 and c > 0.1 and math.hypot(x - ex, y - ey) > 0.9 and in_sight(floor, x, y, eyes):
                    best, best_c = (x, y), c - 50.0
        return best

    def lookouts(name):
        """그 방을 수색할 때 서서 둘러보는 자리들 (hotdog/mission/viewpoints.py 와 같은 곳)."""
        x0, x1, y0, y1 = rooms[name]
        xc = (x0 + x1) / 2
        if name == "lobby":
            return [(xc, y0 + 0.27 * (y1 - y0)), (xc, y0 + 0.72 * (y1 - y0))]
        return [(xc, y1 - 1.3) if name[0] == "S" else (xc, y0 + 1.3)]

    def room_box(name, margin=1.3, door=2.1):
        """방 안쪽 네모: 벽에서 margin, 문에서 door 만큼 떨어진 곳 (문 앞은 로봇이 서서 둘러보는 자리다)."""
        fr = room_frame(cfg, name)
        ya, yb = (fr.y0 + margin, fr.y1 - door) if fr.south else (fr.y0 + door, fr.y1 - margin)
        return fr.x0 + margin, fr.x1 - margin, ya, yb

    def add_fire(floor, tag, x, y, scale, big=False):
        name = f"fire_{floor}f_{tag}"
        sc.fires.append(Fire(name, floor, round(x, 2), round(y, 2), scale=round(scale, 2), big=big,
                             hp=BIG_FIRE_HP if big else 100.0))
        radius = (2.6 if big else 1.7) * (0.8 + 0.2 * scale)
        sc.smokes.append(Smoke(f"smoke_{floor}f_{tag}", floor, round(x + 0.3, 2), round(y - 0.2, 2),
                               round(radius, 2), thick=big))
        taken.setdefault(floor, []).append((x, y, 0.62 * scale + 0.5))
        flames.setdefault(floor, []).append((x, y, 0.45 * scale, 0.45 * scale, 0.0))

    lobby = rooms["lobby"]
    corridor = rooms["corridor"]
    for floor in sc.fire_floors:
        names = [n for n in rooms if n[0] in "SN" and n[1:].isdigit()]
        south = [n for n in names if n[0] == "S"]
        burning = {n for n in names if rng.random() < 0.7}
        burning.add(str(rng.choice(south)))                       # 밖에서 보이는 남쪽 방 하나는 꼭 탄다
        big_room = str(rng.choice(sorted(burning)))
        for n in sorted(burning):
            big = n == big_room
            scale = float(rng.uniform(1.7, 2.0)) if big else float(rng.uniform(0.7, 1.15))
            x, y = pick(floor, *room_box(n, margin=1.7 if big else 1.3), need=1.0 if big else 0.7)
            add_fire(floor, n.lower(), x, y, scale, big)
        # 로비: 큰불 하나 (가운데 넓은 곳), 복도: 보통 불 하나
        x, y = pick(floor, lobby[0] + 2.2, lobby[1] - 2.2, lobby[2] + 2.5, lobby[3] - 2.6, need=1.3)
        add_fire(floor, "lobby", x, y, float(rng.uniform(1.8, 2.2)), big=True)
        if rng.random() < 0.8:
            x, y = pick(floor, corridor[0] + 2.0, corridor[1] - 1.5, corridor[2] + 1.2, corridor[3] - 1.2, need=0.6)
            add_fire(floor, "corridor", x, y, float(rng.uniform(0.6, 0.85)))
        # 창밖으로 새는 연기: 불이 난 남쪽 방마다 한 줄기, 로비 앞에도 한 줄기
        for n in sorted(burning & set(south)):
            x0, x1 = rooms[n][0], rooms[n][1]
            sc.plumes.append(Plume(f"plume_{floor}f_{n.lower()}", floor, round(float(rng.uniform(x0 + 1.2, x1 - 1.2)), 2),
                                   round(float(rng.uniform(0.9, 1.3)), 2)))
        sc.plumes.append(Plume(f"plume_{floor}f_lobby", floor, round(float(rng.uniform(lobby[0] + 1.5, lobby[1] - 1.5)), 2),
                               round(float(rng.uniform(1.0, 1.4)), 2)))

    # 비상계단: 불이 난 층으로 올라가는 계단참마다 불(또는 연기 나는 불씨), 그 위 계단참에도 절반쯤
    sx, sy, sz = stair_fire_spot(cfg)
    landings = set()
    for floor in sc.fire_floors:
        landings.add(floor - 1)                                   # floor-1 층과 floor 층 사이의 계단참
        if rng.random() < 0.5:
            landings.add(floor)                                   # 불이 난 층과 그 위층(또는 옥상) 사이
    for lo in sorted(landings):
        smolder = rng.random() < 0.4                              # 불꽃은 작고 연기가 짙은 불씨
        name = f"fire_{lo}f_stairs"
        sc.fires.append(Fire(name, lo, round(sx, 2), round(sy, 2), scale=0.6 if smolder else float(round(rng.uniform(0.9, 1.1), 2)),
                             dz=sz, stairs=True))
        sc.smokes.append(Smoke(f"smoke_{lo}f_stairs", lo, round(sx - 0.1, 2), round(cfg.stair_y0 + cfg.stair_w / 2, 2),
                               1.25, dz=sz, thick=smolder, source=name, clears=True))

    # 사람: 불이 난 층에는 쓰러진 사람과 서 있는 사람, 다른 층에는 한두 명
    k = 0
    for floor in range(1, cfg.floors + 1):
        on_fire = floor in sc.fire_floors
        count = int(rng.integers(2, 4)) if on_fire else int(rng.integers(1, 3))
        places = [n for n in rooms if n[0] in "SN" and n[1:].isdigit()] + ["lobby"]
        for n in rng.choice(places, size=min(count, len(places)), replace=False):
            n = str(n)
            lying = on_fire and rng.random() < 0.6
            if n == "lobby":
                box = (lobby[0] + 1.5, lobby[1] - 1.5, lobby[2] + 1.5, lobby[3] - 1.5)
            else:
                box = room_box(n, margin=1.0, door=1.9)
            # 수색하는 쪽이 방에 들어와 둘러보면 보이는 자리에 둔다 (가구 뒤에 완전히 가린 사람은 찾을 길이 없다)
            x, y = pick(floor, *box, need=1.1 if lying else 0.6, eyes=lookouts(n))
            sc.people.append(Person(f"person_{floor}f_{n.lower()}", floor, round(x, 2), round(y, 2),
                                    round(float(rng.uniform(-math.pi, math.pi)), 2), lying, SHIRTS[k % len(SHIRTS)]))
            taken.setdefault(floor, []).append((x, y, 1.0 if lying else 0.45))
            k += 1

    if movers:
        # 움직이는 사람은 난수를 따로 쓴다: 위에서 놓은 불과 제자리 사람은 movers 를 켜든 끄든 같다
        rng = np.random.default_rng([seed, 1010])
        places = [n for n in rooms if n[0] in "SN" and n[1:].isdigit()]

        def spot(floor, where, need=0.7):
            if where == "lobby":
                box = (lobby[0] + 1.2, lobby[1] - 1.2, lobby[2] + 1.5, lobby[3] - 1.5)
            elif where == "corridor":
                box = (corridor[0] + 1.0, corridor[1] - 0.6, corridor[2] + 0.7, corridor[3] - 0.7)
            else:
                box = room_box(where, margin=1.0, door=1.2)
            x, y = pick(floor, *box, need=need, tries=60)
            return round(x, 2), round(y, 2)

        def add(name, floor, x, y, role, **kw):
            sc.people.append(Person(name, floor, x, y, round(float(rng.uniform(-math.pi, math.pi)), 2), False,
                                    SHIRTS[len(sc.people) % len(SHIRTS)], role=role, **kw))
            taken.setdefault(floor, []).append((x, y, 0.45))

        for floor in range(1, cfg.floors + 1):
            # 돌아다니는 사람: 방 두세 곳과 복도 · 로비를 오간다 (1층은 로비와 복도만)
            where = ["lobby", "corridor"] + ([] if floor == 1 else [str(n) for n in rng.choice(places, size=3, replace=False)])
            stops = [spot(floor, w, need=0.9) for w in where]
            order = [int(i) for i in rng.permutation(len(stops))]
            stops = [stops[i] for i in order]
            add(f"person_{floor}f_walk", floor, *stops[0], "wander", stops=stops, speed=round(float(rng.uniform(0.8, 1.05)), 2))
            taken[floor] += [(x, y, 0.6) for x, y in stops[1:]]        # 서 있다 가는 곳에는 다른 사람을 두지 않는다
            # 대피하는 사람: 저마다 다른 때에 출발한다. 1층 사람은 곧장 출입구로 나간다
            count = 1 if floor == 1 else int(rng.integers(1, 3))
            for j, w in enumerate(rng.choice(places + ["lobby", "corridor"], size=count, replace=False)):
                x, y = spot(floor, str(w))
                add(f"person_{floor}f_evac{j + 1}", floor, x, y, "evacuate", start=round(float(rng.uniform(5.0, 330.0)), 1),
                    speed=round(float(rng.uniform(1.0, 1.3)), 2))
        # 옥상: 먼저 올라와 대피 장소에서 손을 흔드는 사람들
        from .interior import ROOF_ASSEMBLY
        for j, (dx, dy) in enumerate(((-0.9, 0.5), (0.8, -0.4))):
            add(f"person_roof_{j + 1}", cfg.roof_level, ROOF_ASSEMBLY[0] + dx, ROOF_ASSEMBLY[1] + dy, "roof")
    return sc


def default_scenario(cfg: BuildingConfig | None = None) -> Scenario:
    """예전 기본 시나리오: 모든 층에 불이 두세 곳씩 (불 23곳, 사람 17명). 좌표는 방 안 (u, v) 로 적는다 (layout.py 참고).

    지금 기본은 random_scenario 다. 이것은 10개 층을 다 도는 시험과 예전 결과와의 비교용으로 남겨 둔다.
    """
    from .layout import room_frame

    cfg = cfg or BuildingConfig()
    sc = Scenario()

    def spot(room, u, v, yaw=0.0):
        return room_frame(cfg, room).at(u, v, yaw)

    def fire(floor, room, u, v, scale, smoke=1.6):
        x, y, _ = spot(room, u, v)
        name = f"fire_{floor}f_{room.lower()}"
        sc.fires.append(Fire(name, floor, x, y, scale=scale))
        sc.smokes.append(Smoke(name.replace("fire", "smoke"), floor, x + 0.3, y - 0.2, smoke))

    def person(floor, room, u, v, yaw=0.0, lying=False, shirt="0.15 0.35 0.75 1"):
        x, y, wyaw = spot(room, u, v, yaw)
        sc.people.append(Person(f"person_{floor}f_{room.lower()}", floor, x, y, wyaw, lying, shirt))

    lobby = cfg.rooms()["lobby"]
    lx, ly = lobby[0], lobby[2]
    mid_y = cfg.size_y / 2

    def lobby_fire(floor, dx, dy, scale, smoke):
        sc.fires.append(Fire(f"fire_{floor}f_lobby", floor, lx + dx, ly + dy, scale=scale))
        sc.smokes.append(Smoke(f"smoke_{floor}f_lobby", floor, lx + dx - 0.6, ly + dy + 0.3, smoke))

    def corridor_fire(floor, x, scale, smoke):
        sc.fires.append(Fire(f"fire_{floor}f_corridor", floor, x, mid_y, scale=scale))
        sc.smokes.append(Smoke(f"smoke_{floor}f_corridor", floor, x - 0.4, mid_y, smoke))

    # 층별 (불, 사람). 5층 구내식당 주방에서 난 불이 위로 번졌고, 꼭대기 층과 7층이 가장 심하다.
    floors = {
        1: lambda: (fire(1, "S3", 4.2, 4.5, 0.9), fire(1, "S2", 2.8, 3.9, 0.7, smoke=1.3),
                    person(1, "S1", 2.8, 2.2, yaw=1.0),
                    person(1, "N3", 2.8, 2.8, yaw=0.4, lying=True, shirt="0.8 0.65 0.15 1")),
        2: lambda: (fire(2, "N1", 2.8, 4.9, 1.0, smoke=2.0), fire(2, "S2", 2.8, 3.4, 0.8),
                    lobby_fire(2, 5.5, 6.3, 0.9, 2.0),
                    person(2, "S1", 2.8, 2.9, yaw=1.2, lying=True, shirt="0.75 0.2 0.2 1"),
                    person(2, "N3", 2.6, 1.9, yaw=-0.8)),
        3: lambda: (fire(3, "N2", 3.4, 2.6, 0.7, smoke=1.4),
                    person(3, "S2", 2.8, 2.6, yaw=0.6, shirt="0.3 0.3 0.35 1")),
        4: lambda: (fire(4, "N2", 2.8, 4.6, 0.9, smoke=1.8), fire(4, "S3", 3.6, 4.2, 0.8),
                    person(4, "N3", 2.8, 2.2, yaw=-0.4, lying=True, shirt="0.2 0.5 0.6 1")),
        5: lambda: (fire(5, "S3", 4.4, 4.2, 1.3, smoke=2.4), fire(5, "S1", 2.8, 3.6, 0.8),
                    lobby_fire(5, 4.6, 5.8, 1.0, 2.2),
                    person(5, "S2", 2.8, 2.4, yaw=0.9, lying=True, shirt="0.9 0.9 0.9 1"),
                    person(5, "N2", 2.8, 2.6, yaw=-0.6, shirt="0.75 0.45 0.15 1")),
        6: lambda: (fire(6, "S2", 3.0, 3.6, 0.9, smoke=1.8), corridor_fire(6, 11.5, 0.6, 2.0),
                    person(6, "S1", 2.8, 2.9, yaw=0.3, shirt="0.15 0.35 0.75 1"),
                    person(6, "N3", 2.6, 2.0, yaw=-0.9, lying=True, shirt="0.55 0.3 0.65 1")),
        7: lambda: (fire(7, "S3", 4.7, 4.0, 1.1, smoke=2.0), fire(7, "N2", 3.4, 2.6, 0.8),
                    lobby_fire(7, 5.0, 3.4, 1.4, 2.8), corridor_fire(7, 8.4, 0.6, 2.2),
                    person(7, "S1", 2.8, 2.9, yaw=0.3, lying=True, shirt="0.2 0.6 0.3 1"),
                    person(7, "N3", 1.6, 2.4, yaw=-0.5, shirt="0.55 0.3 0.65 1")),
        8: lambda: (fire(8, "N2", 3.2, 3.2, 0.8, smoke=1.6),
                    person(8, "S2", 2.6, 2.6, yaw=1.1, lying=True, shirt="0.8 0.3 0.45 1")),
        9: lambda: (fire(9, "S2", 3.2, 3.8, 1.0, smoke=2.0), fire(9, "N1", 2.8, 4.4, 0.8),
                    person(9, "N2", 2.8, 2.4, yaw=-0.3, shirt="0.25 0.25 0.6 1"),
                    person(9, "S1", 2.6, 2.4, yaw=0.8, lying=True, shirt="0.85 0.75 0.3 1")),
        10: lambda: (fire(10, "S3", 4.6, 4.0, 1.1, smoke=2.0), lobby_fire(10, 5.0, 3.6, 1.4, 2.8),
                     corridor_fire(10, 9.0, 0.7, 2.2),
                     person(10, "N1", 2.8, 2.6, yaw=-0.5, shirt="0.6 0.2 0.2 1"),
                     sc.people.append(Person("person_10f_lobby", 10, lx + 1.6, ly + 8.2, 0.9, True, "0.9 0.9 0.9 1"))),
    }
    for floor in range(1, cfg.floors + 1):
        if floor in floors:
            floors[floor]()
    return sc


_SMOKE_ASSETS = """
    <material name="char" rgba="0.04 0.035 0.03 1" roughness="1" metallic="0"/>
    <material name="smoke" rgba="0.13 0.13 0.14 0.26" roughness="1" metallic="0"/>
    <material name="smoke_thin" rgba="0.26 0.26 0.27 0.15" roughness="1" metallic="0"/>
    <material name="smoke_thick" rgba="0.05 0.05 0.055 0.5" roughness="1" metallic="0"/>
    <material name="plume" rgba="0.07 0.07 0.075 0.55" roughness="1" metallic="0"/>
    <material name="plume_thin" rgba="0.16 0.16 0.17 0.3" roughness="1" metallic="0"/>
"""

# 불꽃은 스스로 빛나기만 하고 주변 빛은 반사하지 않아야 한다. 그러지 않으면 바로 옆에 둔 불빛 광원에
# 하얗게 타 버린다. 그래서 바탕색은 검정, 색은 발광 텍스처로 준다.
HAZARD_ASSETS = _SMOKE_ASSETS + """
    <texture type="2d" name="flame_outer" builtin="flat" rgb1="1.0 0.25 0.03" width="8" height="8"/>
    <texture type="2d" name="flame_mid" builtin="flat" rgb1="1.0 0.45 0.06" width="8" height="8"/>
    <texture type="2d" name="flame_inner" builtin="flat" rgb1="1.0 0.8 0.3" width="8" height="8"/>
    <material name="flame_outer" rgba="0 0 0 0.5" emission="0.9" roughness="1" metallic="0"><layer texture="flame_outer" role="emissive"/></material>
    <material name="flame_mid" rgba="0 0 0 0.62" emission="1.25" roughness="1" metallic="0"><layer texture="flame_mid" role="emissive"/></material>
    <material name="flame_inner" rgba="0 0 0 0.8" emission="1.8" roughness="1" metallic="0"><layer texture="flame_inner" role="emissive"/></material>
    <material name="ember" rgba="0 0 0 1" emission="0.7" roughness="1" metallic="0"><layer texture="flame_outer" role="emissive"/></material>
"""

# 고전 OpenGL 렌더러용: 발광 텍스처를 모르므로 색을 직접 준다.
HAZARD_ASSETS_CLASSIC = _SMOKE_ASSETS + """
    <material name="flame_outer" rgba="1.0 0.35 0.05 0.55" emission="1"/>
    <material name="flame_mid" rgba="1.0 0.55 0.1 0.7" emission="1"/>
    <material name="flame_inner" rgba="1.0 0.85 0.2 0.85" emission="1"/>
    <material name="ember" rgba="1.0 0.3 0.04 1" emission="1"/>
"""

FIRE_LIGHT_INTENSITY = 6000      # scale 1 인 불 하나가 내는 빛 (cd). 낮의 노출에서도 주위가 물들게 한다
SKIN = "0.87 0.72 0.6 1"
PANTS = "0.13 0.14 0.2 1"
HAIR = "0.08 0.06 0.05 1"
SHOE = "0.1 0.1 0.11 1"


def _rng(name: str):
    return np.random.default_rng(zlib.crc32(name.encode()))


def _flame(name, mat, x, y, z, rx, rz):
    return (f'<geom name="{name}" class="visual" castshadow="false" type="ellipsoid" material="{mat}" '
            f'pos="{x:.3f} {y:.3f} {z:.3f}" size="{rx:.3f} {rx:.3f} {rz:.3f}"/>')


MAX_FLAMES = 24            # 불 하나의 불꽃 갈래 수의 위쪽 한계 (이름 {불}_flame0.. 을 찾을 때 쓴다)
MAX_PUFFS = 16             # 연기 하나의 덩어리 수의 위쪽 한계 ({연기}_puff0..)


def flame_names(f: Fire) -> list[str]:
    """이 불의 불꽃 geom 이름들 (불꽃 갈래와 잉걸불). 인식이 "불" 로 치는 도형이다."""
    return [f"{f.name}_flame{k}" for k in range(len(flame_thresholds(f)))] + [f"{f.name}_ember"]


def smoke_names(s: Smoke) -> list[str]:
    return [s.name] + [f"{s.name}_puff{k}" for k in range(MAX_PUFFS)]


def flame_thresholds(f: Fire) -> tuple[float, ...]:
    """불의 세기(1 → 0)가 이 값 아래로 내려가면 그 불꽃 갈래를 숨긴다 (갈래 번호 순서).

    보통 불: 옆으로 번진 작은 불꽃(3~7)이 먼저 사라지고 큰 바깥 불꽃(0), 가운데(1), 속불꽃(2) 순서로 꺼진다.
    큰불: 둘레의 작은 불꽃(9~), 곁기둥 셋(3~8), 가운데 기둥(0~2) 순서로 꺼진다.
    """
    if f.big:
        return (0.22, 0.12, 0.0, 0.52, 0.45, 0.66, 0.59, 0.8, 0.73) + tuple(0.97 - 0.015 * k for k in range(9))
    return FLAME_THRESHOLD


def _fire_body(cfg: BuildingConfig, f: Fire, parts: list[str], ember: float, char: float, light_z: float,
               reach: float) -> str:
    z = cfg.floor_z(f.floor) + f.dz
    s = f.scale
    body = "\n      ".join(parts)
    return f"""<body name="{f.name}" pos="{f.x} {f.y} {z:.3f}">
      <site name="{f.name}" pos="0 0 {0.4 * s:.3f}" size="0.05" rgba="1 0 0 0"/>
      {body}
      <geom name="{f.name}_ember" class="visual" castshadow="false" type="cylinder" material="ember" pos="0 0 0.012" size="{ember:.3f} 0.006"/>
      <geom name="{f.name}_base" class="visual" type="cylinder" material="char" pos="0 0 0.008" size="{char:.3f} 0.004"/>
      <light name="{f.name}_light" type="point" pos="0 0 {light_z:.3f}" diffuse="1.0 0.5 0.15" attenuation="1 0.1 0.08"
             range="{reach:.0f}" intensity="{FIRE_LIGHT_INTENSITY * s * s:.0f}" bulbradius="{0.25 * s:.2f}" castshadow="false"/>
    </body>"""


def _fire(cfg: BuildingConfig, f: Fire) -> str:
    """불: 겹친 불꽃 여러 갈래 + 숯 자국 + 주위를 물들이는 주황빛 광원.

    불꽃 geom 이름은 {이름}_flame0.. 이고 HazardAnimator 가 이들을 일렁이게 한다.
    """
    if f.big:
        return _big_fire(cfg, f)
    s, rng = f.scale, _rng(f.name)
    parts = [_flame(f"{f.name}_flame0", "flame_outer", 0, 0, 0.55 * s, 0.36 * s, 0.6 * s),
             _flame(f"{f.name}_flame1", "flame_mid", 0, 0, 0.42 * s, 0.25 * s, 0.45 * s),
             _flame(f"{f.name}_flame2", "flame_inner", 0, 0, 0.3 * s, 0.15 * s, 0.3 * s)]
    for k in range(3, 8):                       # 옆으로 번진 작은 불꽃
        ang, r = rng.uniform(0, 2 * np.pi), rng.uniform(0.22, 0.42) * s
        h = rng.uniform(0.18, 0.38) * s
        mat = "flame_outer" if k % 2 else "flame_mid"
        parts.append(_flame(f"{f.name}_flame{k}", mat, r * np.cos(ang), r * np.sin(ang), h * 0.9,
                            rng.uniform(0.1, 0.17) * s, h))
    return _fire_body(cfg, f, parts, 0.3 * s, 0.62 * s, 0.7 * s, 9)


def _big_fire(cfg: BuildingConfig, f: Fire) -> str:
    """큰불: 천장 가까이 닿는 불기둥. 가운데 굵은 기둥 하나, 곁기둥 셋, 둘레에 번진 작은 불꽃 아홉 (모두 18갈래).

    크기는 scale 로 정한다 (2 면 높이 2.3 m, 바닥 지름 2 m 쯤). 보통 불을 크게만 한 것과 달리 바닥이 넓고 불기둥이
    여럿이라 멀리서도, 건물 밖에서도 큰불로 보인다. 빛도 scale 제곱으로 세다.
    """
    u, rng = f.scale / 2.0, _rng(f.name)
    n = f.name
    parts = [_flame(f"{n}_flame0", "flame_outer", 0, 0, 1.12 * u, 0.56 * u, 1.16 * u),
             _flame(f"{n}_flame1", "flame_mid", 0, 0, 0.86 * u, 0.4 * u, 0.9 * u),
             _flame(f"{n}_flame2", "flame_inner", 0, 0, 0.6 * u, 0.26 * u, 0.62 * u)]
    a0 = rng.uniform(0, 2 * np.pi)
    for c in range(3):                           # 곁기둥: 바깥 불꽃과 속불꽃 한 쌍씩
        ang, r = a0 + c * 2.1 + rng.uniform(-0.3, 0.3), rng.uniform(0.48, 0.62) * u
        h = rng.uniform(0.62, 0.85) * u
        x, y = r * np.cos(ang), r * np.sin(ang)
        parts.append(_flame(f"{n}_flame{3 + 2 * c}", "flame_outer", x, y, h * 0.95, 0.34 * u, h))
        parts.append(_flame(f"{n}_flame{4 + 2 * c}", "flame_inner" if c == 0 else "flame_mid", x, y, h * 0.6,
                            0.2 * u, h * 0.62))
    for k in range(9, 18):                       # 둘레에 번진 작은 불꽃
        ang, r = rng.uniform(0, 2 * np.pi), rng.uniform(0.7, 1.0) * u
        h = rng.uniform(0.22, 0.48) * u
        mat = "flame_outer" if k % 2 else "flame_mid"
        parts.append(_flame(f"{n}_flame{k}", mat, r * np.cos(ang), r * np.sin(ang), h * 0.9,
                            rng.uniform(0.13, 0.22) * u, h))
    return _fire_body(cfg, f, parts, 0.8 * u, 1.25 * u, 1.3 * u, 14)


def _puff(name, mat, x, y, z, rx, ry, rz):
    return (f'<geom name="{name}" class="visual" castshadow="false" type="ellipsoid" material="{mat}" '
            f'pos="{x:.3f} {y:.3f} {z:.3f}" size="{rx:.3f} {ry:.3f} {rz:.3f}"/>')


def _smoke(cfg: BuildingConfig, s: Smoke) -> str:
    """연기: 불에서 피어오르는 기둥 + 천장 아래에 깔린 층. geom 이름은 {이름}, {이름}_puff0.. 이다.

    thick 이면 큰불의 검고 짙은 연기로, 천장 아래 층이 두껍고 덩어리가 더 많다.
    """
    z0 = cfg.floor_z(s.floor) + s.dz
    zc = z0 + cfg.floor_height - cfg.slab
    r, rng = s.radius, _rng(s.name)
    dense = "smoke_thick" if s.thick else "smoke"
    out = [_puff(s.name, dense, s.x, s.y, zc - (0.5 if s.thick else 0.4), r, r * 0.8, 0.46 if s.thick else 0.36)]
    k = 0
    for h, rr in ((1.25, 0.26), (1.65, 0.36), (2.0, 0.5)):          # 기둥
        rr *= 1.5 if s.thick else 1.0
        rz = min(rr * 1.2, zc - 0.03 - (z0 + h))                    # 천장을 뚫고 윗층 바닥으로 나오지 않게
        out.append(_puff(f"{s.name}_puff{k}", dense, s.x - 0.3 + rng.uniform(-0.1, 0.1),
                         s.y + 0.2 + rng.uniform(-0.1, 0.1), z0 + h, rr, rr, rz))
        k += 1
    for _ in range(10 if s.thick else 6):                             # 천장 아래로 퍼진 덩어리
        ang, d = rng.uniform(0, 2 * np.pi), rng.uniform(0.4, 1.0) * r
        pr = rng.uniform(0.35, 0.6) * r
        mat = dense if rng.random() < (0.6 if s.thick else 0.4) else ("smoke" if s.thick else "smoke_thin")
        out.append(_puff(f"{s.name}_puff{k}", mat, s.x + d * np.cos(ang), s.y + d * 0.8 * np.sin(ang),
                         zc - rng.uniform(0.3, 0.6), pr, pr * rng.uniform(0.7, 1.0), rng.uniform(0.22, 0.34)))
        k += 1
    return "\n    ".join(out)


def _stair_smoke(cfg: BuildingConfig, s: Smoke) -> str:
    """계단참의 연기: 계단참 위쪽을 채운 층과, 두 계단 구간 위로 흘러내린 덩어리들. 불이 꺼지면 모두 걷힌다."""
    z0 = cfg.floor_z(s.floor) + s.dz                # 계단참 바닥
    x_land = cfg.stair_x0 + cfg.flight_run
    xm, hw = (x_land + cfg.size_x) / 2, (cfg.size_x - x_land) / 2 - 0.12
    ym, hy = cfg.stair_y0 + cfg.stair_w / 2, cfg.stair_w / 2 - 0.12
    rng = _rng(s.name)
    dense = "smoke_thick" if s.thick else "smoke"
    out = [_puff(s.name, dense, xm, ym, z0 + 2.05, hw, hy, 0.4)]
    k = 0
    for h, rr in ((1.1, 0.24), (1.45, 0.32), (1.75, 0.42)):         # 불 위의 기둥
        out.append(_puff(f"{s.name}_puff{k}", dense, s.x + rng.uniform(-0.08, 0.08), sum(cfg.lane_a) / 2 + 0.15,
                         z0 + h, rr, rr, rr * 1.2))
        k += 1
    for lane, sign in ((cfg.lane_b, 1), (cfg.lane_a, -1)):           # 위로 가는 구간과 아래로 가는 구간의 천장 밑
        for j in range(3):
            x = x_land - 0.35 - 0.6 * j + rng.uniform(-0.1, 0.1)
            rise = sign * (x_land - x) * cfg.riser / cfg.tread
            out.append(_puff(f"{s.name}_puff{k}", dense if j == 0 else ("smoke" if s.thick else "smoke_thin"), x,
                             sum(lane) / 2 + rng.uniform(-0.1, 0.1), z0 + 2.0 + rise + rng.uniform(-0.1, 0.1),
                             0.42, 0.5, rng.uniform(0.22, 0.3)))
            k += 1
    for _ in range(3):                                               # 계단참 위의 덩어리
        out.append(_puff(f"{s.name}_puff{k}", "smoke" if s.thick else "smoke_thin", xm + rng.uniform(-0.3, 0.3),
                         ym + rng.uniform(-0.8, 0.8), z0 + rng.uniform(1.5, 1.8), 0.45, 0.5, 0.26))
        k += 1
    return "\n    ".join(out)


PLUME_PUFFS = 7


def _plume(cfg: BuildingConfig, p: Plume) -> str:
    """창밖으로 새는 연기: 그 층 창 위쪽에서 나와 외벽을 따라 두 층쯤 올라가며 옅어진다. geom 이름은 {이름}_puff0.."""
    z0 = cfg.floor_z(p.floor) + cfg.floor_height - cfg.slab - 0.35      # 창 위쪽 (연기가 천장 밑에 깔려 있다)
    rng = _rng(p.name)
    out = []
    for k in range(PLUME_PUFFS):
        t = k / (PLUME_PUFFS - 1)
        r = (0.38 + 0.5 * t) * p.size
        mat = "plume" if k < 3 else "plume_thin"
        out.append(_puff(f"{p.name}_puff{k}", mat, p.x + rng.uniform(-0.25, 0.25) * (0.5 + t) + 0.5 * t,
                         -(0.25 + 0.55 * t) * p.size - 0.1, z0 + 0.25 + 4.6 * t ** 0.9, r, r * 0.8, r * 1.15))
    return "\n    ".join(out)


def _person(cfg: BuildingConfig, p: Person) -> str:
    z = cfg.floor_z(p.floor)
    qw, qz = math.cos(p.yaw / 2), math.sin(p.yaw / 2)
    n = p.name

    def cap(part, a, b, r, look, cls=""):
        c = f'class="{cls}" ' if cls else ""
        return (f'<geom name="{n}_{part}" {c}type="capsule" {look} '
                f'fromto="{a[0]} {a[1]} {a[2]} {b[0]} {b[1]} {b[2]}" size="{r}"/>')

    def ball(part, pos, r, look, cls="", scale=(1, 1, 1)):
        c = f'class="{cls}" ' if cls else ""
        return (f'<geom name="{n}_{part}" {c}type="ellipsoid" {look} pos="{pos[0]} {pos[1]} {pos[2]}" '
                f'size="{r * scale[0]:.3f} {r * scale[1]:.3f} {r * scale[2]:.3f}"/>')

    shirt = f'material="fabric" rgba="{p.shirt}"'
    pants = f'material="fabric" rgba="{PANTS}"'
    skin = f'material="skin" rgba="{SKIN}"'
    hair = f'material="matte" rgba="{HAIR}"'
    shoe = f'material="rubber" rgba="{SHOE}"'
    if p.lying:
        # 바닥에 누운 자세: 몸 길이 방향이 로컬 x (머리가 +x)
        parts = [
            cap("torso", (0, 0, 0.14), (0.5, 0, 0.14), 0.14, shirt),
            cap("shoulders", (0.5, -0.15, 0.14), (0.5, 0.15, 0.14), 0.085, shirt, "visual"),
            cap("neck", (0.6, 0, 0.13), (0.72, 0, 0.13), 0.05, skin, "visual"),
            ball("head", (0.83, 0, 0.13), 0.11, skin, scale=(1.1, 0.95, 1)),
            ball("hair", (0.86, 0, 0.14), 0.112, hair, "visual", scale=(0.95, 1, 1)),
            cap("leg_l", (0, 0.08, 0.09), (-0.8, 0.1, 0.09), 0.075, pants),
            cap("leg_r", (0, -0.08, 0.09), (-0.8, -0.1, 0.09), 0.075, pants),
            cap("shoe_l", (-0.86, 0.1, 0.07), (-0.86, 0.1, 0.2), 0.05, shoe, "visual"),
            cap("shoe_r", (-0.86, -0.1, 0.07), (-0.86, -0.1, 0.2), 0.05, shoe, "visual"),
            cap("arm_l", (0.48, 0.22, 0.07), (0.2, 0.3, 0.06), 0.05, shirt),
            cap("arm_r", (0.48, -0.22, 0.07), (0.2, -0.3, 0.06), 0.05, shirt),
            cap("hand_l", (0.2, 0.3, 0.055), (-0.02, 0.33, 0.05), 0.04, skin, "visual"),
            cap("hand_r", (0.2, -0.3, 0.055), (-0.02, -0.33, 0.05), 0.04, skin, "visual"),
        ]
    else:
        parts = [
            cap("torso", (0, 0, 0.95), (0, 0, 1.38), 0.15, shirt),
            cap("shoulders", (0, -0.16, 1.42), (0, 0.16, 1.42), 0.085, shirt, "visual"),
            cap("neck", (0, 0, 1.48), (0, 0, 1.58), 0.05, skin, "visual"),
            ball("head", (0, 0, 1.67), 0.11, skin, scale=(1, 0.95, 1.1)),
            ball("hair", (-0.015, 0, 1.695), 0.112, hair, "visual", scale=(1, 1, 0.95)),
            cap("leg_l", (0, 0.09, 0.08), (0, 0.09, 0.85), 0.075, pants),
            cap("leg_r", (0, -0.09, 0.08), (0, -0.09, 0.85), 0.075, pants),
            cap("shoe_l", (0, 0.09, 0.05), (0.13, 0.09, 0.05), 0.05, shoe, "visual"),
            cap("shoe_r", (0, -0.09, 0.05), (0.13, -0.09, 0.05), 0.05, shoe, "visual"),
            cap("arm_l", (0, 0.23, 1.4), (0, 0.26, 1.1), 0.05, shirt),
            cap("arm_r", (0, -0.23, 1.4), (0, -0.26, 1.1), 0.05, shirt),
            cap("hand_l", (0, 0.26, 1.1), (0.02, 0.27, 0.84), 0.04, skin, "visual"),
            cap("hand_r", (0, -0.26, 1.1), (0.02, -0.27, 0.84), 0.04, skin, "visual"),
        ]
    body = "\n      ".join(parts)
    return f"""<body name="{p.name}" pos="{p.x} {p.y} {z}" quat="{qw:.5f} 0 0 {qz:.5f}">
      <site name="{p.name}" pos="0 0 0.3" size="0.05" rgba="0 1 0 0"/>
      {body}
    </body>"""


# 걷는 사람의 관절 자리 (몸 기준, 발바닥 높이가 0). crowd.py 가 팔다리를 이 점을 축으로 흔든다
HIP = {"leg_l": (0.0, 0.09, 0.88), "leg_r": (0.0, -0.09, 0.88)}
SHOULDER = {"arm_l": (0.0, 0.23, 1.4), "arm_r": (0.0, -0.23, 1.4)}
LIMBS = {**HIP, **SHOULDER}


def limb_body(person: str, limb: str) -> str:
    return f"{person}:{limb}"


def person_bodies(model, name: str) -> list[int]:
    """그 사람을 이루는 body 번호들 (걷는 사람은 몸통과 팔다리가 따로다)."""
    ids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, n) for n in [name] + [limb_body(name, k) for k in LIMBS]]
    return [i for i in ids if i >= 0]


def _walker(cfg: BuildingConfig, p: Person) -> str:
    """걷는 사람: 서 있는 사람(_person)과 같은 모양이지만 몸통과 팔다리가 따로 움직이는 mocap body 다.

    mocap body 는 물리가 움직이지 않고 crowd.py 가 자세를 직접 정한다. 로봇과는 벽처럼 부딪친다.
    """
    z = cfg.floor_z(p.floor)
    qw, qz = math.cos(p.yaw / 2), math.sin(p.yaw / 2)
    c, s_ = math.cos(p.yaw), math.sin(p.yaw)
    n = p.name

    def cap(part, a, b, r, look, cls=""):
        k = f'class="{cls}" ' if cls else ""
        return (f'<geom name="{n}_{part}" {k}type="capsule" {look} '
                f'fromto="{a[0]} {a[1]} {a[2]} {b[0]} {b[1]} {b[2]}" size="{r}"/>')

    shirt = f'material="fabric" rgba="{p.shirt}"'
    pants = f'material="fabric" rgba="{PANTS}"'
    skin = f'material="skin" rgba="{SKIN}"'
    hair = f'material="matte" rgba="{HAIR}"'
    shoe = f'material="rubber" rgba="{SHOE}"'
    torso = [
        cap("torso", (0, 0, 0.95), (0, 0, 1.38), 0.15, shirt),
        cap("shoulders", (0, -0.16, 1.42), (0, 0.16, 1.42), 0.085, shirt, "visual"),
        cap("neck", (0, 0, 1.48), (0, 0, 1.58), 0.05, skin, "visual"),
        f'<geom name="{n}_head" type="ellipsoid" {skin} pos="0 0 1.67" size="0.110 0.105 0.121"/>',
        f'<geom name="{n}_hair" class="visual" type="ellipsoid" {hair} pos="-0.015 0 1.695" size="0.112 0.112 0.106"/>',
    ]
    limbs = {
        "leg_l": [cap("leg_l", (0, 0, -0.8), (0, 0, -0.03), 0.075, pants),
                  cap("shoe_l", (0, 0, -0.83), (0.13, 0, -0.83), 0.05, shoe, "visual")],
        "leg_r": [cap("leg_r", (0, 0, -0.8), (0, 0, -0.03), 0.075, pants),
                  cap("shoe_r", (0, 0, -0.83), (0.13, 0, -0.83), 0.05, shoe, "visual")],
        "arm_l": [cap("arm_l", (0, 0, 0), (0, 0.03, -0.3), 0.05, shirt),
                  cap("hand_l", (0, 0.03, -0.3), (0.02, 0.04, -0.56), 0.04, skin, "visual")],
        "arm_r": [cap("arm_r", (0, 0, 0), (0, -0.03, -0.3), 0.05, shirt),
                  cap("hand_r", (0, -0.03, -0.3), (0.02, -0.04, -0.56), 0.04, skin, "visual")],
    }
    quat = f'quat="{qw:.5f} 0 0 {qz:.5f}"'
    out = [f"""<body name="{n}" mocap="true" pos="{p.x} {p.y} {z}" {quat}>
      <site name="{n}" pos="0 0 0.3" size="0.05" rgba="0 1 0 0"/>
      {chr(10).join("      " + g for g in torso).strip()}
    </body>"""]
    for limb, geoms in limbs.items():
        ox, oy, oz = LIMBS[limb]
        out.append(f"""<body name="{limb_body(n, limb)}" mocap="true" pos="{p.x + c * ox - s_ * oy:.4f} {p.y + s_ * ox + c * oy:.4f} {z + oz:.4f}" {quat}>
      {chr(10).join("      " + g for g in geoms).strip()}
    </body>""")
    return "\n    ".join(out)


def hazards_xml(cfg: BuildingConfig, sc: Scenario) -> str:
    stairs = {f.name for f in sc.fires if f.stairs}
    chunks = [_fire(cfg, f) for f in sc.fires]
    chunks += [_stair_smoke(cfg, s) if s.fire in stairs else _smoke(cfg, s) for s in sc.smokes]
    chunks += [_plume(cfg, p) for p in sc.plumes]
    chunks += [_walker(cfg, p) if p.moving else _person(cfg, p) for p in sc.people]
    return "\n    ".join(chunks)


HIDDEN_Z = -60.0      # 꺼진 불꽃은 땅속 깊이 내려 둔다 (렌더러가 크기 변화는 못 따라오므로 위치로 숨긴다)
# 보통 불의 불꽃 갈래가 사라지는 세기 (flame_thresholds 참고)
FLAME_THRESHOLD = (0.3, 0.15, 0.0, 0.85, 0.75, 0.65, 0.55, 0.42)


class HazardAnimator:
    """불꽃을 일렁이게 하고 연기를 천천히 흘린다 (보이는 것만 바꾸며 물리에는 영향이 없다).

    렌더러는 도형의 크기 변화를 따라오지 못하므로 위치와 빛의 세기만 바꾼다.
    매 화면마다 update(시뮬레이션 시간) 을 부르면 된다. set_level(불 이름, 세기) 로 불을 줄이거나 끈다.
    불이 꺼지면 그 불의 연기 기둥이 사라지고, 계단의 연기(clears)는 통째로 걷힌다. 창밖으로 새는 연기는 그 층의
    불(계단의 불은 빼고)이 다 꺼지면 걷힌다.
    """

    def __init__(self, model, scenario: Scenario):
        self.model = model
        self.flames, self.lights, self.puffs, self.embers, self.plumes = [], [], [], [], []
        self.level = {f.name: 1.0 for f in scenario.fires}
        self.floor_fires: dict[int, list[str]] = {}
        gid_of = lambda name: mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, name)
        for f in scenario.fires:
            if not f.stairs:
                self.floor_fires.setdefault(f.floor, []).append(f.name)
            rng = _rng(f.name + "anim")
            for k, threshold in enumerate(flame_thresholds(f)):
                gid = gid_of(f"{f.name}_flame{k}")
                if gid >= 0:
                    self.flames.append((gid, model.geom_pos[gid].copy(), f.scale, rng.uniform(0, 6.28, 3),
                                        rng.uniform(7, 13, 3), f.name, threshold))
            lid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_LIGHT, f"{f.name}_light")
            if lid >= 0:
                self.lights.append((lid, float(model.light_intensity[lid]), rng.uniform(0, 6.28, 3), f.name))
            gid = gid_of(f"{f.name}_ember")
            if gid >= 0:
                self.embers.append((gid, model.geom_pos[gid].copy(), f.name))
        for s in scenario.smokes:
            rng = _rng(s.name + "anim")
            if s.clears:                              # 깔린 층도 불과 함께 걷힌다
                gid = gid_of(s.name)
                if gid >= 0:
                    self.puffs.append((gid, model.geom_pos[gid].copy(), np.zeros(2), np.zeros(2), s.fire))
            for k in range(MAX_PUFFS):
                gid = gid_of(f"{s.name}_puff{k}")
                if gid >= 0:
                    # 앞의 세 덩이는 불에서 피어오르는 기둥이라 불이 꺼지면 함께 사라진다
                    self.puffs.append((gid, model.geom_pos[gid].copy(), rng.uniform(0, 6.28, 2),
                                       rng.uniform(0.3, 0.8, 2), s.fire if (k < 3 or s.clears) else None))
        for p in scenario.plumes:
            rng = _rng(p.name + "anim")
            for k in range(PLUME_PUFFS):
                gid = gid_of(f"{p.name}_puff{k}")
                if gid >= 0:
                    self.plumes.append((gid, model.geom_pos[gid].copy(), rng.uniform(0, 6.28, 2),
                                        rng.uniform(0.4, 0.9, 2), p.floor, 0.1 + 0.1 * k))

    def set_level(self, fire: str, level: float):
        """불의 세기: 1 은 처음 그대로, 0 은 꺼짐."""
        if fire in self.level:
            self.level[fire] = float(np.clip(level, 0.0, 1.0))

    def floor_burning(self, floor: int) -> bool:
        """그 층에 아직 타는 불이 있는가 (계단의 불은 빼고)."""
        return any(self.level[n] > 0.0 for n in self.floor_fires.get(floor, ()))

    def update(self, t: float):
        m = self.model
        hidden = np.array([0.0, 0.0, HIDDEN_Z])
        for gid, base, s, ph, w, fire, threshold in self.flames:
            if self.level[fire] <= threshold:
                m.geom_pos[gid] = base + hidden
                continue
            wob = np.sin(w * t + ph)
            m.geom_pos[gid] = base + s * np.array([0.035 * wob[0], 0.035 * wob[1], 0.05 * abs(wob[2])])
        for lid, base, ph, fire in self.lights:
            flick = 0.5 * np.sin(11.0 * t + ph[0]) + 0.3 * np.sin(23.0 * t + ph[1]) + 0.2 * np.sin(5.0 * t + ph[2])
            m.light_intensity[lid] = base * self.level[fire] * (1.0 + 0.22 * flick)
        for gid, base, fire in self.embers:
            m.geom_pos[gid] = base if self.level[fire] > 0.0 else base + hidden
        for gid, base, ph, w, fire in self.puffs:
            if fire is not None and self.level.get(fire, 1.0) <= 0.0:
                m.geom_pos[gid] = base + hidden
                continue
            m.geom_pos[gid] = base + np.array([0.12 * np.sin(w[0] * t + ph[0]), 0.12 * np.sin(w[1] * t + ph[1]), 0.0])
        burning: dict[int, bool] = {}
        for gid, base, ph, w, floor, sway in self.plumes:
            if floor not in burning:
                burning[floor] = self.floor_burning(floor)
            if not burning[floor]:
                m.geom_pos[gid] = base + hidden
                continue
            m.geom_pos[gid] = base + np.array([sway * np.sin(w[0] * t + ph[0]), 0.4 * sway * np.sin(w[1] * t + ph[1]),
                                               0.5 * sway * np.sin(0.7 * w[0] * t + ph[1])])
