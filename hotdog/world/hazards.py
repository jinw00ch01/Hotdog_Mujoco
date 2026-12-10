"""불 · 연기 · 사람 (시각적 대역).

MuJoCo 는 불과 연기를 시뮬레이션하지 못하므로 반투명 geom 으로만 나타낸다.
불의 세기(HP)와 물줄기에 의한 소화는 이후 단계에서 규칙으로 처리한다.
"""

from __future__ import annotations

from dataclasses import dataclass, field

from .building import BuildingConfig


@dataclass
class Fire:
    name: str
    floor: int
    x: float
    y: float
    scale: float = 1.0
    hp: float = 100.0


@dataclass
class Smoke:
    name: str
    floor: int
    x: float
    y: float
    radius: float = 1.5


@dataclass
class Person:
    name: str
    floor: int
    x: float
    y: float
    yaw: float = 0.0
    lying: bool = False
    shirt: str = "0.15 0.35 0.75 1"


@dataclass
class Scenario:
    fires: list[Fire] = field(default_factory=list)
    smokes: list[Smoke] = field(default_factory=list)
    people: list[Person] = field(default_factory=list)


def default_scenario(cfg: BuildingConfig | None = None) -> Scenario:
    """기본 화재 시나리오. 좌표는 방 안 (u, v) 로 적는다 (layout.py 참고)."""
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

    fire(1, "S3", 4.2, 4.5, 0.9)
    fire(1, "S2", 2.8, 3.9, 0.7, smoke=1.3)
    person(1, "S1", 2.8, 2.2, yaw=1.0)
    person(1, "N3", 2.8, 2.8, yaw=0.4, lying=True, shirt="0.8 0.65 0.15 1")

    fire(2, "N1", 2.8, 4.9, 1.0, smoke=2.0)
    fire(2, "S2", 2.8, 3.4, 0.8)
    sc.fires.append(Fire("fire_2f_lobby", 2, lx + 5.5, ly + 6.3, scale=0.9))
    sc.smokes.append(Smoke("smoke_2f_lobby", 2, lx + 5.0, ly + 6.0, 2.0))
    person(2, "S1", 2.8, 2.9, yaw=1.2, lying=True, shirt="0.75 0.2 0.2 1")
    person(2, "N3", 2.6, 1.9, yaw=-0.8)

    fire(3, "S3", 4.7, 4.0, 1.1, smoke=2.0)
    fire(3, "N2", 3.4, 2.6, 0.8)
    sc.fires.append(Fire("fire_3f_lobby", 3, lx + 5.0, ly + 3.4, scale=1.4))
    sc.smokes.append(Smoke("smoke_3f_lobby", 3, lx + 4.0, ly + 4.0, 2.8))
    sc.fires.append(Fire("fire_3f_corridor", 3, 8.4, cfg.size_y / 2, scale=0.6))
    sc.smokes.append(Smoke("smoke_3f_corridor", 3, 8.0, cfg.size_y / 2, 2.2))
    person(3, "S1", 2.8, 2.9, yaw=0.3, lying=True, shirt="0.2 0.6 0.3 1")
    person(3, "N3", 1.6, 2.4, yaw=-0.5, shirt="0.55 0.3 0.65 1")
    sc.people.append(Person("person_3f_lobby", 3, lx + 1.6, ly + 8.2, 0.9, True, "0.9 0.9 0.9 1"))
    return sc


HAZARD_ASSETS = """
    <material name="flame_outer" rgba="1.0 0.35 0.05 0.55" emission="1"/>
    <material name="flame_inner" rgba="1.0 0.85 0.2 0.85" emission="1"/>
    <material name="smoke" rgba="0.25 0.25 0.27 0.28"/>
    <material name="skin" rgba="0.87 0.72 0.6 1"/>
    <material name="pants" rgba="0.15 0.15 0.2 1"/>
"""


def _fire(cfg: BuildingConfig, f: Fire) -> str:
    z, s = cfg.floor_z(f.floor), f.scale
    return f"""<body name="{f.name}" pos="{f.x} {f.y} {z}">
      <site name="{f.name}" pos="0 0 {0.4 * s:.3f}" size="0.05" rgba="1 0 0 0"/>
      <geom name="{f.name}_outer" class="visual" type="ellipsoid" material="flame_outer" pos="0 0 {0.55 * s:.3f}" size="{0.38 * s:.3f} {0.38 * s:.3f} {0.6 * s:.3f}"/>
      <geom name="{f.name}_inner" class="visual" type="ellipsoid" material="flame_inner" pos="0 0 {0.38 * s:.3f}" size="{0.22 * s:.3f} {0.22 * s:.3f} {0.4 * s:.3f}"/>
      <geom name="{f.name}_base" class="visual" type="cylinder" rgba="0.08 0.07 0.06 1" pos="0 0 0.01" size="{0.45 * s:.3f} 0.01"/>
    </body>"""


def _smoke(cfg: BuildingConfig, s: Smoke) -> str:
    z = cfg.floor_z(s.floor) + cfg.floor_height - cfg.slab - 0.45
    r = s.radius
    return (f'<geom name="{s.name}" class="visual" type="ellipsoid" material="smoke" '
            f'pos="{s.x} {s.y} {z:.3f}" size="{r:.3f} {r * 0.8:.3f} 0.42"/>')


def _person(cfg: BuildingConfig, p: Person) -> str:
    import math
    z = cfg.floor_z(p.floor)
    qw, qz = math.cos(p.yaw / 2), math.sin(p.yaw / 2)
    if p.lying:
        # 바닥에 누운 자세: 몸 길이 방향이 로컬 x
        parts = f"""<geom name="{p.name}_torso" type="capsule" rgba="{p.shirt}" fromto="0 0 0.14 0.55 0 0.14" size="0.14"/>
      <geom name="{p.name}_head" type="sphere" material="skin" pos="0.82 0 0.13" size="0.11"/>
      <geom name="{p.name}_leg_l" type="capsule" material="pants" fromto="0 0.08 0.09 -0.8 0.1 0.09" size="0.075"/>
      <geom name="{p.name}_leg_r" type="capsule" material="pants" fromto="0 -0.08 0.09 -0.8 -0.1 0.09" size="0.075"/>
      <geom name="{p.name}_arm_l" type="capsule" material="skin" fromto="0.5 0.2 0.06 0.05 0.3 0.06" size="0.045"/>
      <geom name="{p.name}_arm_r" type="capsule" material="skin" fromto="0.5 -0.2 0.06 0.05 -0.3 0.06" size="0.045"/>"""
    else:
        parts = f"""<geom name="{p.name}_torso" type="capsule" rgba="{p.shirt}" fromto="0 0 0.95 0 0 1.4" size="0.15"/>
      <geom name="{p.name}_head" type="sphere" material="skin" pos="0 0 1.66" size="0.11"/>
      <geom name="{p.name}_leg_l" type="capsule" material="pants" fromto="0 0.09 0.08 0 0.09 0.85" size="0.075"/>
      <geom name="{p.name}_leg_r" type="capsule" material="pants" fromto="0 -0.09 0.08 0 -0.09 0.85" size="0.075"/>
      <geom name="{p.name}_arm_l" type="capsule" material="skin" fromto="0 0.22 1.38 0 0.26 0.85" size="0.045"/>
      <geom name="{p.name}_arm_r" type="capsule" material="skin" fromto="0 -0.22 1.38 0 -0.26 0.85" size="0.045"/>"""
    return f"""<body name="{p.name}" pos="{p.x} {p.y} {z}" quat="{qw:.5f} 0 0 {qz:.5f}">
      <site name="{p.name}" pos="0 0 0.3" size="0.05" rgba="0 1 0 0"/>
      {parts}
    </body>"""


def hazards_xml(cfg: BuildingConfig, sc: Scenario) -> str:
    chunks = [_fire(cfg, f) for f in sc.fires]
    chunks += [_smoke(cfg, s) for s in sc.smokes]
    chunks += [_person(cfg, p) for p in sc.people]
    return "\n    ".join(chunks)
