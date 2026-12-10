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
"""

# 불꽃은 스스로 빛나기만 하고 주변 빛은 반사하지 않아야 한다. 그러지 않으면 바로 옆에 둔 불빛 광원에
# 하얗게 타 버린다. 그래서 바탕색은 검정, 색은 발광 텍스처로 준다.
HAZARD_ASSETS = _SMOKE_ASSETS + """
    <texture type="2d" name="flame_outer" builtin="flat" rgb1="1.0 0.25 0.03" width="8" height="8"/>
    <texture type="2d" name="flame_mid" builtin="flat" rgb1="1.0 0.45 0.06" width="8" height="8"/>
    <texture type="2d" name="flame_inner" builtin="flat" rgb1="1.0 0.8 0.3" width="8" height="8"/>
    <material name="flame_outer" rgba="0 0 0 0.12" emission="0.45" roughness="1" metallic="0"><layer texture="flame_outer" role="emissive"/></material>
    <material name="flame_mid" rgba="0 0 0 0.2" emission="0.65" roughness="1" metallic="0"><layer texture="flame_mid" role="emissive"/></material>
    <material name="flame_inner" rgba="0 0 0 0.3" emission="0.95" roughness="1" metallic="0"><layer texture="flame_inner" role="emissive"/></material>
    <material name="ember" rgba="0 0 0 1" emission="0.35" roughness="1" metallic="0"><layer texture="flame_outer" role="emissive"/></material>
"""

# 고전 OpenGL 렌더러용: 발광 텍스처를 모르므로 색을 직접 준다.
HAZARD_ASSETS_CLASSIC = _SMOKE_ASSETS + """
    <material name="flame_outer" rgba="1.0 0.35 0.05 0.55" emission="1"/>
    <material name="flame_mid" rgba="1.0 0.55 0.1 0.7" emission="1"/>
    <material name="flame_inner" rgba="1.0 0.85 0.2 0.85" emission="1"/>
    <material name="ember" rgba="1.0 0.3 0.04 1" emission="1"/>
"""

FIRE_LIGHT_INTENSITY = 2500      # scale 1 인 불 하나가 내는 빛 (cd)
SKIN = "0.87 0.72 0.6 1"
PANTS = "0.13 0.14 0.2 1"
HAIR = "0.08 0.06 0.05 1"
SHOE = "0.1 0.1 0.11 1"


def _rng(name: str):
    return np.random.default_rng(zlib.crc32(name.encode()))


def _flame(name, mat, x, y, z, rx, rz):
    return (f'<geom name="{name}" class="visual" castshadow="false" type="ellipsoid" material="{mat}" '
            f'pos="{x:.3f} {y:.3f} {z:.3f}" size="{rx:.3f} {rx:.3f} {rz:.3f}"/>')


def _fire(cfg: BuildingConfig, f: Fire) -> str:
    """불: 겹친 불꽃 여러 갈래 + 숯 자국 + 주위를 물들이는 주황빛 광원.

    불꽃 geom 이름은 {이름}_flame0.. 이고 HazardAnimator 가 이들을 일렁이게 한다.
    """
    z, s, rng = cfg.floor_z(f.floor), f.scale, _rng(f.name)
    parts = [_flame(f"{f.name}_flame0", "flame_outer", 0, 0, 0.55 * s, 0.36 * s, 0.6 * s),
             _flame(f"{f.name}_flame1", "flame_mid", 0, 0, 0.42 * s, 0.25 * s, 0.45 * s),
             _flame(f"{f.name}_flame2", "flame_inner", 0, 0, 0.3 * s, 0.15 * s, 0.3 * s)]
    for k in range(3, 8):                       # 옆으로 번진 작은 불꽃
        ang, r = rng.uniform(0, 2 * np.pi), rng.uniform(0.22, 0.42) * s
        h = rng.uniform(0.18, 0.38) * s
        mat = "flame_outer" if k % 2 else "flame_mid"
        parts.append(_flame(f"{f.name}_flame{k}", mat, r * np.cos(ang), r * np.sin(ang), h * 0.9,
                            rng.uniform(0.1, 0.17) * s, h))
    body = "\n      ".join(parts)
    return f"""<body name="{f.name}" pos="{f.x} {f.y} {z}">
      <site name="{f.name}" pos="0 0 {0.4 * s:.3f}" size="0.05" rgba="1 0 0 0"/>
      {body}
      <geom name="{f.name}_ember" class="visual" castshadow="false" type="cylinder" material="ember" pos="0 0 0.012" size="{0.3 * s:.3f} 0.006"/>
      <geom name="{f.name}_base" class="visual" type="cylinder" material="char" pos="0 0 0.008" size="{0.62 * s:.3f} 0.004"/>
      <light name="{f.name}_light" type="point" pos="0 0 {0.7 * s:.3f}" diffuse="1.0 0.5 0.15" attenuation="1 0.1 0.08"
             range="9" intensity="{FIRE_LIGHT_INTENSITY * s * s:.0f}" bulbradius="{0.25 * s:.2f}" castshadow="false"/>
    </body>"""


def _smoke(cfg: BuildingConfig, s: Smoke) -> str:
    """연기: 불에서 피어오르는 기둥 + 천장 아래에 깔린 층. geom 이름은 {이름}, {이름}_puff0.. 이다."""
    z0 = cfg.floor_z(s.floor)
    zc = z0 + cfg.floor_height - cfg.slab
    r, rng = s.radius, _rng(s.name)
    out = [f'<geom name="{s.name}" class="visual" castshadow="false" type="ellipsoid" material="smoke" '
           f'pos="{s.x} {s.y} {zc - 0.4:.3f}" size="{r:.3f} {r * 0.8:.3f} 0.36"/>']
    k = 0
    for h, rr in ((1.25, 0.26), (1.65, 0.36), (2.0, 0.5)):          # 기둥
        out.append(f'<geom name="{s.name}_puff{k}" class="visual" castshadow="false" type="ellipsoid" material="smoke" '
                   f'pos="{s.x - 0.3 + rng.uniform(-0.1, 0.1):.3f} {s.y + 0.2 + rng.uniform(-0.1, 0.1):.3f} {z0 + h:.3f}" '
                   f'size="{rr:.3f} {rr:.3f} {rr * 1.2:.3f}"/>')
        k += 1
    for _ in range(6):                                                # 천장 아래로 퍼진 덩어리
        ang, d = rng.uniform(0, 2 * np.pi), rng.uniform(0.4, 1.0) * r
        pr = rng.uniform(0.35, 0.6) * r
        mat = "smoke" if rng.random() < 0.4 else "smoke_thin"
        out.append(f'<geom name="{s.name}_puff{k}" class="visual" castshadow="false" type="ellipsoid" material="{mat}" '
                   f'pos="{s.x + d * np.cos(ang):.3f} {s.y + d * 0.8 * np.sin(ang):.3f} {zc - rng.uniform(0.3, 0.6):.3f}" '
                   f'size="{pr:.3f} {pr * rng.uniform(0.7, 1.0):.3f} {rng.uniform(0.22, 0.34):.3f}"/>')
        k += 1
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


def hazards_xml(cfg: BuildingConfig, sc: Scenario) -> str:
    chunks = [_fire(cfg, f) for f in sc.fires]
    chunks += [_smoke(cfg, s) for s in sc.smokes]
    chunks += [_person(cfg, p) for p in sc.people]
    return "\n    ".join(chunks)


HIDDEN_Z = -60.0      # 꺼진 불꽃은 땅속 깊이 내려 둔다 (렌더러가 크기 변화는 못 따라오므로 위치로 숨긴다)
# 불의 세기(level, 1 → 0)가 이 값 아래로 내려가면 그 불꽃 갈래를 숨긴다. 옆으로 번진 작은 불꽃(3~7)이 먼저
# 사라지고, 큰 바깥 불꽃(0), 가운데(1), 속불꽃(2) 순서로 꺼진다.
FLAME_THRESHOLD = (0.3, 0.15, 0.0, 0.85, 0.75, 0.65, 0.55, 0.42)


class HazardAnimator:
    """불꽃을 일렁이게 하고 연기를 천천히 흘린다 (보이는 것만 바꾸며 물리에는 영향이 없다).

    렌더러는 도형의 크기 변화를 따라오지 못하므로 위치와 빛의 세기만 바꾼다.
    매 화면마다 update(시뮬레이션 시간) 을 부르면 된다. set_level(불 이름, 세기) 로 불을 줄이거나 끈다.
    """

    def __init__(self, model, scenario: Scenario):
        self.model = model
        self.flames, self.lights, self.puffs, self.embers = [], [], [], []
        self.level = {f.name: 1.0 for f in scenario.fires}
        for f in scenario.fires:
            rng = _rng(f.name + "anim")
            for k in range(8):
                gid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, f"{f.name}_flame{k}")
                if gid >= 0:
                    self.flames.append((gid, model.geom_pos[gid].copy(), f.scale, rng.uniform(0, 6.28, 3),
                                        rng.uniform(7, 13, 3), f.name, FLAME_THRESHOLD[k]))
            lid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_LIGHT, f"{f.name}_light")
            if lid >= 0:
                self.lights.append((lid, float(model.light_intensity[lid]), rng.uniform(0, 6.28, 3), f.name))
            gid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, f"{f.name}_ember")
            if gid >= 0:
                self.embers.append((gid, model.geom_pos[gid].copy(), f.name))
        for s in scenario.smokes:
            rng = _rng(s.name + "anim")
            fire = s.name.replace("smoke", "fire")
            for k in range(9):
                gid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, f"{s.name}_puff{k}")
                if gid >= 0:
                    # 앞의 세 덩이는 불에서 피어오르는 기둥이라 불이 꺼지면 함께 사라진다
                    self.puffs.append((gid, model.geom_pos[gid].copy(), rng.uniform(0, 6.28, 2),
                                       rng.uniform(0.3, 0.8, 2), fire if k < 3 else None))

    def set_level(self, fire: str, level: float):
        """불의 세기: 1 은 처음 그대로, 0 은 꺼짐."""
        if fire in self.level:
            self.level[fire] = float(np.clip(level, 0.0, 1.0))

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
