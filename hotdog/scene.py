"""건물 + 화재 시나리오 + 로봇을 하나의 MuJoCo 모델로 합친다."""

from __future__ import annotations

import math
from dataclasses import dataclass, field, replace

import mujoco
import numpy as np

from .robot.go2 import Go2, go2_spec
from .robot.x2 import Drone, x2_spec
from .sensors.chase_camera import CHASE_BODY_XML, ChaseCamera
from .world.building import BuildingConfig, building_xml
from .world.crowd import Crowd
from .world.hazards import (HAZARD_ASSETS, HAZARD_ASSETS_CLASSIC, Scenario, default_scenario, hazards_xml,
                            random_scenario)
from .world.interior import interior_xml
from .world.layout import default_props
from .world.props import Prop, prop_assets, props_xml, street_xml


ROBOT_PREFIX = "go2/"     # 로봇 쪽 이름은 모두 go2/base, go2/body_cam 처럼 붙는다
DRONE_PREFIX = "drone/"   # 정찰 드론 쪽 이름은 drone/x2, drone/front_cam 처럼 붙는다
# 로봇이 여러 대일 때: 첫 대는 한 대일 때와 이름이 같고, 둘째부터는 go2b/..., chase_cam2, r2_water0 처럼 따로 붙는다
ROBOT_PREFIXES = (ROBOT_PREFIX, "go2b/")
ROBOT_NAMES = ("Hotdog1", "Hotdog2")
ROBOT_GAP = 1.6           # 출입구 앞에 나란히 설 때 로봇 사이의 거리 (m)


def chase_name(index: int) -> str:
    return "chase_cam" if index == 0 else f"chase_cam{index + 1}"


def water_tag(index: int) -> str:
    """index 번 로봇의 물 알갱이 도형 이름 앞에 붙는 말."""
    return "" if index == 0 else f"r{index + 1}_"


def home_spawn(cfg: BuildingConfig, index: int = 0) -> "Spawn":
    """index 번 로봇이 임무를 시작하고 돌아오는 자리: 출입구 앞에 동쪽으로 나란히."""
    return Spawn(sum(cfg.entrance) / 2 + ROBOT_GAP * index, -1.5, 1, math.pi / 2)


def drone_pad(cfg: BuildingConfig) -> tuple[float, float]:
    """정찰 드론이 뜨고 내리는 자리: 출입구 앞 도로 위 (소방차 동쪽)."""
    return sum(cfg.entrance) / 2 + 2.0, -6.0


@dataclass
class Spawn:
    x: float
    y: float
    floor: int = 1
    yaw: float = 0.0


def spawn_points(cfg: BuildingConfig) -> dict[str, Spawn]:
    """뷰어에서 고를 수 있는 시작 위치."""
    ex = sum(cfg.entrance) / 2
    stair_y = sum(cfg.lane_a) / 2
    stair_x = cfg.stair_x0 - 0.9
    out = {
        "entrance": Spawn(ex, -1.5, 1, math.pi / 2),       # 건물 밖 출입구 앞
        "lobby": Spawn(ex, 2.0, 1, math.pi / 2),
        "stairs": Spawn(stair_x, stair_y, 1, 0.0),          # 1층 계단 앞 (올라가는 쪽을 봄)
    }
    for floor in range(2, cfg.floors + 1):                  # 2f, 3f, ...: 계단을 막 올라온 자리 (계단을 등짐)
        out[f"{floor}f"] = Spawn(stair_x, sum(cfg.lane_b) / 2, floor, math.pi)
    out["roof"] = Spawn(stair_x - 0.3, sum(cfg.lane_b) / 2, cfg.roof_level, math.pi)   # 옥탑 문을 나온 자리
    return out


def floor_spawn(cfg: BuildingConfig, floor: int) -> str:
    """그 층의 대표 시작 위치 이름 (1층은 로비)."""
    if floor > cfg.floors:
        return "roof"
    return "lobby" if floor <= 1 else f"{floor}f"


@dataclass
class Scene:
    """장면 하나. 로봇이 여러 대면 robot · chase · index 는 그 가운데 한 대의 것이다 (기본은 첫 대).

    감지기, 물대포, 보행 제어기, 임무 실행기는 scene.robot 한 대만 다룬다. 다른 로봇의 것을 만들 때는 view(i) 로 그
    로봇을 가리키는 장면을 넘긴다. model · data 는 같은 것을 함께 쓴다.
    """
    model: mujoco.MjModel
    data: mujoco.MjData
    robot: Go2
    cfg: BuildingConfig
    scenario: Scenario
    chase: ChaseCamera | None = None      # 로봇을 따라가는 추적 카메라 (카메라 이름 "chase_cam")
    drone: Drone | None = None            # 정찰 드론 (make_scene 의 drone=False 면 없다)
    robots: list[Go2] = field(default_factory=list)            # 모든 로봇 (robots[0] 은 한 대일 때의 robot)
    chases: list[ChaseCamera] = field(default_factory=list)    # 로봇마다의 추적 카메라
    index: int = 0                        # 이 장면이 가리키는 로봇의 번호
    crowd: Crowd | None = None            # 움직이는 사람들 (없는 시나리오면 None)

    def __post_init__(self):
        if not self.robots:
            self.robots = [self.robot]
        if not self.chases and self.chase is not None:
            self.chases = [self.chase]

    @property
    def name(self) -> str:
        """가리키는 로봇의 이름 (Hotdog1, Hotdog2)."""
        return ROBOT_NAMES[self.index]

    @property
    def water_tag(self) -> str:
        return water_tag(self.index)

    def step(self):
        """물리 스텝 하나. 움직이는 사람이 있으면 그 전에 사람들을 움직인다 (mj_step 대신 이것을 부른다)."""
        if self.crowd is not None:
            self.crowd.update(self.data)
        mujoco.mj_step(self.model, self.data)

    def view(self, index: int) -> "Scene":
        """index 번 로봇을 가리키는 장면 (model · data 는 같은 것)."""
        if index == self.index:
            return self
        return replace(self, robot=self.robots[index], chase=self.chases[index] if self.chases else None, index=index)

    def reset(self, spawn: Spawn | str = "entrance"):
        """처음 상태로. 첫 로봇은 spawn 에, 나머지 로봇은 출입구 앞 제자리에 놓는다."""
        if isinstance(spawn, str):
            spawn = spawn_points(self.cfg)[spawn]
        mujoco.mj_resetData(self.model, self.data)
        for i, robot in enumerate(self.robots):
            s = spawn if i == 0 else home_spawn(self.cfg, i)
            robot.reset(self.data, (s.x, s.y), self.cfg.floor_z(s.floor), s.yaw)
        if self.drone is not None:              # 드론은 늘 이착륙장에서 건물(북쪽)을 보고 시작한다
            self.drone.reset(self.data, (*drone_pad(self.cfg), DRONE_REST_Z), math.pi / 2)
            mujoco.mj_forward(self.model, self.data)
        for chase in self.chases:
            chase.reset(self.data)
        if self.crowd is not None:
            self.crowd.reset(self.data)

    def place(self, spawn: Spawn | str):
        """가리키는 로봇 한 대만 spawn 으로 옮긴다 (다른 로봇과 드론, 시간은 그대로)."""
        if isinstance(spawn, str):
            spawn = spawn_points(self.cfg)[spawn]
        self.robot.reset(self.data, (spawn.x, spawn.y), self.cfg.floor_z(spawn.floor), spawn.yaw)
        if self.chase is not None:
            self.chase.reset(self.data)


def make_scene(cfg: BuildingConfig | None = None, scenario: Scenario | str | None = None,
               hazards: bool = True, spawn: Spawn | str = "entrance",
               props: list[Prop] | None = None, classic: bool = False,
               lamp_shadows: bool = True, lidar_markers: int = 0, water_drops: int = 0,
               seed: int | None = None, drone: bool = True, robots: int = 1, movers: bool = True) -> Scene:
    """props=None 이면 기본 가구 배치, [] 이면 빈 건물.

    scenario: 화재 시나리오. None 이면 2~3개 층에 무작위로 불을 낸다 (random_scenario. seed 가 같으면 같은 시나리오,
              seed 도 None 이면 매번 다르고 고른 seed 는 scene.scenario.seed 에 적힌다). "all" 이면 모든 층에 불이
              두세 곳씩 있는 예전 시나리오(default_scenario).

    classic: 고전 OpenGL 렌더러(mujoco.viewer, mujoco.Renderer)로 볼 때 켠다 (불꽃 재질이 다르다).
    lamp_shadows: 천장등이 그림자를 만들지. 끄면 렌더가 빨라진다.
    lidar_markers: 라이다 점을 그릴 작은 공의 개수 (set_markers 로 옮긴다).
    water_drops: 물대포의 물 구슬을 그릴 공의 개수 (WaterPool 이 옮긴다). 0 이면 물은 계산만 되고 보이지 않는다.
    drone: 정찰 드론(Skydio X2)을 출입구 앞 이착륙장에 둔다. 제어기를 돌리지 않으면 그 자리에 앉아 있다.
    robots: Go2 의 수 (1 또는 2). 둘째(Hotdog2)는 출입구 앞에서 첫 대의 동쪽 옆에 선다. scene.robot 은 첫 대이고,
            둘째를 다루려면 scene.view(1) 을 쓴다. 한 대일 때의 장면은 이 인자가 생기기 전과 똑같다.
    movers: 무작위 시나리오에 움직이는 사람(돌아다니는 사람, 대피하는 사람, 옥상의 사람)도 둔다. 끄면 불과 제자리
            사람만 있는 9단계까지의 시나리오다 (불과 제자리 사람은 켜든 끄든 같다).
    """
    if not 1 <= robots <= len(ROBOT_PREFIXES):
        raise ValueError(f"로봇은 1 ~ {len(ROBOT_PREFIXES)} 대까지입니다")
    cfg = cfg or BuildingConfig()
    if not hazards:
        scenario = Scenario()
    elif scenario is None:
        scenario = random_scenario(cfg, seed, movers=movers)
    elif isinstance(scenario, str):
        if scenario != "all":
            raise ValueError(f"모르는 시나리오: {scenario}")
        scenario = default_scenario(cfg)
    props = default_props(cfg) if props is None else props
    markers = "\n    ".join(
        f'<geom name="marker{k}" class="visual" castshadow="false" type="sphere" size="0.035" '
        f'pos="0 0 {MARKER_PARK_Z}" material="marker"/>' for k in range(lidar_markers))
    world = "\n    ".join([interior_xml(cfg, lamp_shadows=lamp_shadows), street_xml(cfg), props_xml(cfg, props),
                            hazards_xml(cfg, scenario), markers, water_xml(water_drops),
                            CHASE_BODY_XML.format(name=chase_name(0), fovy=50), drone_pad_xml(cfg) if drone else ""]
                           + [water_xml(water_drops, water_tag(i)) for i in range(1, robots)]
                           + [CHASE_BODY_XML.format(name=chase_name(i), fovy=50) for i in range(1, robots)])
    assets = (HAZARD_ASSETS_CLASSIC if classic else HAZARD_ASSETS) + prop_assets(props) + MARKER_ASSET + WATER_ASSET
    xml = building_xml(cfg, extra_worldbody=world, extra_asset=assets)
    spec = mujoco.MjSpec.from_string(xml)
    spec.attach(go2_spec(), frame=spec.worldbody.add_frame(), prefix=ROBOT_PREFIX)
    if drone:                                   # Go2 뒤에 붙인다: Go2 의 관절 · 구동기 번호가 드론이 없을 때와 같다
        px, py = drone_pad(cfg)
        spec.attach(x2_spec(), frame=spec.worldbody.add_frame(pos=[px, py, DRONE_REST_Z - 0.1]), prefix=DRONE_PREFIX)
    for i in range(1, robots):                  # 맨 뒤에 붙인다: 첫 로봇과 드론의 번호가 한 대일 때와 같다
        spec.attach(go2_spec(), frame=spec.worldbody.add_frame(), prefix=ROBOT_PREFIXES[i])
    model = spec.compile()
    data = mujoco.MjData(model)
    team = [Go2(model, ROBOT_PREFIXES[i]) for i in range(robots)]
    chases = [ChaseCamera(model, r.base_body, chase_name(i)) for i, r in enumerate(team)]
    scene = Scene(model, data, team[0], cfg, scenario, chases[0], Drone(model, DRONE_PREFIX) if drone else None,
                  team, chases)
    scene.reset(spawn)
    if any(p.moving for p in scenario.people):
        scene.crowd = Crowd(model, data, cfg, scenario, team)
    return scene


DRONE_REST_Z = 0.005       # 이착륙장에 앉아 있을 때 드론 몸통 원점의 높이 (m). 충돌 상자의 밑면이 원점 높이다


def drone_pad_xml(cfg: BuildingConfig) -> str:
    """도로 위의 드론 이착륙 표시 (얇은 판. 충돌하지 않는다)."""
    x, y = drone_pad(cfg)
    return (f'<geom name="drone_pad" class="visual" type="cylinder" material="roof_pad" pos="{x} {y} 0.009" size="0.7 0.001"/>\n    '
            f'<geom name="drone_pad_ring" class="visual" type="cylinder" material="marking" pos="{x} {y} 0.008" size="0.8 0.001"/>')


MARKER_PARK_Z = -5.0       # 쓰지 않는 표시용 공은 땅속에 둔다
MARKER_ASSET = """
    <texture type="2d" name="marker" builtin="flat" rgb1="0.1 1.0 1.0" width="8" height="8"/>
    <material name="marker" rgba="0.1 1 1 1" emission="0.5" roughness="1" metallic="0"><layer texture="marker" role="emissive"/></material>
"""


def set_markers(model: mujoco.MjModel, points) -> None:
    """표시용 공(marker0, marker1, ...)을 points 위치로 옮긴다. 남는 공은 땅속으로 보낸다.

    Filament 장면에는 고전 뷰어의 user_scn 같은 덧그리기 통로가 없어서 모델 안에 미리 넣어 둔 공을 쓴다
    (make_scene 의 lidar_markers). 공은 이어진 번호로 만들어지므로 첫 번째 것부터 차례로 채운다.
    """
    first = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "marker0")
    if first < 0:
        return
    n = 1
    while first + n < model.ngeom and model.geom(first + n).name == f"marker{n}":
        n += 1
    pos = model.geom_pos[first:first + n]
    pos[:] = (0.0, 0.0, MARKER_PARK_Z)
    k = min(n, len(points))
    if k:
        pos[:k] = np.asarray(points)[:k]


WATER_ASSET = """
    <texture type="2d" name="water" builtin="flat" rgb1="0.12 0.42 1.0" width="8" height="8"/>
    <material name="water" rgba="0.3 0.6 1 0.9" emission="0.3" roughness="0.2" metallic="0"><layer texture="water" role="emissive"/></material>
    <material name="steam" rgba="0.93 0.94 0.96 0.3" roughness="1" metallic="0"/>
"""
# 물 알갱이 종류마다의 이름과 공 반지름 (m), 전체 개수(water_drops)에 대한 비율
WATER_KINDS = (("water", 0.02, 1.0), ("splash", 0.011, 1.0), ("steam", 0.065, 0.34))


def water_xml(count: int, tag: str = "") -> str:
    """물 구슬 · 튄 물방울 · 김을 그릴 공들. 쓰지 않는 것은 땅속에 둔다. tag: 로봇마다 따로 두려고 이름 앞에 붙이는 말."""
    out = []
    for name, size, share in WATER_KINDS:
        material = "steam" if name == "steam" else "water"
        out += [f'<geom name="{tag}{name}{k}" class="visual" castshadow="false" type="sphere" size="{size}" '
                f'pos="0 0 {MARKER_PARK_Z}" material="{material}"/>' for k in range(int(count * share))]
    return "\n    ".join(out)


def all_water_geoms(model: mujoco.MjModel) -> np.ndarray:
    """모든 로봇의 물 알갱이 도형 번호 (카메라 감지기가 물을 가리고 찍을 때 쓴다)."""
    pools = [WaterPool(model, water_tag(i)).geoms for i in range(len(ROBOT_PREFIXES))]
    return np.concatenate(pools).astype(int)


class WaterPool:
    """모델 안에 미리 넣어 둔 공들을 물 알갱이 위치로 옮긴다 (make_scene 의 water_drops).

    라이다 점 표시와 같은 방식이다. Filament 장면에는 덧그리기 통로가 없어서 모델의 도형을 쓴다.
    """

    def __init__(self, model: mujoco.MjModel, tag: str = ""):
        self.model = model
        self.ranges = []                 # 종류(0 구슬, 1 튄 물방울, 2 김)마다 (첫 geom 번호, 개수)
        for name, _, _ in WATER_KINDS:
            first = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, f"{tag}{name}0")
            n = 0
            while first >= 0 and first + n < model.ngeom and model.geom(first + n).name == f"{tag}{name}{n}":
                n += 1
            self.ranges.append((first, n))
        self.geoms = np.concatenate([np.arange(first, first + n) for first, n in self.ranges if n] or
                                    [np.zeros(0, dtype=int)]).astype(int)

    def show(self, xyz: np.ndarray, kind: np.ndarray) -> None:
        for k, (first, n) in enumerate(self.ranges):
            if not n:
                continue
            pos = self.model.geom_pos[first:first + n]
            pos[:] = (0.0, 0.0, MARKER_PARK_Z)
            pts = xyz[kind == k][:n]
            pos[:len(pts)] = pts

    def clear(self) -> None:
        self.show(np.zeros((0, 3)), np.zeros(0, dtype=int))


def sync_world_geoms(model: mujoco.MjModel, data: mujoco.MjData) -> None:
    """움직이지 않는 물체에 붙은 도형의 세계 좌표를 model.geom_pos 로부터 다시 계산한다.

    불꽃 일렁임과 라이다 점 표시는 실행 중에 model.geom_pos 를 바꾼다. 그런데 잠자기 옵션(sleep)을 켜면
    MuJoCo 가 움직이지 않는 물체의 도형 위치를 다시 계산하지 않아 바꾼 것이 화면에 나오지 않는다.
    그래서 그리기 전에 고정 물체(world 와 거기에 용접된 body)의 도형만 직접 계산해 넣는다.
    """
    ids = np.flatnonzero(model.body_weldid[model.geom_bodyid] == 0)
    body = model.geom_bodyid[ids]
    rot = data.xmat[body].reshape(-1, 3, 3)
    data.geom_xpos[ids] = data.xpos[body] + np.einsum("nij,nj->ni", rot, model.geom_pos[ids])


SHELL_GEOMS = ("wall_west", "wall_east", "wall_north", "stairwell_wall", "lining_west", "lining_east",
               "lining_north", "parapet_w", "parapet_e", "parapet_n", "penthouse_west", "penthouse_door_head",
               "penthouse_east", "penthouse_north", "penthouse_roof", "penthouse_lining_e", "penthouse_lining_n")


def set_cutaway(model: mujoco.MjModel, alpha: float = 0.08, names=SHELL_GEOMS):
    """외벽을 반투명하게 만들어 안을 들여다본다 (충돌은 그대로)."""
    for name in names:
        gid = model.geom(name).id
        model.geom_matid[gid] = -1
        model.geom_rgba[gid] = [0.8, 0.78, 0.74, alpha]
