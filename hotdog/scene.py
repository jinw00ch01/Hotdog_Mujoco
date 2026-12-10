"""건물 + 화재 시나리오 + 로봇을 하나의 MuJoCo 모델로 합친다."""

from __future__ import annotations

import math
from dataclasses import dataclass

import mujoco

from .robot.go2 import Go2, go2_spec
from .world.building import BuildingConfig, building_xml
from .world.hazards import HAZARD_ASSETS, Scenario, default_scenario, hazards_xml
from .world.layout import default_props
from .world.props import PROP_ASSETS, Prop, props_xml, street_xml


ROBOT_PREFIX = "go2/"     # 로봇 쪽 이름은 모두 go2/base, go2/front_cam 처럼 붙는다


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
    return {
        "entrance": Spawn(ex, -1.5, 1, math.pi / 2),       # 건물 밖 출입구 앞
        "lobby": Spawn(ex, 2.0, 1, math.pi / 2),
        "stairs": Spawn(stair_x, stair_y, 1, 0.0),          # 1층 계단 앞
        "2f": Spawn(stair_x, stair_y, 2, math.pi),
        "3f": Spawn(stair_x, sum(cfg.lane_b) / 2, 3, math.pi),
    }


@dataclass
class Scene:
    model: mujoco.MjModel
    data: mujoco.MjData
    robot: Go2
    cfg: BuildingConfig
    scenario: Scenario

    def reset(self, spawn: Spawn | str = "entrance"):
        if isinstance(spawn, str):
            spawn = spawn_points(self.cfg)[spawn]
        mujoco.mj_resetData(self.model, self.data)
        self.robot.reset(self.data, (spawn.x, spawn.y), self.cfg.floor_z(spawn.floor), spawn.yaw)


def make_scene(cfg: BuildingConfig | None = None, scenario: Scenario | None = None,
               hazards: bool = True, spawn: Spawn | str = "entrance",
               props: list[Prop] | None = None) -> Scene:
    """props=None 이면 기본 가구 배치, [] 이면 빈 건물."""
    cfg = cfg or BuildingConfig()
    scenario = scenario if scenario is not None else (default_scenario(cfg) if hazards else Scenario())
    props = default_props(cfg) if props is None else props
    world = "\n    ".join([street_xml(cfg), props_xml(cfg, props), hazards_xml(cfg, scenario)])
    xml = building_xml(cfg, extra_worldbody=world, extra_asset=HAZARD_ASSETS + PROP_ASSETS)
    spec = mujoco.MjSpec.from_string(xml)
    spec.attach(go2_spec(), frame=spec.worldbody.add_frame(), prefix=ROBOT_PREFIX)
    model = spec.compile()
    data = mujoco.MjData(model)
    scene = Scene(model, data, Go2(model, ROBOT_PREFIX), cfg, scenario)
    scene.reset(spawn)
    return scene


SHELL_GEOMS = ("wall_west", "wall_east", "wall_north", "stairwell_wall")


def set_cutaway(model: mujoco.MjModel, alpha: float = 0.08, names=SHELL_GEOMS):
    """외벽을 반투명하게 만들어 안을 들여다본다 (충돌은 그대로)."""
    for name in names:
        gid = model.geom(name).id
        model.geom_matid[gid] = -1
        model.geom_rgba[gid] = [0.8, 0.78, 0.74, alpha]
