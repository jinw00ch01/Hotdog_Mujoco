"""학습용 MuJoCo 모델: 건물 장면과 같은 Hotdog(Go2 + 물대포)을 지형 위에 둔다.

건물 장면(hotdog/scene.py)과 다른 점은 속도를 위한 것뿐이다.
- 눈에 보이기만 하는 메시는 뺀다 (질량은 body 의 inertial 에 있어 동역학은 그대로다).
- 다리 구동기를 위치 제어(PD)로 바꾼다. 건물 장면에서는 같은 PD 를 제어기가 토크로 계산해 넣는다.
- 로봇끼리의 충돌은 끄고 지형과만 부딪히게 한다. 발의 접촉 차원은 3 (미끄럼 마찰만).
- 시간 간격 4 ms, 피라미드 마찰 원뿔.
"""

from __future__ import annotations

from dataclasses import dataclass

import mujoco
import numpy as np

from ..robot.go2 import HOME_LEG_QPOS, LEG_ACTUATORS, LEG_JOINTS, go2_spec

KP, KD = 50.0, 0.5            # 다리 관절 PD 이득 (Menagerie 의 go2_mjx 와 같은 값)
SIM_DT = 0.004
FEET = ("FL", "FR", "RL", "RR")


@dataclass
class TrainModel:
    model: mujoco.MjModel
    base_body: int
    feet_geoms: np.ndarray          # 발 도형 번호 (FL, FR, RL, RR)
    part: np.ndarray                # 도형 번호 -> 0 지형, 1 발, 2 종아리, 3 허벅지/엉덩이, 4 몸통 상자, 5 머리(앞 원통, 구)
    leg_qadr: np.ndarray
    leg_vadr: np.ndarray
    leg_act: np.ndarray
    default_qpos: np.ndarray


def build(terrain_geoms: str = "", sim_dt: float = SIM_DT, asset: str = "") -> TrainModel:
    """terrain_geoms: worldbody 에 넣을 지형 geom XML (없으면 평평한 바닥 plane). asset: 거기에 필요한 asset XML."""
    robot = go2_spec()
    for g in list(robot.geoms):
        if g.type == mujoco.mjtGeom.mjGEOM_MESH:   # 보이기만 하는 메시는 뺀다
            robot.delete(g)
        elif g.contype or g.conaffinity:           # 충돌하는 도형: 지형과만 부딪히게
            g.contype, g.conaffinity = 1, 0
            g.condim = 3
    robot.option.cone = mujoco.mjtCone.mjCONE_PYRAMIDAL
    robot.option.impratio = 10
    for name in LEG_ACTUATORS:                 # 토크 구동기 -> 위치(PD) 구동기
        act = robot.actuator(name)
        lo, hi = act.ctrlrange
        act.set_to_position(kp=KP, kv=KD)
        act.forcerange = [lo, hi]
        act.ctrlrange = [-10, 10]
        act.ctrllimited = False

    world = mujoco.MjSpec.from_string(f"""
<mujoco model="hotdog_train">
  <option timestep="{sim_dt}" cone="pyramidal" impratio="10" integrator="implicitfast" iterations="10" ls_iterations="10"/>
  <default>
    <geom contype="0" conaffinity="1" friction="1.0" condim="3"/>
  </default>
  <asset>{asset}</asset>
  <worldbody>
    {terrain_geoms or '<geom name="floor" type="plane" size="0 0 0.05"/>'}
  </worldbody>
</mujoco>""")
    world.attach(robot, frame=world.worldbody.add_frame(), prefix="go2/")
    model = world.compile()

    part = np.zeros(model.ngeom, dtype=np.int64)
    base = model.body("go2/base").id
    for g in range(model.ngeom):
        b = model.geom_bodyid[g]
        if b == 0:
            continue
        name = model.body(b).name
        if model.geom(g).name.removeprefix("go2/") in FEET:
            part[g] = 1
        elif "calf" in name:
            part[g] = 2
        elif "thigh" in name or "hip" in name:
            part[g] = 3
        elif model.geom_contype[g]:
            # 몸통 상자는 4, 머리 쪽 원통과 구는 5 (계단 모서리에 살짝 닿는 것은 넘어진 것이 아니다)
            part[g] = 4 if model.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX else 5
    default_qpos = model.qpos0.copy()
    leg_qadr = np.array([model.joint("go2/" + j).qposadr[0] for j in LEG_JOINTS])
    default_qpos[leg_qadr] = HOME_LEG_QPOS
    return TrainModel(
        model=model, base_body=base,
        feet_geoms=np.array([model.geom("go2/" + f).id for f in FEET]), part=part,
        leg_qadr=leg_qadr, leg_vadr=np.array([model.joint("go2/" + j).dofadr[0] for j in LEG_JOINTS]),
        leg_act=np.array([model.actuator("go2/" + a).id for a in LEG_ACTUATORS]), default_qpos=default_qpos)
