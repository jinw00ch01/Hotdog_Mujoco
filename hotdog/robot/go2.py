"""Unitree Go2 (MuJoCo Menagerie) + 물대포 마운트 + 정면 Body 카메라 + 라이다 + IMU."""

from __future__ import annotations

import os
from pathlib import Path

import mujoco
import numpy as np

from ..sensors.imu import Imu
from ..sensors.lidar import Lidar

REPO_ROOT = Path(__file__).resolve().parents[2]

LEG_JOINTS = [f"{leg}_{part}_joint" for leg in ("FL", "FR", "RL", "RR")
              for part in ("hip", "thigh", "calf")]
LEG_ACTUATORS = [f"{leg}_{part}" for leg in ("FL", "FR", "RL", "RR")
                 for part in ("hip", "thigh", "calf")]
# 기본 자세 (FL, FR, RL, RR 순서로 엉덩이 · 허벅지 · 종아리). 계단 발 들기에 여유가 있도록 조금 높게 선다.
HOME_LEG_QPOS = np.array([0.1, 0.8, -1.5, -0.1, 0.8, -1.5, 0.1, 1.0, -1.5, -0.1, 1.0, -1.5])
HOME_BASE_HEIGHT = 0.29

# 몸통에 얹은 것들 (몸통 좌표). 무게는 go2_spec 이 몸통의 관성에 합친다.
TANK_MASS, TANK_POS, TANK_SIZE = 1.0, (-0.08, 0.0, 0.085), (0.11, 0.07, 0.03)        # 물탱크: 상자 (반 크기)
LIDAR_MASS, LIDAR_POS, LIDAR_RADIUS, LIDAR_HALF_HEIGHT = 0.3, (-0.1, 0.0, 0.145), 0.045, 0.03


def find_go2_dir() -> Path:
    """Go2 모델 폴더: $HOTDOG_GO2_DIR → third_party/ → ~/mujoco_menagerie 순서로 찾는다."""
    candidates = []
    if os.environ.get("HOTDOG_GO2_DIR"):
        candidates.append(Path(os.environ["HOTDOG_GO2_DIR"]))
    candidates += [
        REPO_ROOT / "third_party" / "mujoco_menagerie" / "unitree_go2",
        Path.home() / "mujoco_menagerie" / "unitree_go2",
    ]
    for c in candidates:
        if (c / "go2.xml").exists():
            return c
    raise FileNotFoundError(
        "Unitree Go2 모델을 찾지 못했습니다. scripts/fetch_go2.sh 를 실행하거나 "
        "HOTDOG_GO2_DIR 로 mujoco_menagerie/unitree_go2 경로를 지정하세요."
    )


def _look_forward_quat(pitch_down: float = 0.0) -> np.ndarray:
    """몸통 +x 를 바라보는 카메라 자세 (MuJoCo 카메라는 자기 -z 를 본다)."""
    c, s = np.cos(pitch_down), np.sin(pitch_down)
    rot = np.array([[0, s, -c], [-1, 0, 0], [0, c, s]], dtype=float)   # 열 = 카메라 x, y, z 축
    quat = np.zeros(4)
    mujoco.mju_mat2Quat(quat, rot.flatten())
    return quat


def _add_to_inertial(body, parts) -> None:
    """body 의 관성(질량, 무게중심, 관성 텐서)에 parts 를 합친다. parts: (질량, 중심, 그 중심에서의 관성 텐서) 들."""
    rot = np.zeros(9)
    mujoco.mju_quat2Mat(rot, np.asarray(body.iquat, dtype=float))
    rot = rot.reshape(3, 3)
    items = [(float(body.mass), np.asarray(body.ipos, dtype=float), rot @ np.diag(body.inertia) @ rot.T)]
    items += [(m, np.asarray(pos, dtype=float), np.asarray(inertia, dtype=float)) for m, pos, inertia in parts]
    mass = sum(m for m, _, _ in items)
    com = sum(m * pos for m, pos, _ in items) / mass
    total = np.zeros((3, 3))
    for m, pos, inertia in items:               # 평행축 정리로 새 무게중심에 옮겨 더한다
        d = pos - com
        total += inertia + m * (d @ d * np.eye(3) - np.outer(d, d))
    moments, axes = np.linalg.eigh(total)       # 주축과 주 관성 모멘트
    if np.linalg.det(axes) < 0:
        axes[:, 0] *= -1
    quat = np.zeros(4)
    mujoco.mju_mat2Quat(quat, axes.flatten())
    body.mass, body.ipos, body.inertia, body.iquat = mass, com, moments, quat


def go2_spec() -> mujoco.MjSpec:
    """Go2 에 물대포(팬 · 틸트)와 전방 카메라를 단 MjSpec."""
    spec = mujoco.MjSpec.from_file(str(find_go2_dir() / "go2.xml"))
    for key in list(spec.keys):          # 관절이 늘어나므로 원래 키프레임은 쓸 수 없다
        spec.delete(key)

    base = spec.body("base")
    no_collide = dict(contype=0, conaffinity=0, group=2)

    # 정면 Body 카메라 (+x 를 바라봄, 살짝 아래로). 인식에 쓰는 카메라다.
    # 카메라 본체 모양은 만들지 않는다: 화면에도 다른 센서에도 보이지 않고 무게도 없다.
    base.add_camera(name="body_cam", pos=[0.36, 0.0, 0.06], fovy=75,
                    quat=_look_forward_quat(pitch_down=0.17))

    # 물탱크 + 팬/틸트 포탑
    base.add_geom(name="water_tank", type=mujoco.mjtGeom.mjGEOM_BOX, pos=TANK_POS,
                  size=TANK_SIZE, rgba=[0.75, 0.1, 0.1, 1], **no_collide)
    pan = base.add_body(name="cannon_pan", pos=[0.12, 0.0, 0.07])
    pan.add_joint(name="cannon_pan_joint", type=mujoco.mjtJoint.mjJNT_HINGE, axis=[0, 0, 1],
                  range=[-2.6, 2.6], damping=0.5, armature=0.005, frictionloss=0.0)
    pan.add_geom(name="cannon_pan_geom", type=mujoco.mjtGeom.mjGEOM_CYLINDER,
                 pos=[0, 0, 0.02], size=[0.035, 0.02, 0], rgba=[0.2, 0.2, 0.22, 1],
                 mass=0.25, **no_collide)
    tilt = pan.add_body(name="cannon_tilt", pos=[0.0, 0.0, 0.055])
    tilt.add_joint(name="cannon_tilt_joint", type=mujoco.mjtJoint.mjJNT_HINGE, axis=[0, 1, 0],
                   range=[-1.0, 0.5], damping=0.5, armature=0.005, frictionloss=0.0)
    tilt.add_geom(name="cannon_barrel", type=mujoco.mjtGeom.mjGEOM_CYLINDER,
                  fromto=[-0.03, 0, 0, 0.16, 0, 0], size=[0.018, 0, 0],
                  rgba=[0.85, 0.15, 0.1, 1], mass=0.2, **no_collide)
    tilt.add_site(name="nozzle", pos=[0.17, 0, 0], size=[0.012, 0.012, 0.012], rgba=[0.2, 0.6, 1, 1])

    # 라이다: 물탱크 위 원통. 실제 거리 계산은 hotdog/sensors/lidar.py 가 이 사이트에서 한다.
    base.add_geom(name="lidar_geom", type=mujoco.mjtGeom.mjGEOM_CYLINDER, pos=LIDAR_POS,
                  size=[LIDAR_RADIUS, LIDAR_HALF_HEIGHT, 0], rgba=[0.1, 0.1, 0.12, 1], **no_collide)
    base.add_site(name="lidar", pos=[-0.1, 0, 0.15], size=[0.01, 0.01, 0.01], rgba=[0, 1, 1, 1])

    # 물탱크와 라이다의 무게를 몸통의 관성에 합친다. Go2 몸통에는 <inertial> 이 적혀 있어서, 도형에 mass 를 주는
    # 것만으로는 MuJoCo 가 그 무게를 세지 않는다 (inertial 이 있으면 도형에서 관성을 추정하지 않는다).
    a, b, c = TANK_SIZE
    r, h = LIDAR_RADIUS, LIDAR_HALF_HEIGHT
    _add_to_inertial(base, [
        (TANK_MASS, TANK_POS, TANK_MASS / 3 * np.diag([b * b + c * c, a * a + c * c, a * a + b * b])),
        (LIDAR_MASS, LIDAR_POS, LIDAR_MASS * np.diag([r * r / 4 + h * h / 3, r * r / 4 + h * h / 3, r * r / 2])),
    ])

    # IMU: Go2 모델에 원래 있는 imu 사이트에 센서를 붙인다
    site = mujoco.mjtObj.mjOBJ_SITE
    spec.add_sensor(name="imu_quat", type=mujoco.mjtSensor.mjSENS_FRAMEQUAT, objtype=site, objname="imu")
    spec.add_sensor(name="imu_gyro", type=mujoco.mjtSensor.mjSENS_GYRO, objtype=site, objname="imu")
    spec.add_sensor(name="imu_accel", type=mujoco.mjtSensor.mjSENS_ACCELEROMETER, objtype=site,
                    objname="imu")

    for joint in ("cannon_pan_joint", "cannon_tilt_joint"):
        act = spec.add_actuator(name=joint.removesuffix("_joint"), target=joint,
                                trntype=mujoco.mjtTrn.mjTRN_JOINT)
        act.set_to_position(kp=20.0, kv=1.0)
        act.forcerange = [-5, 5]
    return spec


class Go2:
    """컴파일된 모델에서 Go2 관련 인덱스를 찾아 두는 얇은 래퍼."""

    def __init__(self, model: mujoco.MjModel, prefix: str = ""):
        self.model = model
        self.prefix = prefix
        self.base_body = prefix + "base"
        self.body_cam = prefix + "body_cam"
        self.front_cam = self.body_cam        # 예전 이름
        self.nozzle_site = model.site(prefix + "nozzle").id
        self.imu = Imu(model, prefix)
        self.lidar = Lidar(model, prefix + "lidar", exclude_body=prefix + "base")
        self.base_qadr = model.joint(model.body(prefix + "base").jntadr[0]).qposadr[0]
        self.base_vadr = model.joint(model.body(prefix + "base").jntadr[0]).dofadr[0]
        self.leg_qadr = np.array([model.joint(prefix + j).qposadr[0] for j in LEG_JOINTS])
        self.leg_vadr = np.array([model.joint(prefix + j).dofadr[0] for j in LEG_JOINTS])
        self.leg_act = np.array([model.actuator(prefix + a).id for a in LEG_ACTUATORS])
        self.cannon_act = np.array([model.actuator(prefix + a).id
                                    for a in ("cannon_pan", "cannon_tilt")])

    def reset(self, data: mujoco.MjData, xy=(0.0, 0.0), floor_z=0.0, yaw=0.0):
        """홈 자세로 (x, y, 바닥 높이, 방향)에 놓는다."""
        a = self.base_qadr
        data.qpos[a:a + 3] = [xy[0], xy[1], floor_z + HOME_BASE_HEIGHT + 0.03]
        data.qpos[a + 3:a + 7] = [np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)]
        data.qpos[self.leg_qadr] = HOME_LEG_QPOS
        data.qvel[self.base_vadr:self.base_vadr + 6] = 0
        data.qvel[self.leg_vadr] = 0
        data.ctrl[self.leg_act] = 0             # 제 구동기만: 같은 장면의 다른 로봇과 드론은 건드리지 않는다
        data.ctrl[self.cannon_act] = 0
        mujoco.mj_forward(self.model, data)

    def base_pos(self, data: mujoco.MjData) -> np.ndarray:
        return data.qpos[self.base_qadr:self.base_qadr + 3].copy()
