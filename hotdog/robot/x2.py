"""정찰 드론: Skydio X2 (MuJoCo Menagerie) 에 카메라 둘을 달고, 프로펠러 추력 네 개로 날린다.

모델은 Menagerie 의 것을 그대로 쓴다 (1.325 kg, 로터마다 추력 0~13 N). 여기서 더하는 것은
  front_cam  기체 앞을 보는 넓은 카메라 (건물 외벽을 훑을 때 쓴다)
  down_cam   기체 아래를 보는 카메라 (옥상 위를 지날 때 쓴다)
뿐이다. 비행 제어기(DroneController)는 자리 → 가속도 → 기울기와 추력 → 몸통 토크 → 로터 네 개의 추력으로 푸는
흔한 쿼드로터 제어기다 (Lee 등의 기하 제어기를 줄인 것). 자리와 속도는 시뮬레이터 값을 쓴다 (실제 기체라면
위성 항법과 시각 관성 항법이 줄 값).
"""

from __future__ import annotations

import math
import os
from pathlib import Path

import mujoco
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[2]
ROTORS = ("thrust1", "thrust2", "thrust3", "thrust4")
MAX_THRUST = 13.0            # 로터 하나의 최대 추력 (N). 모델의 ctrlrange 와 같다
GRAVITY = 9.81


def find_x2_dir() -> Path:
    """X2 모델 폴더: $HOTDOG_X2_DIR → third_party/ → ~/mujoco_menagerie 순서로 찾는다."""
    candidates = []
    if os.environ.get("HOTDOG_X2_DIR"):
        candidates.append(Path(os.environ["HOTDOG_X2_DIR"]))
    candidates += [
        REPO_ROOT / "third_party" / "mujoco_menagerie" / "skydio_x2",
        Path.home() / "mujoco_menagerie" / "skydio_x2",
    ]
    for c in candidates:
        if (c / "x2.xml").exists():
            return c
    raise FileNotFoundError(
        "Skydio X2 모델을 찾지 못했습니다. scripts/fetch_go2.sh 를 실행하거나 "
        "HOTDOG_X2_DIR 로 mujoco_menagerie/skydio_x2 경로를 지정하세요."
    )


def _camera_quat(pitch_down: float) -> list[float]:
    """기체 +x 를 바라보고 pitch_down 만큼 아래로 숙인 카메라의 쿼터니언 (카메라는 자기 -z 를 본다)."""
    c, s = math.cos(pitch_down), math.sin(pitch_down)
    forward = np.array([c, 0.0, -s])
    right = np.array([0.0, -1.0, 0.0])
    up = np.cross(right, forward)
    rot = np.stack([right, up, -forward], axis=1)       # 열: 카메라의 x(오른쪽), y(위), z(뒤)
    quat = np.zeros(4)
    mujoco.mju_mat2Quat(quat, rot.flatten())
    return quat.tolist()


def x2_spec(front_fovy: float = 70.0, down_fovy: float = 80.0, timestep: float = 0.002) -> mujoco.MjSpec:
    spec = mujoco.MjSpec.from_file(str(find_x2_dir() / "x2.xml"))
    for key in list(spec.keys):
        spec.delete(key)
    # 붙일 때는 건물 장면의 설정을 따른다. 모델에 적힌 공기 밀도 · 점성은 쓰지 않는다 (공기 저항 없이 난다).
    # 값이 다른 채로 두면 붙일 때마다 "부모와 값이 다르다" 는 경고가 나온다 (timestep 은 건물 장면의 값).
    spec.option.density = 0.0
    spec.option.viscosity = 0.0
    spec.option.timestep = timestep
    body = spec.body("x2")
    body.add_camera(name="front_cam", pos=[0.12, 0.0, 0.03], fovy=front_fovy, quat=_camera_quat(0.0))
    body.add_camera(name="down_cam", pos=[0.0, 0.0, -0.02], fovy=down_fovy, quat=_camera_quat(math.pi / 2))
    return spec


class Drone:
    """컴파일된 모델에서 드론 관련 인덱스를 찾아 두는 얇은 래퍼."""

    def __init__(self, model: mujoco.MjModel, prefix: str = ""):
        self.model, self.prefix = model, prefix
        self.body_name = prefix + "x2"
        self.body = model.body(self.body_name).id
        joint = model.joint(model.body(self.body).jntadr[0])
        self.qadr, self.vadr = int(joint.qposadr[0]), int(joint.dofadr[0])
        self.act = np.array([model.actuator(prefix + a).id for a in ROTORS])
        self.front_cam, self.down_cam = prefix + "front_cam", prefix + "down_cam"
        self.mass = float(model.body_subtreemass[self.body])
        # 기체 축(x 앞, y 왼쪽, z 위) 둘레의 관성 모멘트. 모델에는 주축 기준 값이 있으므로 기체 축으로 돌려 놓는다
        axes = np.zeros(9)
        mujoco.mju_quat2Mat(axes, model.body_iquat[self.body])
        axes = axes.reshape(3, 3)
        self.inertia = np.diag(axes @ np.diag(model.body_inertia[self.body]) @ axes.T).copy()
        # 로터 추력 네 개 → (모두 합친 추력, 몸통 토크 x, y, z) 의 행렬과 그 역
        rows = []
        for a in self.act:
            site = int(model.actuator_trnid[a, 0])
            x, y, _ = model.site_pos[site]
            rows.append([1.0, y, -x, float(model.actuator_gear[a, 5])])
        self.mix = np.array(rows).T
        self.unmix = np.linalg.inv(self.mix)

    def reset(self, data: mujoco.MjData, pos, yaw: float = 0.0):
        a, v = self.qadr, self.vadr
        data.qpos[a:a + 3] = pos
        data.qpos[a + 3:a + 7] = [math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]
        data.qvel[v:v + 6] = 0
        data.ctrl[self.act] = 0

    def pos(self, data: mujoco.MjData) -> np.ndarray:
        return data.qpos[self.qadr:self.qadr + 3].copy()

    def vel(self, data: mujoco.MjData) -> np.ndarray:
        return data.qvel[self.vadr:self.vadr + 3].copy()            # 자유 관절의 선속도는 세계 좌표다

    def rot(self, data: mujoco.MjData) -> np.ndarray:
        return data.xmat[self.body].reshape(3, 3)

    def yaw(self, data: mujoco.MjData) -> float:
        w, x, y, z = data.qpos[self.qadr + 3:self.qadr + 7]
        return float(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


class DroneController:
    """목표 자리와 방향으로 날아가 머문다. 매 물리 스텝 step(data) 를 부른다.

    goto(pos, yaw) 로 목표를 주면 지금 자리에서 목표까지 곧은 선을 따라 속도 한도(max_speed) 안에서 간다. 기준점이
    선 위를 가속도 한도 안에서 미리 움직이고 기체는 그 점을 쫓으므로, 멀리 있는 목표를 줘도 기체가 크게 기울지 않는다.
    """

    def __init__(self, drone: Drone, max_speed: float = 3.0, max_accel: float = 2.5, max_tilt: float = 0.5):
        self.drone = drone
        self.max_speed, self.max_accel, self.max_tilt = max_speed, max_accel, max_tilt
        self.kp = np.array([4.0, 4.0, 6.0])              # 자리 오차 → 가속도 (1/s^2)
        self.kd = np.array([3.2, 3.2, 4.0])              # 속도 오차 → 가속도 (1/s)
        wn = np.array([14.0, 14.0, 6.0])                 # 자세 고리의 고유 진동수 (rad/s). 요는 느려도 된다
        self.k_rot = drone.inertia * wn ** 2
        self.k_rate = drone.inertia * 2.0 * 0.9 * wn
        self.max_yaw_rate = 1.5
        self.ref = np.zeros(3)                           # 기준점 (기체가 쫓는 점)
        self.ref_vel = np.zeros(3)
        self.goal: np.ndarray | None = None              # None 이면 지금 자리에 머문다
        self.yaw_ref = 0.0
        self.yaw_goal: float | None = None
        self.speed = max_speed
        self.ready = False
        self.last_time = 0.0

    def reset(self, data: mujoco.MjData):
        """기준점을 지금 자리로 되돌린다 (기체를 옮겨 놓은 뒤에 부른다). 목표도 지운다."""
        self.goal, self.yaw_goal = None, None
        self.ready = False
        self._start(data)

    def _start(self, data: mujoco.MjData):
        d = self.drone
        self.ref = d.pos(data)
        self.ref_vel = np.zeros(3)
        self.yaw_ref = d.yaw(data)
        if self.goal is None:
            self.goal = self.ref.copy()
        if self.yaw_goal is None:
            self.yaw_goal = self.yaw_ref
        self.ready = True
        self.last_time = float(data.time)

    def goto(self, pos, yaw: float | None = None, speed: float | None = None):
        self.goal = np.asarray(pos, dtype=float).copy()
        if yaw is not None:
            self.yaw_goal = float(yaw)
        self.speed = float(speed) if speed else self.max_speed

    def distance(self, data: mujoco.MjData) -> float:
        """목표까지 남은 거리 (m)."""
        return float(np.linalg.norm(self.goal - self.drone.pos(data)))

    def arrived(self, data: mujoco.MjData, tol: float = 0.25, yaw_tol: float = 0.15) -> bool:
        d = self.drone
        return (self.distance(data) < tol and float(np.linalg.norm(d.vel(data))) < 0.4
                and abs(math.remainder(self.yaw_goal - d.yaw(data), math.tau)) < yaw_tol)

    def _advance(self, dt: float):
        """기준점을 목표 쪽으로 옮긴다: 속도와 가속도 한도 안에서, 목표 앞에서 멈출 수 있게."""
        to = self.goal - self.ref
        dist = float(np.linalg.norm(to))
        want = np.zeros(3)
        if dist > 1e-6:
            want = to / dist * min(self.speed, math.sqrt(2.0 * self.max_accel * dist))
        dv = want - self.ref_vel
        step = self.max_accel * dt
        n = float(np.linalg.norm(dv))
        self.ref_vel = want if n <= step else self.ref_vel + dv / n * step
        self.ref = self.ref + self.ref_vel * dt
        dy = math.remainder(self.yaw_goal - self.yaw_ref, math.tau)
        self.yaw_ref += float(np.clip(dy, -self.max_yaw_rate * dt, self.max_yaw_rate * dt))

    def step(self, data: mujoco.MjData):
        d = self.drone
        if not self.ready:
            self._start(data)
        dt = float(data.time) - self.last_time
        self.last_time = float(data.time)
        if dt > 0.0:
            self._advance(min(dt, 0.05))
        pos, vel, rot = d.pos(data), d.vel(data), d.rot(data)
        acc = self.kp * (self.ref - pos) + self.kd * (self.ref_vel - vel)
        limit = GRAVITY * math.tan(self.max_tilt)                   # 수평 가속도 한도 = 기울기 한도
        h = float(np.linalg.norm(acc[:2]))
        if h > limit:
            acc[:2] *= limit / h
        acc[2] = float(np.clip(acc[2], -0.6 * GRAVITY, 0.8 * GRAVITY))
        force = d.mass * (acc + np.array([0.0, 0.0, GRAVITY]))      # 세계 좌표에서 내야 할 힘
        z_des = force / max(float(np.linalg.norm(force)), 1e-6)
        heading = np.array([math.cos(self.yaw_ref), math.sin(self.yaw_ref), 0.0])
        y_des = np.cross(z_des, heading)
        y_des /= max(float(np.linalg.norm(y_des)), 1e-6)
        r_des = np.stack([np.cross(y_des, z_des), y_des, z_des], axis=1)
        err = 0.5 * (r_des.T @ rot - rot.T @ r_des)                 # 자세 오차 (기체 좌표의 회전 벡터)
        e_rot = np.array([err[2, 1], err[0, 2], err[1, 0]])
        rate = data.qvel[d.vadr + 3:d.vadr + 6]                     # 자유 관절의 각속도는 기체 좌표다
        torque = -self.k_rot * e_rot - self.k_rate * rate
        thrust = float(force @ rot[:, 2])
        u = d.unmix @ np.array([thrust, *torque])
        data.ctrl[d.act] = np.clip(u, 0.0, MAX_THRUST)
