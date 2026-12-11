"""학습한 보행 정책으로 건물 장면의 Hotdog 를 걷게 하는 제어기 (numpy 만 쓴다).

정책 파일(policies/walk.npz)은 scripts/train_walk.py 가 만든다. 학습 환경(hotdog/rl/env.py)과 같은 관측을
로봇의 센서로 만들어 50 Hz 로 정책을 돌리고, 나온 관절 목표 각도를 매 물리 스텝 PD 토크로 바꾼다.

관측: 자이로(IMU), 중력 방향(IMU 자세), 속도 명령, 관절 각도와 속도, 직전 행동, 발밑 높이 스캔.
높이 스캔은 몸 앞뒤 -0.6~0.8 m, 좌우 -0.4~0.4 m 의 점들에서 아래로 광선을 쏴서 잰다 (건물 벽과 바닥, 소품만 맞는다).
"""

from __future__ import annotations

import math
from pathlib import Path

import mujoco
import numpy as np

from ..robot.go2 import HOME_LEG_QPOS, Go2

DEFAULT_POLICY = Path(__file__).resolve().parents[2] / "policies" / "walk.npz"
KP, KD = 50.0, 0.5               # 학습 때와 같은 PD 이득
CONTROL_DT = 0.02
CMD_SCALE = np.array([2.0, 2.0, 0.25])
SCAN_FROM = 0.6                  # 광선을 몸통보다 이만큼 위에서 쏜다
WALL_HEIGHT = 0.4                # 그 자리 지형보다 이만큼 넘게 높은 것은 지형이 아니라 벽으로 본다 (계단 두 단은 0.3 m)
WALL_MARGIN = 0.03               # 벽면에 바로 붙은 점도 벽으로 친다


class WalkPolicy:
    """관측 정규화 + MLP(ELU). torch 없이 numpy 로 계산한다."""

    def __init__(self, path: Path | str = DEFAULT_POLICY):
        z = np.load(path)
        self.mean, self.std = z["obs_mean"], z["obs_std"]
        self.eps = float(z["obs_eps"]) if "obs_eps" in z else 1e-2
        n = int(z["layers"])
        self.layers = [(z[f"w{i}"], z[f"b{i}"]) for i in range(n)]
        self.action_scale = float(z["action_scale"])
        self.base_height = float(z["base_height"])
        self.scan_x, self.scan_y = z["scan_x"], z["scan_y"]
        # 정책마다 학습 때의 기본 자세를 함께 저장한다 (없으면 지금 로봇의 기본 자세)
        self.default_leg = z["default_leg"] if "default_leg" in z else HOME_LEG_QPOS.astype(float)
        # PD 이득과 제어 주기도 학습 때 값을 따른다 (학습과 실행이 같은 값을 쓰도록 정책 파일에 넣어 둔다)
        self.kp = float(z["kp"]) if "kp" in z else KP
        self.kd = float(z["kd"]) if "kd" in z else KD
        self.control_dt = float(z["control_dt"]) if "control_dt" in z else CONTROL_DT
        self.num_obs = self.layers[0][0].shape[1]
        # 관측에 몸통 속도(3)가 들어가는 정책인가 (자이로 3 + 중력 3 + 명령 3 + 관절 36 + 스캔 = 45 + 스캔)
        self.lin_vel = self.num_obs == 48 + len(self.scan_x) * len(self.scan_y)

    def __call__(self, obs: np.ndarray) -> np.ndarray:
        x = (obs - self.mean) / (self.std + self.eps)
        for i, (w, b) in enumerate(self.layers):
            x = w @ x + b
            if i < len(self.layers) - 1:
                x = np.where(x > 0, x, np.expm1(np.minimum(x, 0)))      # ELU
        return x


class WalkController:
    """StandController 와 같은 자리에 쓴다: 매 물리 스텝 step(data) 를 부르면 된다."""

    def __init__(self, robot: Go2, policy: WalkPolicy | None = None):
        self.robot, self.model = robot, robot.model
        self.policy = policy or WalkPolicy()
        self.default = self.policy.default_leg.astype(float).copy()
        rng = self.model.actuator_ctrlrange[robot.leg_act]
        self.lo, self.hi = rng[:, 0], rng[:, 1]
        self.command = np.zeros(3)                  # 몸 기준 (앞 m/s, 왼쪽 m/s, 왼쪽으로 회전 rad/s)
        gx, gy = np.meshgrid(self.policy.scan_x, self.policy.scan_y, indexing="ij")
        self.scan_pts = np.stack([gx.ravel(), gy.ravel()], -1)
        self._geomgroup = np.array([1, 0, 0, 0, 0, 0], dtype=np.uint8)    # 건물 도형(그룹 0)만
        self._geomid = np.zeros(1, dtype=np.int32)
        self._row_open = np.ones(len(self.policy.scan_x), dtype=bool)
        self.wall_filter = True                     # 벽에 가린 스캔 점을 채운다 (height_scan). 끄면 예전처럼 읽는다
        self.reset()

    def reset(self):
        self.action = np.zeros(12)
        self.target = self.default.copy()
        self.next_control = -1.0
        self.scan = np.zeros(len(self.scan_pts))

    def _blocked(self, data, x, y, z, dx, dy, length) -> float:
        """(x, y, z) 에서 수평으로 (dx, dy) 방향 length 안에 벽이 있으면 거기까지의 거리, 없으면 inf."""
        dist = mujoco.mj_ray(self.model, data, np.array([x, y, z]), np.array([dx, dy, 0.0]), self._geomgroup, 1, -1,
                             self._geomid)
        return dist if 0.0 <= dist < length else math.inf

    def height_scan(self, data: mujoco.MjData) -> np.ndarray:
        """몸통 둘레 격자의 지형 높이 (학습 때와 같은 값: 몸통 높이 - 기준 높이 - 지형 높이).

        학습한 지형에는 벽이 없다. 건물에서는 격자가 벽 속이나 벽 너머에 걸리면 정책이 본 적 없는 값이 들어간다
        (바닥부터 꼭대기까지 한 덩어리인 계단 가운데 벽 속으로 쏜 광선은 1 m 깊이의 도랑으로, 그 너머는 반대 방향
        계단으로 읽힌다. 이것이 계단 첫 단에서 굳던 원인이었다). 그래서 몸통에서 바깥쪽으로 가며 벽(그 자리 지형보다
        WALL_HEIGHT 넘게 높은 것)에 막힌 점은 막히기 직전 점의 높이로 채운다. 벽 너머는 어차피 보이지 않는 곳이다.
        """
        r = self.robot
        pos = data.qpos[r.base_qadr:r.base_qadr + 3]
        w, x, y, z = data.qpos[r.base_qadr + 3:r.base_qadr + 7]
        yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        c, s = np.cos(yaw), np.sin(yaw)
        down = np.array([0.0, 0.0, -1.0])
        top = pos[2] + SCAN_FROM
        sx, sy = self.policy.scan_x, self.policy.scan_y
        nx, ny = len(sx), len(sy)
        wx = pos[0] + c * self.scan_pts[:, 0] - s * self.scan_pts[:, 1]
        wy = pos[1] + s * self.scan_pts[:, 0] + c * self.scan_pts[:, 1]
        heights = np.empty(nx * ny)
        for i in range(nx * ny):
            dist = mujoco.mj_ray(self.model, data, np.array([wx[i], wy[i], top]), down, self._geomgroup, 1, -1,
                                 self._geomid)
            heights[i] = top - dist if dist >= 0 else pos[2] - 2.0
        if self.wall_filter:
            h, wx, wy = heights.reshape(nx, ny), wx.reshape(nx, ny), wy.reshape(nx, ny)
            i0, j0 = int(np.argmin(np.abs(sx))), int(np.argmin(np.abs(sy)))
            # 가운데 줄: 몸통 밑에서 앞뒤로 한 칸씩. 막히면 그 뒤는 모두 직전 높이
            for step in (1, -1):
                i = i0
                while 0 <= i + step < nx:
                    length = abs(sx[i + step] - sx[i])
                    if self._blocked(data, wx[i, j0], wy[i, j0], h[i, j0] + WALL_HEIGHT, step * c, step * s,
                                     length + WALL_MARGIN) < math.inf:
                        rest = slice(i + 1, nx) if step > 0 else slice(0, i)
                        h[rest, :] = h[i, j0]
                        self._row_open[rest] = False
                        break
                    i += step
            # 줄마다 좌우: 가운데 점에서 옆으로 한 번씩 쏘아, 벽에 닿은 거리 바깥의 점을 채운다
            for i in range(nx):
                if not self._row_open[i]:
                    self._row_open[i] = True
                    continue
                for side in (1, -1):
                    reach = abs(sy[-1] if side > 0 else sy[0])
                    hit = self._blocked(data, wx[i, j0], wy[i, j0], h[i, j0] + WALL_HEIGHT, -side * s, side * c,
                                        reach + WALL_MARGIN)
                    if hit < math.inf:
                        js = [j for j in range(ny) if side * sy[j] > hit - WALL_MARGIN]
                        if js:
                            inner = (min(js) - 1) if side > 0 else (max(js) + 1)
                            h[i, js] = h[i, inner if 0 <= inner < ny else j0]
        return np.clip(pos[2] - self.policy.base_height - heights, -1.0, 1.0)

    def observation(self, data: mujoco.MjData) -> np.ndarray:
        r = self.robot
        imu = r.imu.read(data)
        w, x, y, z = imu.quat
        rot = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])
        grav = rot.T @ np.array([0.0, 0.0, -1.0])
        dq = data.qpos[r.leg_qadr] - self.default
        dqd = data.qvel[r.leg_vadr]
        self.scan = self.height_scan(data)
        obs = [imu.gyro * 0.25, grav, self.command * CMD_SCALE, dq, dqd * 0.05, self.action, self.scan]
        if self.policy.lin_vel:
            # 몸 좌표의 몸통 속도. 실제 로봇이라면 상태 추정기가 주는 값이고 여기서는 시뮬레이터 값을 쓴다
            obs.insert(0, (rot.T @ data.qvel[r.base_vadr:r.base_vadr + 3]) * 2.0)
        return np.concatenate(obs)

    def step(self, data: mujoco.MjData, cannon_pan: float = 0.0, cannon_tilt: float = 0.0):
        r = self.robot
        if data.time >= self.next_control - 1e-9:
            if self.next_control < 0 or data.time - self.next_control > self.policy.control_dt:
                self.next_control = data.time               # 처음이거나 시간이 건너뛰었으면 다시 맞춘다
            self.next_control += self.policy.control_dt
            action = self.policy(self.observation(data))
            if np.all(np.isfinite(action)):                 # 값이 깨졌으면 직전 목표 자세를 그대로 유지한다
                self.action = np.clip(action, -10, 10)
                self.target = self.default + self.policy.action_scale * self.action
        q, qd = data.qpos[r.leg_qadr], data.qvel[r.leg_vadr]
        tau = self.policy.kp * (self.target - q) - self.policy.kd * qd
        data.ctrl[r.leg_act] = np.clip(tau, self.lo, self.hi)
        data.ctrl[r.cannon_act] = [cannon_pan, cannon_tilt]
