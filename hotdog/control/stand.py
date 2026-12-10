"""제자리에 서 있기 위한 관절 PD 제어기.

보행(RL 정책)이 들어오기 전까지 뷰어에서 로봇을 세워 두는 용도다.
"""

from __future__ import annotations

import mujoco
import numpy as np

from ..robot.go2 import HOME_LEG_QPOS, Go2


class StandController:
    def __init__(self, robot: Go2, kp: float = 60.0, kd: float = 2.0):
        self.robot = robot
        self.kp, self.kd = kp, kd
        self.target = HOME_LEG_QPOS.copy()
        rng = robot.model.actuator_ctrlrange[robot.leg_act]
        self.lo, self.hi = rng[:, 0], rng[:, 1]

    def step(self, data: mujoco.MjData, cannon_pan: float = 0.0, cannon_tilt: float = 0.0):
        r = self.robot
        q, qd = data.qpos[r.leg_qadr], data.qvel[r.leg_vadr]
        tau = self.kp * (self.target - q) - self.kd * qd
        data.ctrl[r.leg_act] = np.clip(tau, self.lo, self.hi)
        data.ctrl[r.cannon_act] = [cannon_pan, cannon_tilt]
