"""IMU: 몸통 imu 사이트의 자세 · 각속도 · 가속도 센서 읽기."""

from __future__ import annotations

from dataclasses import dataclass

import mujoco
import numpy as np


@dataclass
class ImuReading:
    quat: np.ndarray        # 세계 기준 자세 (w, x, y, z)
    gyro: np.ndarray        # 각속도 [rad/s], 센서 좌표계
    accel: np.ndarray       # 가속도 [m/s^2], 센서 좌표계 (가만히 서 있으면 +z 로 약 9.81)

    @property
    def rpy(self) -> np.ndarray:
        w, x, y, z = self.quat
        return np.array([np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
                         np.arcsin(np.clip(2 * (w * y - z * x), -1, 1)),
                         np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))])


class Imu:
    def __init__(self, model: mujoco.MjModel, prefix: str = ""):
        def span(name):
            s = model.sensor(prefix + name)
            return slice(s.adr[0], s.adr[0] + s.dim[0])
        self._quat, self._gyro, self._accel = span("imu_quat"), span("imu_gyro"), span("imu_accel")

    def read(self, data: mujoco.MjData) -> ImuReading:
        sd = data.sensordata
        return ImuReading(sd[self._quat].copy(), sd[self._gyro].copy(), sd[self._accel].copy())
