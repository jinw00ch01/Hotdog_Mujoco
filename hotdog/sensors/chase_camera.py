"""추적 카메라: 로봇 뒤 위에서 따라가며 로봇을 바라본다 (SuperDOGE 의 Rover-Chase 와 같은 방식).

- 카메라는 몸통의 기울기를 따라가지 않는다. 위는 항상 세계의 위, 뒤는 로봇이 바라보는 방향의 수평 성분이다.
  그래야 로봇이 계단에서 기울거나 넘어져도 화면이 같이 돌지 않는다.
- 급회전에 화면이 튀지 않도록 방향은 조금씩 따라간다. 60도 넘게 기울면 마지막으로 서 있던 때의 방향을 유지한다.
- 실내라서 하나 더: 카메라 자리가 벽이나 가구 뒤면 로봇 쪽으로 당겨서 시야가 막히지 않게 한다.

카메라는 모양이 없는 mocap 물체에 달려 있어 화면에도, 다른 카메라와 라이다에도 보이지 않고 충돌하지도 않는다.
"""

from __future__ import annotations

import mujoco
import numpy as np

CHASE_BODY_XML = """<body name="chase_cam" mocap="true" pos="0 0 2">
      <camera name="chase_cam" fovy="{fovy}"/>
    </body>"""


class ChaseCamera:
    def __init__(self, model: mujoco.MjModel, target_body: str, name: str = "chase_cam",
                 offset=(-1.9, 0.0, 1.05), target_z: float = 0.15, tau: float = 0.35,
                 margin: float = 0.25, min_distance: float = 0.6):
        """offset: 로봇 기준 (앞, 왼쪽, 위) 로 본 카메라 자리. target_z: 바라보는 점을 몸통보다 얼마나 위로 둘지.
        tau: 방향을 따라가는 시간 상수(초). margin: 벽에서 띄우는 거리."""
        self.model = model
        self.name = name
        self.cam_id = model.camera(name).id
        self.mocap_id = int(model.body_mocapid[model.body(name).id])
        self.target_id = model.body(target_body).id
        self.offset = np.asarray(offset, dtype=float)
        self.target_z, self.tau, self.margin, self.min_distance = target_z, tau, margin, min_distance
        self.heading = None
        self._last_time = None
        self._groups = np.array([1, 0, 0, 0, 0, 0], dtype=np.uint8)     # 건물과 가구만 (group 0)
        self._geomid = np.zeros(1, dtype=np.int32)

    def reset(self, data: mujoco.MjData):
        """로봇을 옮긴 직후에 부른다: 따라가는 과정 없이 바로 로봇 뒤로 간다."""
        self.heading = None
        self._last_time = None
        self.update(data)

    def update(self, data: mujoco.MjData):
        """로봇의 현재 자세에 맞춰 카메라를 옮긴다. 화면을 그리기 전에 부른다."""
        rot = data.xmat[self.target_id].reshape(3, 3)
        pos = data.xpos[self.target_id]
        forward, up_z = rot[:, 0], rot[2, 2]
        flat = np.array([forward[0], forward[1], 0.0])
        norm = np.linalg.norm(flat)
        dt = 0.0 if self._last_time is None else max(data.time - self._last_time, 0.0)
        self._last_time = data.time
        if up_z > 0.5 and norm > 0.3:                    # 서 있을 때만 방향을 갱신
            flat /= norm
            if self.heading is None:
                self.heading = flat
            else:
                alpha = 1.0 - np.exp(-dt / self.tau)
                h = self.heading * (1.0 - alpha) + flat * alpha
                self.heading = h / max(np.linalg.norm(h), 1e-6)
        if self.heading is None:
            self.heading = np.array([1.0, 0.0, 0.0])
        world_up = np.array([0.0, 0.0, 1.0])
        left = np.cross(world_up, self.heading)
        target = pos + world_up * self.target_z
        eye = pos + self.heading * self.offset[0] + left * self.offset[1] + world_up * self.offset[2]

        # 벽이나 가구에 가리면 그 앞까지 당긴다
        ray = eye - target
        dist = np.linalg.norm(ray)
        ray /= dist
        hit = mujoco.mj_ray(self.model, data, target, ray, self._groups, 1, self.target_id, self._geomid)
        if 0 <= hit < dist + self.margin:
            eye = target + ray * max(hit - self.margin, self.min_distance)

        fwd = target - eye
        fwd /= np.linalg.norm(fwd)
        right = np.cross(fwd, world_up)
        right /= max(np.linalg.norm(right), 1e-6)
        up = np.cross(right, fwd)
        mat = np.column_stack([right, up, -fwd])          # MuJoCo 카메라는 자기 -z 를 본다
        quat = np.zeros(4)
        mujoco.mju_mat2Quat(quat, mat.flatten())
        data.mocap_pos[self.mocap_id] = eye
        data.mocap_quat[self.mocap_id] = quat
        # mocap 자세는 다음 물리 스텝에서야 반영되므로, 지금 그릴 화면을 위해 카메라 자세도 바로 써 둔다
        data.cam_xpos[self.cam_id] = eye
        data.cam_xmat[self.cam_id] = mat.flatten()
