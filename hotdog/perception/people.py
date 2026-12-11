"""둘레의 사람을 따라가며 본다 (라이다로 사람을 추적하는 일을 대신하는 자리 채움).

Go2 는 걸어 다니는 사람을 피해야 한다. 그러려면 정면 카메라에 잡힌 것만으로는 모자라고, 옆이나 뒤에서 다가오는
사람의 자리와 속도도 알아야 한다. 실제 로봇이라면 라이다 점들에서 사람을 찾아 추적하는 일이다. 여기서는 그 결과만
흉내 낸다: 라이다 자리에서 RANGE 안에 있고 벽 · 가구에 가리지 않은, 서 있거나 걷는 사람의 자리를 정답에서 읽는다.

- 가려서 안 보이는 사람은 모른다 (모퉁이 뒤, 방 안). 보이는 순간부터 안다.
- 속도는 정답을 읽지 않고, 이어서 본 자리의 차이로 구한다. 그래서 처음 본 순간에는 0 이고 조금 늦게 따라온다.
- 번호는 카메라 감지기가 사람에게 붙이는 추적 번호와 같다 (시나리오의 사람 순서 + 1).
- 쓰러진 사람은 여기서 다루지 않는다 (카메라 감지 결과로 지도에 금지 구역을 둔다).
"""

from __future__ import annotations

import mujoco
import numpy as np

from ..mission.core import CMover
from ..scene import Scene

RANGE = 7.0            # 이 거리 안의 사람을 본다 (m)
LEVEL = 1.9            # 발 높이가 로봇과 이만큼 넘게 다르면 보지 않는다 (m). 계단 앞에서 계단 위의 사람은 보인다
CHEST, HIP = 1.25, 0.9  # 보이는지 따질 높이 (발에서, m)
SLACK = 0.45           # 광선이 그 사람 자신의 몸에 먼저 닿는 만큼의 여유 (m)
FORGET = 0.6           # 이만큼 안 보였으면 속도를 다시 0 에서 시작한다 (s)
SMOOTH = 0.5           # 속도를 고르게 하는 비율 (새 값의 몫)


class PeopleTracker:
    def __init__(self, scene: Scene, robot=None):
        self.scene = scene
        self.robot = robot or scene.robot
        m = scene.model
        self.site = self.robot.lidar.site_id
        self.base = m.body(self.robot.base_body).id
        # (추적 번호, body) : 서 있거나 걷는 사람만
        self.people = [(i + 1, m.body(p.name).id) for i, p in enumerate(scene.scenario.people) if not p.lying]
        self._group = np.array([1, 0, 0, 0, 0, 0], dtype=np.uint8)
        self._geomid = np.zeros(1, dtype=np.int32)
        self._last: dict[int, tuple[float, np.ndarray, np.ndarray]] = {}      # 번호 → (본 때, 자리, 속도)
        self.visible: list[CMover] = []

    def reset(self):
        self._last.clear()
        self.visible = []

    def _sees(self, data: mujoco.MjData, origin: np.ndarray, point: np.ndarray) -> bool:
        d = point - origin
        dist = float(np.linalg.norm(d))
        if dist < 1e-6:
            return True
        hit = mujoco.mj_ray(self.scene.model, data, origin, d / dist, self._group, 1, self.base, self._geomid)
        return hit < 0 or hit >= dist - SLACK

    def update(self, data: mujoco.MjData) -> list[CMover]:
        """지금 보이는 사람들 (임무 코어의 set_people 에 그대로 넘긴다)."""
        origin = data.site_xpos[self.site].copy()
        feet_z = float(self.robot.base_pos(data)[2]) - 0.3
        now = float(data.time)
        out = []
        for track, body in self.people:
            p = data.xpos[body]
            if abs(p[0] - origin[0]) > RANGE or abs(p[1] - origin[1]) > RANGE or abs(p[2] - feet_z) > LEVEL:
                continue
            if np.linalg.norm(p[:2] - origin[:2]) > RANGE:
                continue
            if not (self._sees(data, origin, p + (0.0, 0.0, CHEST)) or self._sees(data, origin, p + (0.0, 0.0, HIP))):
                continue
            pos = np.array(p, dtype=float)
            vel = np.zeros(2)
            last = self._last.get(track)
            if last is not None and 1e-6 < now - last[0] < FORGET:
                raw = (pos[:2] - last[1][:2]) / (now - last[0])
                vel = SMOOTH * raw + (1 - SMOOTH) * last[2]
            self._last[track] = (now, pos, vel)
            out.append(CMover(track, 0, float(pos[0]), float(pos[1]), float(pos[2]), float(vel[0]), float(vel[1])))
        self.visible = out
        return out
