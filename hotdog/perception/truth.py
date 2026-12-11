"""정답 기반 감지기 (카메라 인식을 대신하는 자리 채움).

정면 Body 카메라의 시야각과 거리, 벽과 가구에 가리는지만 따져서, 카메라에 보일 만한 불 · 연기 · 사람을
정답 위치 그대로 알려 준다. 그림을 그리지 않으므로 빠르다. 실제 카메라 영상으로 찾는 감지기
(hotdog/perception/camera.py)와 같은 모양의 결과를 낸다.
"""

from __future__ import annotations

import math

import mujoco
import numpy as np

from ..mission.core import FIRE, PERSON, SMOKE, Detection
from ..scene import Scene
from ..world.firefield import FireField

ASPECT = 16 / 9
FIRE_RANGE, PERSON_RANGE, SMOKE_RANGE = 8.0, 6.0, 7.0      # m
FIRE_FOOTPRINT = 0.62          # 불 크기 1 일 때 바닥의 그을음 반지름 (hazards.py)
PERSON_LYING, PERSON_STANDING = 0.95, 0.35                  # 사람이 바닥에서 차지하는 반지름 (m)


class TruthDetector:
    def __init__(self, scene: Scene, fires: FireField | None = None):
        self.scene, self.fires = scene, fires
        m = scene.model
        self.cam = m.camera(scene.robot.body_cam).id
        self.half_v = math.radians(float(m.cam_fovy[self.cam])) / 2
        self.half_h = math.atan(math.tan(self.half_v) * ASPECT)
        self.base = m.body(scene.robot.base_body).id
        self._group = np.array([1, 0, 0, 0, 0, 0], dtype=np.uint8)
        self._geomid = np.zeros(1, dtype=np.int32)
        cfg = scene.cfg
        ceiling = cfg.floor_height - cfg.slab
        # (종류, 이름, 층, 볼 점들(세계 좌표), 크기, 거리 한도, 자기 몸에 가리는 여유)
        self.targets = []
        for f in scene.scenario.fires:
            z = cfg.floor_z(f.floor) + f.dz
            pts = [(f.x, f.y, z + 0.4 * f.scale), (f.x, f.y, z + 0.9 * f.scale)]
            self.targets.append((FIRE, f.name, f.floor, np.array(pts), FIRE_FOOTPRINT * f.scale, FIRE_RANGE, 0.05))
        for s in scene.scenario.smokes:
            z = cfg.floor_z(s.floor) + s.dz
            pts = [(s.x, s.y, z + ceiling - 0.4)]
            self.targets.append((SMOKE, s.name, s.floor, np.array(pts), s.radius, SMOKE_RANGE, 0.05))
        # 사람은 걸어 다닐 수 있으므로 볼 때마다 지금 자리를 읽는다: (이름, 추적 번호, body, 볼 높이들, 크기)
        self.people = []
        for i, p in enumerate(scene.scenario.people):
            heights = (0.3,) if p.lying else (0.3, 1.2)
            size = PERSON_LYING if p.lying else PERSON_STANDING
            self.people.append((p.name, i + 1, m.body(p.name).id, heights, size, not p.lying))
        self.seen: set[str] = set()         # 지금까지 한 번이라도 감지된 것의 이름

    def visible(self, data: mujoco.MjData, point: np.ndarray, max_range: float, slack: float) -> bool:
        pos = data.cam_xpos[self.cam]
        rot = data.cam_xmat[self.cam].reshape(3, 3)
        d = point - pos
        dist = float(np.linalg.norm(d))
        if dist > max_range or dist < 1e-6:
            return False
        local = rot.T @ d                  # 카메라는 자기 -z 를 보고, x 가 오른쪽, y 가 위
        if local[2] >= 0:
            return False
        if abs(math.atan2(local[0], -local[2])) > self.half_h or abs(math.atan2(local[1], -local[2])) > self.half_v:
            return False
        hit = mujoco.mj_ray(self.scene.model, data, pos, d / dist, self._group, 1, self.base, self._geomid)
        return hit < 0 or hit >= dist - slack

    def detect(self, data: mujoco.MjData) -> list[Detection]:
        cfg = self.scene.cfg
        z = self.scene.robot.base_pos(data)[2]
        floor = int(np.clip(round((z - 0.3) / cfg.floor_height) + 1, 1, cfg.floors))
        out = []
        for kind, name, tfloor, pts, size, max_range, slack in self.targets:
            if tfloor != floor:
                continue
            if kind == FIRE and self.fires is not None and not self.fires.burning(name):
                continue
            if any(self.visible(data, p, max_range, slack) for p in pts):
                out.append(Detection(kind, float(pts[0][0]), float(pts[0][1]), float(pts[0][2]), size))
                self.seen.add(name)
        z0 = cfg.floor_z(floor)
        cam = data.cam_xpos[self.cam]
        for name, track, body, heights, size, upright in self.people:
            feet = data.xpos[body]                       # 사람 body 의 원점은 발 자리다
            if not (z0 - 0.5 < feet[2] < z0 + 1.35) or abs(feet[0] - cam[0]) + abs(feet[1] - cam[1]) > 2 * PERSON_RANGE:
                continue                                 # 다른 층에 있거나 (계단을 반 층 넘게 올라간 사람도) 너무 멀다
            pts = [feet + (0.0, 0.0, h) for h in heights]
            if any(self.visible(data, p, PERSON_RANGE, 0.45) for p in pts):
                out.append(Detection(PERSON, float(feet[0]), float(feet[1]), float(feet[2] + 0.3), size, track,
                                     upright))
                self.seen.add(name)
        return out
