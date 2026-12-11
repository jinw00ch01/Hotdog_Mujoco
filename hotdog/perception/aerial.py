"""드론 카메라로 건물 밖에서 불 · 연기 · 사람을 찾는다.

Body 카메라 감지기(camera.py)와 같은 방식이다: 물체를 가려내는 일은 시뮬레이터의 세그멘테이션 그림에 맡기고,
위치는 찍힌 픽셀을 세계 좌표로 되쏘아 계산한다. 다른 점은

- 카메라가 둘이다. 앞 카메라로 남쪽 유리 외벽 너머 실내를 보고, 아래 카메라로 옥상 위를 본다.
- 유리는 빼고 그린다. 세그멘테이션은 반투명한 것도 불투명하게 그리므로, 그대로 두면 유리벽만 찍힌다.
- 층은 본 것의 높이로 정한다 (Body 카메라는 로봇이 있는 층의 것만 믿는다).
- 창밖으로 새는 연기도 본다. 외벽을 따라 두 층쯤 올라가므로 층은 맨 아래 높이로 정하고, 아래쪽이 그림 밖으로
  잘렸으면 층을 0(모름)으로 둔다.
"""

from __future__ import annotations

import mujoco
import numpy as np

from ..mission.core import FIRE, PERSON, SMOKE
from ..scene import Scene
from .camera import CameraDetector, Seen

WIDTH, HEIGHT = 960, 540
MIN_PIXELS = {FIRE: 30, SMOKE: 300, PERSON: 40}        # 이보다 적게 찍히면 못 본 것으로 친다
MAX_RANGE = {FIRE: 30.0, SMOKE: 30.0, PERSON: 22.0}    # 이보다 멀면 믿지 않는다 (m)
EDGE = 3                                               # 상자가 그림 가장자리에 이만큼 붙으면 잘린 것으로 본다 (픽셀)


class AerialDetector(CameraDetector):
    def __init__(self, scene: Scene, width: int = WIDTH, height: int = HEIGHT):
        if scene.drone is None:
            raise ValueError("드론이 없는 장면입니다 (make_scene(drone=True))")
        super().__init__(scene, width, height, camera=scene.drone.front_cam)
        m = scene.model
        self.cams = [(name, m.camera(name).id) for name in (scene.drone.front_cam, scene.drone.down_cam)]
        glass = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_MATERIAL, "glass")
        see_through = np.nonzero((m.geom_matid == glass) & (m.geom_bodyid == 0))[0] if glass >= 0 else np.zeros(0, int)
        self._hide = np.concatenate([self._water, see_through]).astype(int)
        self._plumes = set()
        for p in scene.scenario.plumes:
            self._add(SMOKE, p.name, [f"{p.name}_puff{k}" for k in range(32)])
            self._plumes.add(p.name)

    def observe(self, data: mujoco.MjData, cameras=None) -> list[Seen]:
        """지금 드론의 카메라에 보이는 불 · 연기 · 사람. cameras: 볼 카메라 이름들 (없으면 앞 · 아래 둘 다)."""
        cfg = self.scene.cfg
        H = cfg.floor_height
        self.frames += 1
        out: list[Seen] = []
        for cam_name, cam in self.cams:
            if cameras is not None and cam_name not in cameras:
                continue
            for k, p, box, count, pos in self._visible(data, cam, self._hide, MIN_PIXELS):
                kind, name = self.kinds[k], self.names[k]
                dist = float(np.median(np.linalg.norm(p - pos, axis=1)))
                if dist > MAX_RANGE[kind]:
                    continue
                x, y, size = self._locate(kind, p, pos)
                z = float(np.median(p[:, 2]))
                outside = name in self._plumes
                if outside:
                    z = float(np.percentile(p[:, 2], 3))            # 연기가 새어 나오는 높이
                    cut = box[3] >= self.height - EDGE
                    floor = 0 if cut else int(np.clip(z // H + 1, 1, cfg.floors))
                else:
                    floor = int(np.clip((z + 0.05) // H + 1, 1, cfg.roof_level))
                out.append(Seen(kind, name, x, y, z, size, box, count, dist, floor, cam_name, outside,
                                self.tracks[k]))
                self.seen.add(name)
        self.last = out
        return out

    def image(self, data: mujoco.MjData, camera: str | None = None) -> np.ndarray:
        """드론 카메라의 컬러 그림 (H, W, 3). camera 를 주지 않으면 앞 카메라."""
        from ..render import FilamentRenderer

        if self._color is None:
            self._color = FilamentRenderer(self.scene.model, self.width, self.height)
        return self._color.render(data, camera or self.cam_name)
