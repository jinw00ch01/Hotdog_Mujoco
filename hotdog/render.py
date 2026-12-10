"""Filament(PBR) 렌더러로 창 없이 그림을 만든다.

MuJoCo 4 의 mujoco.mjrf 를 쓴다. 고전 OpenGL 렌더러(mujoco.Renderer)와 달리 금속성 · 거칠기 재질,
부드러운 그림자, 주변광 차폐, 블룸, 톤매핑이 들어간다. 로봇 카메라 영상과 미리보기 그림에 쓴다.
"""

from __future__ import annotations

import mujoco
import numpy as np
from mujoco import mjrf
from mujoco.rendering.filament import model_scene, renderer


class FilamentRenderer:
    def __init__(self, model: mujoco.MjModel, width: int = 1280, height: int = 720):
        self.model = model
        self._ctx = mjrf.Context(mjrf.ContextConfig())
        self._renderer = renderer.Renderer(self._ctx)
        self._scene = model_scene.ModelScene(self._ctx, model, self._renderer.scene("main"))
        self.resize(width, height)

    def resize(self, width: int, height: int):
        self.width, self.height = width, height
        self._pixels = np.empty((height, width, 3), dtype=np.uint8)
        self._renderer.target("out", self._pixels)

    def render(self, data: mujoco.MjData, camera: str | int | mujoco.MjvCamera) -> np.ndarray:
        """camera: 모델 카메라 이름/번호 또는 자유 카메라(MjvCamera). (H, W, 3) uint8 복사본을 돌려준다."""
        if not isinstance(camera, mujoco.MjvCamera):
            cam_id = self.model.camera(camera).id
            camera = mujoco.MjvCamera()
            camera.type = int(mujoco.mjtCamera.mjCAMERA_FIXED)
            camera.fixedcamid = cam_id
        self._scene.update(data)
        view = renderer.View(scene="main", target="out",
                             camera=mujoco.mjv_camera2GLCamera(self.model, data, camera))
        self._renderer.render([view])
        return self._pixels.copy()

    def close(self):
        """Filament 자원을 만든 순서의 반대로 놓아 준다 (프로세스가 끝나기 전에 불러야 한다)."""
        self._scene = None
        self._renderer = None
        self._ctx = None


def free_camera(lookat, distance: float, azimuth: float, elevation: float) -> mujoco.MjvCamera:
    cam = mujoco.MjvCamera()
    cam.lookat[:] = lookat
    cam.distance, cam.azimuth, cam.elevation = distance, azimuth, elevation
    return cam
