"""Filament(PBR) 렌더러로 창 없이 그림을 만든다.

MuJoCo 4 의 mujoco.mjrf 를 쓴다. 고전 OpenGL 렌더러(mujoco.Renderer)와 달리 금속성 · 거칠기 재질,
부드러운 그림자, 주변광 차폐, 블룸, 톤매핑이 들어간다. 로봇 카메라 영상과 미리보기 그림에 쓴다.
"""

from __future__ import annotations

import subprocess
from pathlib import Path

import mujoco
import numpy as np
from mujoco import mjrf
from mujoco.rendering.filament import model_scene, renderer

from .scene import sync_world_geoms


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
        sync_world_geoms(self.model, data)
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


class LampShadows:
    """천장등 그림자를 보는 곳 가까이에만 준다.

    그림자를 만드는 점광원은 하나하나가 비싸고(여섯 방향 그림자 지도), Filament 가 한 번에 다룰 수 있는 수에도
    한도가 있다. 10층 건물에는 천장등이 130개쯤 있으므로, 보는 곳에서 가까운 count 개만 그림자를 켠다.
    같은 층의 등을 먼저 고르도록 높이 차이에는 큰 가중치를 준다. `light_castshadow` 는 실행 중에 바꿔도 반영된다.
    """

    def __init__(self, model: mujoco.MjModel, count: int = 4, tag: str = "_lamp_"):
        self.model, self.count = model, count
        self.ids = np.array([i for i in range(model.nlight) if tag in model.light(i).name], dtype=int)
        self._chosen = None

    def focus(self, point) -> None:
        """point(세계 좌표) 가까이의 등에만 그림자를 켠다."""
        if not len(self.ids) or self.count <= 0:
            return
        d = self.model.light_pos[self.ids] - np.asarray(point, dtype=float)
        d[:, 2] *= 6.0
        chosen = self.ids[np.argsort(np.einsum("ij,ij->i", d, d))[:self.count]]
        key = tuple(sorted(chosen))
        if key != self._chosen:
            self._chosen = key
            self.model.light_castshadow[self.ids] = 0
            self.model.light_castshadow[chosen] = 1


def free_camera(lookat, distance: float, azimuth: float, elevation: float) -> mujoco.MjvCamera:
    cam = mujoco.MjvCamera()
    cam.lookat[:] = lookat
    cam.distance, cam.azimuth, cam.elevation = distance, azimuth, elevation
    return cam


class ChaseVideo:
    """추적 카메라 영상을 mp4 로 저장한다 (ffmpeg 필요). 물리 스텝마다 maybe_frame(data) 를 부른다.

    speed 가 4 면 모의 시간 4 초가 영상 1 초가 된다 (빨리 감기).
    """

    def __init__(self, scene, path: Path | str, width: int = 960, height: int = 540, fps: int = 30,
                 camera: str | None = None, speed: float = 1.0):
        self.scene, self.fps, self.speed = scene, fps, speed
        self.camera = camera or scene.chase.name
        self.renderer = FilamentRenderer(scene.model, width, height)
        self.proc = subprocess.Popen(
            ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{width}x{height}",
             "-r", str(fps), "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "23", str(path)],
            stdin=subprocess.PIPE)
        self.next_t = 0.0

    def maybe_frame(self, data: mujoco.MjData):
        if data.time + 1e-9 < self.next_t:
            return
        self.next_t += self.speed / self.fps
        self.scene.chase.update(data)
        self.proc.stdin.write(self.renderer.render(data, self.camera).tobytes())

    def close(self):
        self.proc.stdin.close()
        self.proc.wait()
        self.renderer.close()
