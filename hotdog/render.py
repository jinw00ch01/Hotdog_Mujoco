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

    def render(self, data: mujoco.MjData, camera: str | int | mujoco.MjvCamera, update: bool = True) -> np.ndarray:
        """camera: 모델 카메라 이름/번호 또는 자유 카메라(MjvCamera). (H, W, 3) uint8 복사본을 돌려준다.

        update=False 면 장면을 다시 읽지 않고 직전 render() 때의 장면을 다른 카메라로 한 번 더 그린다
        (같은 순간을 여러 카메라로 찍을 때 장면을 읽는 시간을 아낀다).
        """
        if not isinstance(camera, mujoco.MjvCamera):
            cam_id = self.model.camera(camera).id
            camera = mujoco.MjvCamera()
            camera.type = int(mujoco.mjtCamera.mjCAMERA_FIXED)
            camera.fixedcamid = cam_id
        if update:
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


class SegmentationRenderer:
    """픽셀마다 어떤 geom 이 찍혔는지 그린다 (세그멘테이션). 반투명한 것도 불투명하게 그려진다.

    FilamentRenderer 와 따로 둔다. 한 장면에서 그리는 방식을 바꾸면 재질을 모두 다시 만드느라 한 번에 0.2초쯤 걸리기
    때문이다 (컬러와 번갈아 그리면 매번 그렇다). 방식을 고정해 두면 640x360 한 장에 5 ms 쯤이다.
    """

    def __init__(self, model: mujoco.MjModel, width: int = 640, height: int = 360):
        self.model, self.width, self.height = model, width, height
        self._ctx = mjrf.Context(mjrf.ContextConfig())
        self._renderer = renderer.Renderer(self._ctx)
        self._scene = model_scene.ModelScene(self._ctx, model, self._renderer.scene("main"))
        self._pixels = np.empty((height, width, 4), dtype=np.uint8)
        self._renderer.target("out", self._pixels, mjrf.PixelFormat.PIXEL_FORMAT_RGBA8)
        self._camera = mujoco.MjvCamera()
        self._camera.type = int(mujoco.mjtCamera.mjCAMERA_FIXED)

    def render(self, data: mujoco.MjData, camera: str | int, hide: np.ndarray | None = None) -> np.ndarray:
        """모델 카메라에서 본 (H, W) int32 geom 번호. geom 이 아닌 것이 찍혔거나 아무것도 없으면 -1.

        hide: 이 그림에서 뺄 geom 번호들 (세계에 고정된 것만). 세그멘테이션은 반투명한 것도 불투명하게 그리므로,
        물 구슬처럼 실제 카메라라면 뒤가 비쳐 보일 것은 빼고 그린다.
        """
        self._camera.fixedcamid = self.model.camera(camera).id
        sync_world_geoms(self.model, data)
        if hide is not None and len(hide):
            kept = data.geom_xpos[hide].copy()
            data.geom_xpos[hide, 2] = -1000.0
            self._scene.update(data)
            data.geom_xpos[hide] = kept
        else:
            self._scene.update(data)
        view = renderer.View(scene="main", target="out",
                             camera=mujoco.mjv_camera2GLCamera(self.model, data, self._camera),
                             draw_mode=mjrf.DrawMode.DRAW_MODE_SEGMENTATION_BY_ID,
                             post_processing=False, reflections=False, shadows=False, skybox=False, haze=False)
        self._renderer.render([view])
        px = self._pixels.astype(np.int32)
        ids = px[..., 0] + (px[..., 1] << 8) + (px[..., 2] << 16) - 1          # 색 = geom 번호 + 1
        ids[ids >= self.model.ngeom] = -1
        return ids

    def close(self):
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

    speed 가 1 이면 실제 속도다. 4 면 모의 시간 4 초가 영상 1 초가 되고(빨리 감기), 헷갈리지 않게 화면 구석에
    "x4" 라고 적는다.

    split 이면 장면의 모든 로봇의 추적 카메라를 가로로 나란히 붙이고 칸마다 로봇 이름을 적는다.
    """

    def __init__(self, scene, path: Path | str, width: int = 960, height: int = 540, fps: int = 30,
                 camera: str | None = None, speed: float = 1.0, split: bool = False):
        self.scene, self.fps, self.speed = scene, fps, speed
        self.camera = camera or scene.chase.name
        self.views = [scene.view(i) for i in range(len(scene.robots))] if split and len(scene.robots) > 1 else []
        n = max(len(self.views), 1)
        width = width // n // 2 * 2 * n                      # 칸 폭은 짝수 (x264)
        self.renderer = FilamentRenderer(scene.model, width // n, height)
        self.proc = subprocess.Popen(
            ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{width}x{height}",
             "-r", str(fps), "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "23", str(path)],
            stdin=subprocess.PIPE)
        self.next_t = 0.0

    def maybe_frame(self, data: mujoco.MjData):
        if data.time + 1e-9 < self.next_t:
            return
        self.next_t += self.speed / self.fps
        if self.views:
            from PIL import Image, ImageDraw

            tiles = []
            for v in self.views:
                v.chase.update(data)
                im = Image.fromarray(self.renderer.render(data, v.chase.name))
                dr = ImageDraw.Draw(im)
                dr.rectangle([8, 8, 14 + dr.textlength(v.name) + 6, 26], fill=(0, 0, 0))
                dr.text((14, 11), v.name, fill=(255, 255, 255))
                tiles.append(np.asarray(im))
            frame = np.concatenate(tiles, axis=1)
        else:
            self.scene.chase.update(data)
            frame = self.renderer.render(data, self.camera)
        if abs(self.speed - 1.0) > 1e-6:
            from PIL import Image, ImageDraw

            im = Image.fromarray(frame)
            dr = ImageDraw.Draw(im)
            text = f"x{self.speed:g} speed"
            w = dr.textlength(text) + 12
            dr.rectangle([im.width - w - 8, 8, im.width - 8, 26], fill=(0, 0, 0))
            dr.text((im.width - w - 2, 11), text, fill=(255, 255, 255))
            frame = np.asarray(im)
        self.proc.stdin.write(frame.tobytes())

    def close(self):
        self.proc.stdin.close()
        self.proc.wait()
        self.renderer.close()
