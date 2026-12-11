"""Body 카메라 영상으로 불 · 연기 · 사람을 찾는다.

정면 Body 카메라를 깊이 카메라(RGB-D)로 보고, 물체를 가려내는 일은 시뮬레이터의 세그멘테이션 그림에 맡긴다.
정답 감지기(truth.py)와 달리 실제로 그려진 그림에서 출발하므로

- 화면에 일정 픽셀 넘게 찍힌 것만 감지된다 (멀거나, 거의 가렸거나, 다 꺼져 불꽃이 사라진 불은 안 보인다),
- 위치는 정답이 아니라 찍힌 픽셀의 깊이를 세계 좌표로 되쏘아 계산한다 (보이는 면만 보므로 오차가 있다),
- 크기도 그림에서 잰다.

깊이는 그 픽셀에 찍힌 도형까지의 광선 거리다 (mju_rayGeom). Filament 의 깊이 그림과 같은 값인데, 세그멘테이션과
깊이를 번갈아 그리면 느려서(render.py 의 SegmentationRenderer 설명) 찍힌 픽셀 몇백 개에 대해서만 직접 계산한다.

결과의 모양은 정답 감지기와 같아서 임무 쪽은 어느 것을 쓰는지 모른다.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import mujoco
import numpy as np

from ..mission.core import FIRE, PERSON, SMOKE, Detection
from ..render import FilamentRenderer, SegmentationRenderer
from ..scene import Scene, all_water_geoms
from ..world.hazards import flame_names, person_bodies, smoke_names

WIDTH, HEIGHT = 640, 360
MIN_PIXELS = {FIRE: 40, SMOKE: 1000, PERSON: 80}       # 이보다 적게 찍히면 못 본 것으로 친다
SMOKE_MIN_SIZE = 1.0                                   # 연기는 이만큼(반지름, m)은 보여야 위치를 믿는다
MAX_RANGE = {FIRE: 10.0, SMOKE: 9.0, PERSON: 8.0}      # 이보다 멀면 믿지 않는다 (m)
SAMPLES = 300                                          # 개체 하나에서 깊이를 재는 픽셀 수
UPRIGHT_HEIGHT = 0.9                                   # 사람의 보이는 부분이 바닥에서 이만큼 넘게 올라와 있으면 서 있는 사람이다 (m)
LABELS = {FIRE: "FIRE", SMOKE: "SMOKE", PERSON: "PERSON"}
COLORS = {FIRE: (255, 70, 40), SMOKE: (170, 170, 180), PERSON: (60, 150, 255)}


@dataclass
class Seen:
    """그림 한 장에서 찾은 것 하나."""
    kind: int
    name: str                          # 세그멘테이션이 알려 준 개체 이름 (평가용. 임무에는 넘기지 않는다)
    x: float
    y: float
    z: float
    size: float                        # 바닥에서 차지하는 반지름 (m)
    box: tuple[int, int, int, int]     # 그림 안의 상자 (왼쪽, 위, 오른쪽, 아래 픽셀)
    pixels: int
    distance: float                    # 카메라에서의 거리 (m)
    floor: int = 0                     # 있는 층 (옥상은 꼭대기 층 + 1)
    camera: str = ""                   # 찍은 카메라 이름
    outside: bool = False              # 건물 밖에 있는 것 (창밖으로 새는 연기)
    track: int = 0                     # 사람: 같은 사람이면 같은 번호 (아래 CameraDetector 설명)
    upright: bool = False              # 사람: 서 있거나 걷는 사람 (보이는 부분이 바닥에서 UPRIGHT_HEIGHT 넘게 올라와 있다)

    def detection(self) -> Detection:
        return Detection(self.kind, self.x, self.y, self.z, self.size, self.track, self.upright)


class CameraDetector:
    """사람에게는 추적 번호를 붙인다: 걸어 다니는 사람을 다른 곳에서 다시 보아도 같은 사람으로 세기 위한 것이다.
    번호는 세그멘테이션이 알려 준 개체에서 그대로 나온다 (얼굴 · 옷으로 같은 사람을 알아보는 재식별을 대신하는 자리 채움).
    """

    def __init__(self, scene: Scene, width: int = WIDTH, height: int = HEIGHT, camera: str | None = None):
        self.scene, self.width, self.height = scene, width, height
        m = scene.model
        self.renderer = SegmentationRenderer(m, width, height)
        self._water = all_water_geoms(m)            # 물 구슬과 김은 뒤가 비쳐 보이는 것이라 세그멘테이션에서 뺀다
        self._color: FilamentRenderer | None = None             # 컬러 그림은 달라고 할 때만 만든다
        self.cam_name = camera or scene.robot.body_cam
        self.cam = m.camera(self.cam_name).id
        # geom 번호 → 개체 번호 (불꽃 · 연기 · 사람이 아니면 -1). 맨 앞 칸은 "아무것도 없음"(-1) 자리다.
        self.kinds: list[int] = []
        self.names: list[str] = []
        self.tracks: list[int] = []
        self._lut = np.full(m.ngeom + 1, -1, dtype=np.int32)
        sc = scene.scenario
        for f in sc.fires:              # 불꽃과 잉걸불만 불로 친다 (그을음 자국은 꺼진 뒤에도 남는다)
            self._add(FIRE, f.name, flame_names(f))
        for s in sc.smokes:
            self._add(SMOKE, s.name, smoke_names(s))
        for i, p in enumerate(sc.people):       # 걷는 사람은 몸통과 팔다리가 따로 된 body 다
            bodies = person_bodies(m, p.name)
            self._add(PERSON, p.name, [m.geom(g).name for g in range(m.ngeom) if m.geom_bodyid[g] in bodies], i + 1)
        self.last: list[Seen] = []          # 가장 최근 그림에서 찾은 것들
        self.seen: set[str] = set()         # 지금까지 한 번이라도 감지된 것의 이름
        self.frames = 0

    def _add(self, kind: int, name: str, geoms: list[str], track: int = 0):
        m = self.scene.model
        index = len(self.kinds)
        self.kinds.append(kind)
        self.names.append(name)
        self.tracks.append(track)
        for g in geoms:
            gid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, g)
            if gid >= 0:
                self._lut[gid + 1] = index

    def close(self):
        for r in (self.renderer, self._color):
            if r is not None:
                r.close()
        self.renderer = self._color = None

    # --- 그림에서 찾기 ---------------------------------------------------------
    def _visible(self, data: mujoco.MjData, cam: int, hide: np.ndarray, min_pixels: dict[int, int]):
        """카메라 cam 에 찍힌 개체마다 (개체 번호, 보이는 면의 점들 (N, 3), 그림 속 상자, 픽셀 수, 카메라 자리)."""
        W, H = self.width, self.height
        m = self.scene.model
        f = (H / 2) / math.tan(math.radians(float(m.cam_fovy[cam])) / 2)        # 초점 거리 (픽셀)
        ids = self.renderer.render(data, cam, hide=hide)
        inst = self._lut[ids + 1]
        vv, uu = np.nonzero(inst >= 0)
        if not len(vv):
            return
        ii = inst[vv, uu]
        pos = data.cam_xpos[cam].copy()
        rot = data.cam_xmat[cam].reshape(3, 3)        # 카메라는 자기 -z 를 보고, x 가 오른쪽, y 가 위
        counts = np.bincount(ii, minlength=len(self.kinds))
        for k in np.nonzero(counts)[0]:
            if counts[k] < min_pixels[self.kinds[k]]:
                continue
            sel = np.nonzero(ii == k)[0]
            us, vs = uu[sel], vv[sel]
            pick = sel[np.linspace(0, len(sel) - 1, min(len(sel), SAMPLES)).astype(int)]
            # 고른 픽셀을 지나는 광선과 그 픽셀에 찍힌 도형이 만나는 점
            rays = np.stack([(uu[pick] + 0.5 - W / 2) / f, -(vv[pick] + 0.5 - H / 2) / f, -np.ones(len(pick))], 1)
            rays = (rays / np.linalg.norm(rays, axis=1, keepdims=True)) @ rot.T
            p = []
            for ray, g in zip(rays, ids[vv[pick], uu[pick]]):
                t = mujoco.mju_rayGeom(data.geom_xpos[g], data.geom_xmat[g], m.geom_size[g], pos, ray,
                                       int(m.geom_type[g]))
                if t > 0:
                    p.append(pos + t * ray)
            if len(p) < 8:
                continue
            box = (int(us.min()), int(vs.min()), int(us.max()) + 1, int(vs.max()) + 1)
            yield int(k), np.array(p), box, int(counts[k]), pos

    def observe(self, data: mujoco.MjData) -> list[Seen]:
        """지금 Body 카메라에 보이는 불 · 연기 · 사람."""
        cfg = self.scene.cfg
        base_z = self.scene.robot.base_pos(data)[2]
        floor = int(np.clip(round((base_z - 0.3) / cfg.floor_height) + 1, 1, cfg.roof_level))
        z0 = cfg.floor_z(floor)
        self.frames += 1
        out: list[Seen] = []
        for k, p, box, count, pos in self._visible(data, self.cam, self._water, MIN_PIXELS):
            kind = self.kinds[k]
            dist = float(np.median(np.linalg.norm(p - pos, axis=1)))
            zmid = float(np.median(p[:, 2]))
            if dist > MAX_RANGE[kind] or not (z0 - 0.3 < zmid < z0 + cfg.floor_height):
                continue                # 너무 멀거나, 계단실 너머로 보이는 다른 층의 것
            x, y, size = self._locate(kind, p, pos)
            if kind == SMOKE and size < SMOKE_MIN_SIZE:
                continue                # 문틈으로 귀퉁이만 보인 연기는 중심을 알 수 없다
            upright = kind == PERSON and float(np.percentile(p[:, 2], 98)) > z0 + UPRIGHT_HEIGHT
            out.append(Seen(kind, self.names[k], x, y, zmid, size, box, count, dist, floor, self.cam_name,
                            track=self.tracks[k], upright=upright))
            self.seen.add(self.names[k])
        self.last = out
        return out

    @staticmethod
    def _locate(kind: int, p: np.ndarray, cam_pos: np.ndarray) -> tuple[float, float, float]:
        """보이는 면의 점들(세계 좌표)로 바닥 위치와 반지름을 어림한다."""
        if kind == FIRE:
            # 불꽃은 둥근 덩어리라 보이는 앞면이 중심보다 카메라 쪽에 있다. 가로 폭을 재서 그만큼 뒤로 민다
            # (공이라면 보이는 면의 평균 깊이는 중심보다 반지름의 2/3, 곧 폭의 1/3 만큼 앞이다).
            c = np.median(p[:, :2], axis=0)
            view = c - cam_pos[:2]
            view /= max(float(np.linalg.norm(view)), 1e-6)
            side = p[:, :2] @ np.array([-view[1], view[0]])
            width = float(np.percentile(side, 97) - np.percentile(side, 3))
            c = c + view * (width / 3)
            return float(c[0]), float(c[1]), float(np.clip(0.85 * width, 0.3, 2.4))
        lo, hi = np.percentile(p[:, :2], 2, axis=0), np.percentile(p[:, :2], 98, axis=0)
        c = (lo + hi) / 2
        half = 0.5 * float(np.linalg.norm(hi - lo))
        if kind == PERSON:
            return float(c[0]), float(c[1]), float(np.clip(half, 0.35, 1.0))
        return float(c[0]), float(c[1]), float(np.clip(half, 0.5, 3.0))

    def detect(self, data: mujoco.MjData) -> list[Detection]:
        return [s.detection() for s in self.observe(data)]

    # --- 보여 주기 -------------------------------------------------------------
    def image(self, data: mujoco.MjData) -> np.ndarray:
        """Body 카메라의 컬러 그림 (H, W, 3). 감지에 쓰는 그림과 크기가 같다."""
        if self._color is None:
            self._color = FilamentRenderer(self.scene.model, self.width, self.height)
        return self._color.render(data, self.cam)


def annotate(rgb: np.ndarray, seen: list[Seen], scale: float = 1.0, shift: float = 0.0):
    """컬러 그림 위에 감지 상자와 이름 · 거리를 그린 PIL 그림.

    그림이 감지에 쓴 것과 크기가 다르면 scale(배율)과 shift(가로로 미는 픽셀)로 맞춘다. 세로 시야각이 같으면
    scale = 그림 높이 / 감지 높이, shift = (그림 폭 - 감지 폭 * scale) / 2 이다 (fit 참고).
    """
    from PIL import Image, ImageDraw

    im = Image.fromarray(rgb)
    dr = ImageDraw.Draw(im)
    for s in sorted(seen, key=lambda s: -s.distance):
        color = COLORS[s.kind]
        x0, y0, x1, y1 = (s.box[0] * scale + shift, s.box[1] * scale, s.box[2] * scale + shift, s.box[3] * scale)
        dr.rectangle([x0, y0, x1, y1], outline=color, width=2)
        text = f"{LABELS[s.kind]} {s.distance:.1f}m"
        tw = dr.textlength(text) + 6
        if s.kind == SMOKE:                 # 연기 상자는 크고 불 상자와 겹치기 쉬워 이름을 안쪽 위에 단다
            top = y0
        else:
            top = y0 - 13 if y0 >= 13 else y1
        dr.rectangle([x0, top, x0 + tw, top + 13], fill=color)
        dr.text((x0 + 3, top + 1), text, fill=(0, 0, 0))
    return im


def fit(width: int, height: int, detector_height: int = HEIGHT, detector_width: int = WIDTH) -> tuple[float, float]:
    """세로 시야각이 같은 (width, height) 그림에 감지 상자를 옮길 때의 (scale, shift)."""
    scale = height / detector_height
    return scale, (width - detector_width * scale) / 2
