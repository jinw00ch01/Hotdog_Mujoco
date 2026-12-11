"""절차적 텍스처: 내려받는 파일 없이 numpy 로 만든다.

모든 텍스처는 이어 붙여도 경계가 보이지 않게(주기적으로) 만든다. 처음 한 번 만들어
build/textures/ 에 PNG 로 저장하고 그다음부터는 그대로 쓴다.
"""

from __future__ import annotations

import os
from pathlib import Path

import numpy as np
from PIL import Image

TEXTURE_DIR = Path(__file__).resolve().parents[2] / "build" / "textures"
VERSION = "5"          # 생성 코드를 바꾸면 올려서 다시 만들게 한다
N = 512


def _noise(rng, scale: float, n: int = N) -> np.ndarray:
    """주기적인 부드러운 잡음, 값 범위 0~1. scale 이 클수록 무늬가 굵다."""
    spec = np.fft.fft2(rng.standard_normal((n, n)))
    fx = np.fft.fftfreq(n)[:, None]
    fy = np.fft.fftfreq(n)[None, :]
    spec *= np.exp(-(fx ** 2 + fy ** 2) * (scale * n) ** 2 / 2)
    out = np.fft.ifft2(spec).real
    out -= out.min()
    return out / max(out.max(), 1e-9)


def _fbm(rng, scales=(0.08, 0.03, 0.01), weights=(0.6, 0.3, 0.1)) -> np.ndarray:
    return sum(w * _noise(rng, s) for s, w in zip(scales, weights))


def _rgb(base, variation: np.ndarray, amount: float) -> np.ndarray:
    """기본색에 밝기 변화를 입힌 (N, N, 3) uint8."""
    img = np.asarray(base, float)[None, None, :] * (1 + amount * (variation[..., None] - 0.5) * 2)
    return np.clip(img, 0, 255).astype(np.uint8)


def _grid_lines(cells: int, width: int, offset_rows: bool = False) -> np.ndarray:
    """cells x cells 격자의 줄눈 마스크 (줄눈이면 True)."""
    step = N // cells
    yy, xx = np.mgrid[0:N, 0:N]
    if offset_rows:
        xx = (xx + (yy // step % 2) * step // 2) % N
    return (xx % step < width) | (yy % step < width)


def plaster(rng):
    return _rgb((232, 229, 222), _fbm(rng), 0.035)


def ceiling(rng):
    img = _rgb((238, 238, 236), _noise(rng, 0.004), 0.03)
    img[_grid_lines(2, 3)] = (205, 205, 203)                  # 천장 타일 줄눈
    return img


def concrete(rng):
    v = 0.7 * _fbm(rng) + 0.3 * _noise(rng, 0.003)
    return _rgb((150, 150, 148), v, 0.14)


def tile(rng):
    """밝은 석재 타일 2 x 2 장."""
    img = _rgb((206, 200, 190), _fbm(rng, (0.15, 0.05, 0.015)), 0.06).astype(float)
    tint = rng.uniform(0.96, 1.04, (2, 2))
    img *= np.kron(tint, np.ones((N // 2, N // 2)))[..., None]
    img[_grid_lines(2, 4)] = (120, 116, 110)
    return np.clip(img, 0, 255).astype(np.uint8)


def tile_dark(rng):
    img = _rgb((70, 74, 80), _fbm(rng, (0.15, 0.05, 0.015)), 0.08)
    img[_grid_lines(2, 4)] = (35, 36, 38)
    return img


def _wood(rng, base, planks: int):
    yy, xx = np.mgrid[0:N, 0:N]
    grain = _noise(rng, 0.004)
    streak = np.repeat(_noise(rng, 0.02)[:, :1], N, axis=1)   # 결은 x 방향으로 길게
    v = 0.5 * streak + 0.3 * grain + 0.2 * _noise(rng, 0.06)
    img = _rgb(base, v, 0.16).astype(float)
    if planks:
        row = yy * planks // N                                # 널 번호
        img *= rng.uniform(0.88, 1.08, planks)[row][..., None]
        seam = np.diff(row, axis=0, prepend=row[-1:] - planks) != 0
        seam |= np.roll(seam, 1, axis=0)
        seam |= ((xx + row * 173) % N < 2)                    # 널마다 이음매 위치를 어긋나게
        img[seam] *= 0.55
    return np.clip(img, 0, 255).astype(np.uint8)


def wood(rng):
    return _wood(rng, (168, 124, 80), 0)


def darkwood(rng):
    return _wood(rng, (96, 68, 46), 0)


def wood_floor(rng):
    return _wood(rng, (176, 132, 88), 6)


def carpet(rng):
    v = 0.5 * rng.random((N, N)) + 0.5 * _noise(rng, 0.004)
    return _rgb((98, 110, 126), v, 0.22)


def fabric(rng):
    yy, xx = np.mgrid[0:N, 0:N]
    weave = 0.5 + 0.25 * np.sin(xx * np.pi / 2) * np.sin(yy * np.pi / 2)
    return _rgb((200, 200, 200), 0.6 * weave + 0.4 * rng.random((N, N)), 0.18)


def asphalt(rng):
    v = 0.55 * rng.random((N, N)) + 0.45 * _fbm(rng)
    return _rgb((52, 53, 56), v, 0.3)


def paver(rng):
    """보도블록 4 x 4, 줄을 어긋나게."""
    img = _rgb((165, 162, 156), 0.6 * _fbm(rng) + 0.4 * rng.random((N, N)), 0.12)
    img[_grid_lines(4, 4, offset_rows=True)] = (105, 103, 100)
    return img


def cardboard(rng):
    yy, _ = np.mgrid[0:N, 0:N]
    v = 0.6 * _fbm(rng) + 0.4 * (0.5 + 0.5 * np.sin(yy * np.pi / 3))
    return _rgb((186, 146, 96), v, 0.1)


def facade_panel(rng):
    """본 건물 외벽: 콘크리트 패널 2 x 2 장."""
    img = _rgb((176, 172, 164), _fbm(rng), 0.1)
    img[_grid_lines(2, 5)] = (112, 110, 106)
    return img


def _facade(rng, wall, lit_ratio: float):
    """주변 건물 외벽: 창문 4 x 4 칸. (바탕색 그림, 불 켜진 창 발광 그림)."""
    img = _rgb(wall, _fbm(rng), 0.1)
    emis = np.zeros((N, N, 4), np.uint8)
    cell = N // 4
    for i in range(4):
        for j in range(4):
            y0, x0 = i * cell + 26, j * cell + 16
            y1, x1 = (i + 1) * cell - 30, (j + 1) * cell - 16
            img[y0 - 4:y1 + 4, x0 - 4:x1 + 4] = (60, 62, 66)          # 창틀
            if rng.random() < lit_ratio:
                warm = rng.uniform(0.75, 1.0)
                img[y0:y1, x0:x1] = (235 * warm, 205 * warm, 140 * warm)
                emis[y0:y1, x0:x1] = (255 * warm, 200 * warm, 110 * warm, 255)
            else:
                shade = rng.uniform(0.7, 1.1)                  # 하늘이 비친 어두운 유리
                img[y0:y1, x0:x1] = np.clip((62 * shade, 84 * shade, 108 * shade), 0, 255)
            img[y0:y1, (x0 + x1) // 2 - 2:(x0 + x1) // 2 + 2] = (60, 62, 66)   # 가운데 창살
    return img, emis


def _sky_color(elev: np.ndarray) -> np.ndarray:
    """맑은 한낮의 하늘. 고도각(rad)만의 함수라서 큐브 면을 어떻게 돌려 붙여도 이음매가 없다."""
    stops = [(-1.6, (0.30, 0.31, 0.32)), (-0.08, (0.48, 0.50, 0.52)), (0.0, (0.80, 0.88, 0.96)),
             (0.12, (0.62, 0.78, 0.95)), (0.45, (0.36, 0.58, 0.90)), (0.9, (0.22, 0.43, 0.82)),
             (1.6, (0.16, 0.36, 0.76))]
    xs = [a for a, _ in stops]
    return np.stack([np.interp(elev, xs, [c[k] for _, c in stops]) for k in range(3)], axis=-1)


def sky_faces(n: int = 512) -> dict[str, np.ndarray]:
    """skybox 여섯 면. side 는 네 옆면에 같이 쓴다 (v = 0 이 위쪽)."""
    v, u = np.mgrid[0:n, 0:n]
    u = (u + 0.5) / n * 2 - 1
    v = 1 - (v + 0.5) / n * 2                      # +1 이 위
    side = _sky_color(np.arctan2(v, np.sqrt(1 + u * u)))
    cap = np.arctan2(1.0, np.sqrt(u * u + v * v))
    faces = {"sky_side": side, "sky_up": _sky_color(cap), "sky_down": _sky_color(-cap)}
    return {k: (np.clip(img, 0, 1) * 255).astype(np.uint8) for k, img in faces.items()}


GENERATORS = {f.__name__: f for f in (
    plaster, ceiling, concrete, tile, tile_dark, wood, darkwood, wood_floor, carpet, fabric,
    asphalt, paver, cardboard, facade_panel,
)}
# (벽 색, 불 켜진 창의 비율). 낮이라 불 켜진 창은 드물다
FACADES = {"facade_a": ((150, 140, 128), 0.06), "facade_b": ((118, 126, 138), 0.1),
           "facade_c": ((168, 160, 146), 0.05)}


def ensure_textures() -> Path:
    """텍스처 PNG 가 없으면 만들고 폴더를 돌려준다."""
    stamp = TEXTURE_DIR / f".version_{VERSION}"
    if stamp.exists():
        return TEXTURE_DIR
    TEXTURE_DIR.mkdir(parents=True, exist_ok=True)

    def save(name, img):
        # 임시 파일에 다 쓴 뒤 이름을 바꾼다. 여러 프로세스가 한꺼번에 뜨면 (병렬 시험) 저마다 텍스처를 다시 만드는데,
        # 바로 덮어쓰면 다른 프로세스가 쓰다 만 PNG 를 읽고 모델 컴파일에 실패한다. 내용은 누가 만들어도 같다.
        tmp = TEXTURE_DIR / f".{name}.{os.getpid()}.png"
        Image.fromarray(img).save(tmp)
        os.replace(tmp, TEXTURE_DIR / f"{name}.png")

    for k, (name, gen) in enumerate(GENERATORS.items()):
        save(name, gen(np.random.default_rng(100 + k)))
    for k, (name, (wall, lit)) in enumerate(FACADES.items()):
        img, emis = _facade(np.random.default_rng(200 + k), wall, lit)
        save(name, img)
        save(f"{name}_emis", emis)
    for name, img in sky_faces().items():
        save(name, img)
    for old in TEXTURE_DIR.glob(".version_*"):
        if old != stamp:
            old.unlink(missing_ok=True)
    stamp.touch()
    return TEXTURE_DIR
