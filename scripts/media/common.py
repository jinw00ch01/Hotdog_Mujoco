"""README 그림 · 영상을 만드는 스크립트들이 같이 쓰는 것: 한글 글자, ffmpeg 로 mp4 · gif 쓰기, 낮 조명의 빈 장면."""

from __future__ import annotations

import subprocess
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
ASSETS = ROOT / "docs" / "assets"
WORK = ROOT / "build" / "readme_media"          # 중간 결과 (gitignore)

_FONTS = ("/usr/share/fonts/truetype/nanum/NanumGothicBold.ttf", "/usr/share/fonts/truetype/nanum/NanumGothic.ttf",
          "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc")


def font(size: int, bold: bool = True) -> ImageFont.FreeTypeFont:
    for path in (_FONTS if bold else _FONTS[1:]):
        if Path(path).exists():
            return ImageFont.truetype(path, size)
    return ImageFont.load_default()


def label(im: Image.Image, text: str, xy=(12, 10), size: int = 22, fg=(255, 255, 255), bg=(0, 0, 0, 170),
          anchor: str = "la", pad: int = 6) -> None:
    """반투명 바탕 위에 글자를 적는다. anchor 는 PIL 의 글자 기준점 (la 왼쪽 위, ra 오른쪽 위, ma 가운데 위 ...)."""
    f = font(size)
    dr = ImageDraw.Draw(im, "RGBA")
    box = dr.textbbox(xy, text, font=f, anchor=anchor)
    dr.rectangle([box[0] - pad, box[1] - pad, box[2] + pad, box[3] + pad], fill=bg)
    dr.text(xy, text, font=f, fill=fg, anchor=anchor)


class Mp4:
    """rgb24 그림을 받아 h264 · yuv420p · 소리 없는 mp4 로 쓴다."""

    def __init__(self, path, width: int, height: int, fps: int = 30, crf: int = 23):
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        self.path = Path(path)
        self.proc = subprocess.Popen(
            ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{width}x{height}",
             "-r", str(fps), "-i", "-", "-an", "-c:v", "libx264", "-preset", "slow", "-pix_fmt", "yuv420p",
             "-movflags", "+faststart", "-crf", str(crf), str(path)], stdin=subprocess.PIPE)

    def write(self, frame) -> None:
        self.proc.stdin.write(np.asarray(frame, dtype=np.uint8).tobytes())

    def close(self) -> None:
        self.proc.stdin.close()
        self.proc.wait()


def to_gif(src, dst, width: int = 800, fps: int = 12, start: float | None = None, duration: float | None = None,
           colors: int = 128, speed: float = 1.0) -> float:
    """mp4 를 palettegen / paletteuse 로 gif 로 바꾸고 크기(MB)를 돌려준다. speed 는 재생 배속."""
    cut = (["-ss", f"{start}"] if start is not None else []) + (["-t", f"{duration}"] if duration is not None else [])
    pts = f"setpts=PTS/{speed}," if abs(speed - 1.0) > 1e-6 else ""
    vf = (f"{pts}fps={fps},scale={width}:-2:flags=lanczos,split[a][b];[a]palettegen=max_colors={colors}:stats_mode=diff[p];"
          f"[b][p]paletteuse=dither=bayer:bayer_scale=4:diff_mode=rectangle")
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", *cut, "-i", str(src), "-filter_complex", vf, str(dst)],
                   check=True)
    return Path(dst).stat().st_size / 1e6


def recode(src, dst, crf: int = 26, width: int | None = None, start: float | None = None,
           duration: float | None = None, fps: int | None = None) -> float:
    """mp4 를 README 용으로 다시 압축한다 (h264, yuv420p, 소리 없음). 크기(MB)를 돌려준다."""
    cut = (["-ss", f"{start}"] if start is not None else []) + (["-t", f"{duration}"] if duration is not None else [])
    vf = [] if width is None else ["-vf", f"scale={width}:-2:flags=lanczos"]
    rate = [] if fps is None else ["-r", str(fps)]
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", *cut, "-i", str(src), *vf, *rate, "-an", "-c:v", "libx264",
                    "-preset", "slow", "-pix_fmt", "yuv420p", "-movflags", "+faststart", "-crf", str(crf), str(dst)],
                   check=True)
    return Path(dst).stat().st_size / 1e6


def stage_xml(worldbody: str, asset: str = "", option: str = "", center=(0, 0, 0), extent: float = 10.0,
              ground: bool = True, fovy: float = 45.0, exposure: float | None = None) -> str:
    """건물 장면과 같은 하늘 · 해 · 재질 · Filament 설정만 있는 빈 장면의 MJCF (건물은 없다)."""
    from hotdog.world import building as B
    from hotdog.world import materials as M

    exposure = M.EXPOSURE if exposure is None else exposure
    floor = (f'<geom name="ground" type="plane" pos="{center[0]} {center[1]} 0" size="70 70 0.1" material="ground" '
             f'friction="1.0"/>') if ground else ""
    return f"""<mujoco model="hotdog_stage">
  <compiler angle="radian" autolimits="true" texturedir="{B.TEXTURE_DIR}"/>
  {option or '<option timestep="0.002" integrator="implicitfast" cone="elliptic" impratio="100"/>'}
  <visual>
    <global offwidth="1920" offheight="1080" fovy="{fovy}"/>
    <headlight diffuse="0.35 0.35 0.35" ambient="0.3 0.3 0.3" specular="0 0 0"/>
    <quality shadowsize="4096"/>
    <map znear="0.003" zfar="10"/>
  </visual>
  <statistic center="{center[0]} {center[1]} {center[2]}" extent="{extent}"/>
  <custom>{M.RENDER_CUSTOM.format(exposure=exposure)}  </custom>
  <default>{B.DEFAULTS}  </default>
  <asset>
    {M.material_assets()}{asset}  </asset>
  <worldbody>
    {floor}
    <light name="sky" type="image" texture="sky" intensity="{M.SKY_INTENSITY}"/>
    <light name="sun" type="directional" pos="0 0 60" dir="{M.SUN_DIR[0]} {M.SUN_DIR[1]} {M.SUN_DIR[2]}"
           diffuse="1.0 0.97 0.9" ambient="0.25 0.25 0.25" intensity="{M.SUN_INTENSITY}" castshadow="true"/>
    {worldbody}
  </worldbody>
</mujoco>
"""


def fit_gif(src, dst, start: float | None = None, duration: float | None = None, speed: float = 1.0,
            limit: float = 4.9, tries=((800, 12, 128), (720, 12, 96), (640, 12, 96), (640, 10, 80), (560, 10, 64),
                                       (480, 10, 64), (480, 10, 48))) -> tuple:
    """크기 한도(MB) 안에 들어올 때까지 (폭, fps, 색 수)를 줄여 가며 gif 를 만든다. 쓴 설정과 크기를 돌려준다."""
    for width, fps, colors in tries:
        size = to_gif(src, dst, width=width, fps=fps, start=start, duration=duration, colors=colors, speed=speed)
        if size <= limit:
            break
    return width, fps, colors, round(size, 2)
