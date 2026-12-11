"""재질 · 조명 설정 (Filament PBR 렌더러 기준).

텍스처가 있는 재질은 두 가지 방식으로 입힌다.
- uniform: 실제 길이 기준으로 반복한다 (바닥, 벽). MuJoCo 4.0 의 Filament 는 상자의 로컬 xy 평면에
  투영하므로 벽은 building._Xml 이 로컬 z 가 벽 법선이 되도록 돌려서 만든다.
- 면마다 한 장(texuniform=false): 가구처럼 크기가 작은 것.

색만 있는 "마감" 재질(paint, steel, ...)은 geom 의 rgba 와 함께 쓴다. rgba 가 색을, 재질이
금속성 · 거칠기를 정한다.
"""

from __future__ import annotations

from .textures import ensure_textures

# 이름: (실제 반복 길이 m, 거칠기)
_UNIFORM = {
    "asphalt": (4.0, 0.92),
    "concrete": (3.0, 0.85),
    "plaster": (3.0, 0.9),
    "facade_panel": (2.4, 0.8),
    "ceiling": (1.2, 0.95),
    "tile": (1.2, 0.28),
    "tile_dark": (1.2, 0.35),
    "wood_floor": (1.0, 0.42),
    "carpet": (1.5, 1.0),
    "paver": (1.6, 0.88),
}
# 이름: (면당 반복 수, 거칠기)
_PER_FACE = {
    "wood": (1, 0.5),
    "darkwood": (1, 0.45),
    "cardboard": (1, 0.9),
    "fabric": (4, 0.95),          # 회색 직물 무늬. geom rgba 로 색을 입힌다
}
# 이름: (금속성, 거칠기)
_FINISH = {
    "matte": (0, 0.85),
    "paint": (0, 0.5),
    "gloss": (0, 0.22),
    "plastic": (0, 0.42),
    "rubber": (0, 0.95),
    "foliage": (0, 0.9),
    "steel": (0.85, 0.38),
    "chrome": (1, 0.12),
    "carpaint": (0.35, 0.22),
    "screen": (0, 0.06),
    "glassy": (0, 0.04),
    "skin": (0, 0.6),
}
# 이름: (rgba, 발광 세기)
_EMISSIVE = {
    "lamp_on": ("1 0.96 0.86 1", 2.0),
    "street_lamp_on": ("1 0.82 0.5 1", 3.0),
    "street_lamp_off": ("0.86 0.86 0.82 1", 0.0),      # 낮의 가로등 갓
    "exit_sign": ("0.1 0.9 0.35 1", 0.6),
    "led_green": ("0.2 1 0.3 1", 1.5),
    "siren": ("0.2 0.4 1 1", 2.0),
    "vend_light": ("0.9 0.95 1 1", 0.15),
}

FACADES = ("facade_a", "facade_b", "facade_c")


def facade_material(kind: str, cols: int, rows: int) -> tuple[str, str]:
    """창문이 cols x rows 칸 들어가는 주변 건물 외벽 재질. (이름, MJCF) 를 돌려준다."""
    name = f"{kind}_{cols}x{rows}"
    xml = (f'<material name="{name}" texuniform="false" texrepeat="{cols / 4:g} {rows / 4:g}" '
           f'roughness="0.8" metallic="0" emission="0.08">'
           f'<layer texture="{kind}" role="rgb"/><layer texture="{kind}_emis" role="emissive"/></material>')
    return name, xml


def material_assets() -> str:
    """<asset> 안에 들어갈 텍스처와 재질."""
    ensure_textures()
    out = ['<texture type="skybox" name="sky" fileright="sky_side.png" fileleft="sky_side.png" '
           'filefront="sky_side.png" fileback="sky_side.png" fileup="sky_up.png" filedown="sky_down.png"/>']
    for name in (*_UNIFORM, *_PER_FACE):
        out.append(f'<texture type="2d" name="{name}" file="{name}.png"/>')
    for kind in FACADES:
        out.append(f'<texture type="2d" name="{kind}" file="{kind}.png"/>')
        out.append(f'<texture type="2d" name="{kind}_emis" file="{kind}_emis.png"/>')
    for name, (period, rough) in _UNIFORM.items():
        rep = 2.0 / period                          # texrepeat 1 이 2 m 에 한 번이다
        out.append(f'<material name="{name}" texture="{name}" texuniform="true" '
                   f'texrepeat="{rep:.4f} {rep:.4f}" roughness="{rough}" metallic="0"/>')
    for name, (rep, rough) in _PER_FACE.items():
        out.append(f'<material name="{name}" texture="{name}" texuniform="false" '
                   f'texrepeat="{rep} {rep}" roughness="{rough}" metallic="0"/>')
    for name, (metal, rough) in _FINISH.items():
        out.append(f'<material name="{name}" rgba="0.8 0.8 0.8 1" roughness="{rough}" metallic="{metal}"/>')
    for name, (rgba, emission) in _EMISSIVE.items():
        out.append(f'<material name="{name}" rgba="{rgba}" emission="{emission}" roughness="0.6" metallic="0"/>')
    out += [
        '<material name="ground" texture="asphalt" texuniform="true" texrepeat="0.5 0.5" roughness="0.92" metallic="0"/>',
        # 낮에는 유리 자체가 햇빛을 받아 뿌옇게 보이므로 색을 어둡게 한다 (밖에서 보면 살짝 어두운 색유리)
        '<material name="glass" rgba="0.1 0.15 0.19 0.14" roughness="0.03" metallic="0" specular="0"/>',
        '<material name="frame" rgba="0.13 0.14 0.16 1" roughness="0.4" metallic="0.8"/>',
        '<material name="rail" rgba="0.2 0.2 0.22 1" roughness="0.35" metallic="0.85"/>',
        '<material name="marking" rgba="0.88 0.88 0.82 1" roughness="0.75" metallic="0"/>',
        '<material name="roof_deck" rgba="0.3 0.3 0.32 1" roughness="0.9" metallic="0"/>',
        '<material name="roof_pad" rgba="0.16 0.42 0.3 1" roughness="0.85" metallic="0"/>',
    ]
    return "\n    ".join(out)


# Filament 렌더 옵션. 고전 렌더러(mujoco.viewer, mujoco.Renderer)는 이 값을 무시한다.
RENDER_CUSTOM = """
    <text name="filament.cg.tone_mapping" data="aces"/>
    <numeric name="filament.cg.exposure" data="{exposure}"/>
    <numeric name="filament.bloom.enabled" data="1"/>
    <numeric name="filament.bloom.strength" data="0.18"/>
    <text name="filament.bloom.quality" data="high"/>
    <numeric name="filament.ao.bent_normals" data="1"/>
    <numeric name="filament.vignette.enabled" data="1"/>
    <numeric name="filament.vignette.midpoint" data="0.75"/>
"""

# 광원 세기 (Filament 의 광도 단위). 한낮이라 해와 하늘빛이 세다. 실내등과 불빛은 그대로 두고 노출을 낮춰
# 밖은 환하고 안은 창가만 밝게 보이게 한다.
SKY_INTENSITY = 5000
SUN_INTENSITY = 30000
EXPOSURE = 2.2
SUN_DIR = (0.32, 0.55, -0.77)     # 해가 비추는 방향 (남서쪽 하늘에서 북동쪽 아래로)
