#!/usr/bin/env python3
"""hotdog/world/props.py 의 소품 40가지를 하나씩 빈 바닥에 세워 찍고 이름표를 붙인 목록 그림을 만든다 (.venv 로 실행).

    MUJOCO_GL=egl ../../.venv/bin/python props_catalog.py        # docs/assets/objects/props_catalog.png

실내 · 거리 · 옥상 세 묶음이고, 한 묶음 안에서는 카메라 거리와 화각이 같아서 축척이 같다 (주변 건물만 따로 적은 축척).
소품은 앞(+x)이 보이도록 앞 왼쪽 위에서 본다. 조명 · 재질은 건물 장면과 같다 (common.stage_xml).
"""

import math
import os
import sys

import mujoco
import numpy as np
from PIL import Image, ImageDraw

from common import ASSETS, font, stage_xml

from hotdog.render import FilamentRenderer, free_camera
from hotdog.world import props as P

TILE, SS, STRIP, GAP, COLS = (300, 225), 2, 46, 8, 6
FOVY, AZ, EL = 30.0, 145.0, -20.0
INK, MUTED, PAPER = (25, 25, 25), (102, 102, 102), (255, 255, 255)
GROUPS = [
    ("실내 소품", ["desk", "chair", "cabinet", "bookshelf", "rack", "showcase", "fridge", "vending", "counter", "kitchen",
                "sofa", "coffee_table", "table", "dining_table", "round_table", "stool", "bed", "plant", "trash",
                "extinguisher", "gas_cylinder", "box", "copier", "water_dispenser", "tv_stand", "whiteboard", "exit_sign",
                "server_rack", "debris"]),
    ("거리 소품", ["car", "fire_truck", "cone", "street_lamp", "tree", "hydrant", "building"]),
    ("옥상 소품", ["ac_unit", "water_tank", "roof_vent", "antenna"]),
]
KO = dict(desk="책상", chair="의자", cabinet="캐비닛", bookshelf="책장", rack="편의점 진열대", showcase="냉장 진열장",
          fridge="냉장고", vending="자판기", counter="카운터", kitchen="주방 조리대", sofa="소파", coffee_table="낮은 탁자",
          table="회의 탁자", dining_table="식탁", round_table="원탁", stool="스툴", bed="침대", plant="화분", trash="휴지통",
          extinguisher="소화기", gas_cylinder="가스통", box="상자 (밀면 움직임)", copier="복사기", water_dispenser="정수기",
          tv_stand="TV 장", whiteboard="화이트보드", exit_sign="비상구 표시등", server_rack="서버 랙", debris="무너진 잔해",
          car="승용차", fire_truck="소방차", cone="러버콘", street_lamp="가로등", tree="가로수", hydrant="소화전",
          building="주변 건물", ac_unit="실외기", water_tank="물탱크", roof_vent="환기구", antenna="안테나")
OWN_SCALE = {"building"}                       # 묶음의 축척으로는 들어오지 않아 따로 찍는 것


def model_of(kind: str) -> mujoco.MjModel:
    p = P.Prop(kind, 1, 0.0, 0.0)
    geoms = "\n      ".join(P.BUILDERS[kind](p))
    floor = '<geom name="floor" type="plane" size="80 80 0.1" material="matte" rgba="0.74 0.75 0.77 1"/>'
    xml = stage_xml(f"{floor}\n    <frame name=\"prop\">\n      {geoms}\n    </frame>", asset=P.prop_assets([p]),
                    ground=False, fovy=FOVY)
    return mujoco.MjModel.from_xml_string(xml)


def bounds(m: mujoco.MjModel, d: mujoco.MjData):
    """소품 geom 들을 감싸는 상자의 (가운데, 반대각선 길이)."""
    lo, hi = np.full(3, np.inf), np.full(3, -np.inf)
    for g in range(m.ngeom):
        if m.geom(g).name == "floor":
            continue
        c, h = m.geom_aabb[g, :3], m.geom_aabb[g, 3:]
        rot = d.geom_xmat[g].reshape(3, 3)
        for s in np.array(np.meshgrid([-1, 1], [-1, 1], [-1, 1])).T.reshape(-1, 3):
            pt = d.geom_xpos[g] + rot @ (c + s * h)
            lo, hi = np.minimum(lo, pt), np.maximum(hi, pt)
    return (lo + hi) / 2, float(np.linalg.norm(hi - lo)) / 2, hi - lo


def main():
    f_name, f_fn, f_head = font(17), font(14, bold=False), font(24)
    sheets, facts = [], {}
    for title, kinds in GROUPS:
        items = []
        for kind in kinds:
            m = model_of(kind)
            d = mujoco.MjData(m)
            mujoco.mj_forward(m, d)
            items.append((kind, m, d, *bounds(m, d)))
        radius = max(r for kind, m, d, c, r, size in items if kind not in OWN_SCALE)
        dist = 1.08 * radius / math.sin(math.radians(FOVY) / 2)
        width_m = 2 * dist * math.tan(math.radians(FOVY) / 2) * TILE[0] / TILE[1]
        rows = (len(items) + COLS - 1) // COLS
        sheet = Image.new("RGB", (COLS * TILE[0] + (COLS - 1) * GAP, 44 + rows * (TILE[1] + STRIP + GAP)), PAPER)
        dr = ImageDraw.Draw(sheet)
        dr.text((2, 20), f"{title}  ·  한 칸의 가로 폭이 물체 자리에서 약 {width_m:.1f} m", font=f_head, fill=INK, anchor="lm")
        for i, (kind, m, d, c, r, size) in enumerate(items):
            own = kind in OWN_SCALE
            dd = 1.08 * r / math.sin(math.radians(FOVY) / 2) if own else dist
            ren = FilamentRenderer(m, TILE[0] * SS, TILE[1] * SS)
            im = Image.fromarray(ren.render(d, free_camera(c, dd, AZ, EL))).resize(TILE, Image.LANCZOS)
            ren.close()
            x, y = (i % COLS) * (TILE[0] + GAP), 44 + (i // COLS) * (TILE[1] + STRIP + GAP)
            sheet.paste(im, (x, y))
            dr.text((x + 2, y + TILE[1] + 4), KO[kind] + (f"  (다른 축척: 칸 폭 약 {2 * dd * math.tan(math.radians(FOVY) / 2) * TILE[0] / TILE[1]:.0f} m)" if own else ""),
                    font=f_name, fill=INK)
            dr.text((x + 2, y + TILE[1] + 25), f"{kind}()  {size[0]:.1f} x {size[1]:.1f} x {size[2]:.1f} m", font=f_fn, fill=MUTED)
            facts[kind] = [round(float(v), 2) for v in size]
            print(f"{kind:16s} {KO[kind]:12s} 크기 {size[0]:.2f} x {size[1]:.2f} x {size[2]:.2f} m", flush=True)
        sheets.append(sheet)
    out = ASSETS / "objects" / "props_catalog.png"
    out.parent.mkdir(parents=True, exist_ok=True)
    full = Image.new("RGB", (sheets[0].width, sum(s.height for s in sheets) + 14 * (len(sheets) - 1)), PAPER)
    y = 0
    for s in sheets:
        full.paste(s, (0, y))
        y += s.height + 14
    full.save(out)
    print(f"docs/assets/objects/props_catalog.png  {full.size[0]}x{full.size[1]}  {out.stat().st_size / 1e6:.2f} MB", flush=True)
    sys.stdout.flush()
    os._exit(0)


if __name__ == "__main__":
    main()
