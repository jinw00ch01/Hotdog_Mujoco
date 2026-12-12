#!/usr/bin/env python3
"""Hotdog(Go2 + 물탱크 · 물대포 · 라이다 · Body 카메라)와 드론(Skydio X2)의 부품을 이름표로 짚은 그림을 만든다 (.venv 로 실행).

    MUJOCO_GL=egl ../../.venv/bin/python parts.py        # docs/assets/objects/{hotdog,drone}_parts.png

빈 바닥에 기체만 세워 찍고, 부품의 세계 좌표를 그림 좌표로 옮겨 선으로 잇는다. 카메라는 모양이 없어서 자리에 동그라미를 그린다.
"""

import json
import math
import os
import sys

import mujoco
import numpy as np
from PIL import Image, ImageDraw

from common import ASSETS, WORK, font, stage_xml

from hotdog.render import FilamentRenderer, free_camera
from hotdog.robot.go2 import go2_spec
from hotdog.robot.x2 import x2_spec

FOVY, SS = 30.0, 2
INK, LINE, DOT = (20, 20, 20), (20, 20, 20), (0, 150, 255)
FLOOR = '<geom name="floor" type="plane" size="80 80 0.1" material="matte" rgba="0.74 0.75 0.77 1"/>'


def project(cam: mujoco.MjvCamera, size, point):
    """자유 카메라로 본 그림에서 세계 좌표 point 의 픽셀 자리."""
    az, el = math.radians(cam.azimuth), math.radians(cam.elevation)
    fwd = np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)])
    pos = np.array(cam.lookat) - cam.distance * fwd
    right = np.cross(fwd, [0, 0, 1.0])
    right /= np.linalg.norm(right)
    up = np.cross(right, fwd)
    rel = np.asarray(point, float) - pos
    f = (size[1] / 2) / math.tan(math.radians(FOVY) / 2)
    z = rel @ fwd
    return size[0] / 2 + f * (rel @ right) / z, size[1] / 2 - f * (rel @ up) / z


def callouts(im: Image.Image, items, size=24):
    """items: (글, (u, v), 'l' 또는 'r', 동그라미를 그릴지). 그림 양옆에 글을 세로로 늘어놓고 부품까지 선을 긋는다."""
    dr = ImageDraw.Draw(im)
    f = font(size)
    out = []
    for side in "lr":
        mine = sorted([it for it in items if it[2] == side], key=lambda it: it[1][1])
        if not mine:
            continue
        top, bottom = 0.14 * im.height, 0.80 * im.height
        step = (bottom - top) / max(len(mine) - 1, 1)
        for k, (text, (u, v), _, ring) in enumerate(mine):
            y = top + k * step if len(mine) > 1 else v
            lines = text.split("\n")
            w = max(dr.textlength(t, font=f) for t in lines)
            h = len(lines) * (size + 6)
            x0 = 24 if side == "l" else im.width - 24 - w
            dr.rectangle([x0 - 8, y - h / 2 - 6, x0 + w + 8, y + h / 2 + 6], fill=(255, 255, 255), outline=LINE, width=2)
            for j, t in enumerate(lines):
                dr.text((x0, y - h / 2 + j * (size + 6) + 1), t, font=f, fill=INK)
            edge = x0 + w + 8 if side == "l" else x0 - 8
            dr.line([edge, y, u, v], fill=LINE, width=3)
            if ring:
                dr.ellipse([u - 13, v - 13, u + 13, v + 13], outline=DOT, width=5)
            else:
                dr.ellipse([u - 6, v - 6, u + 6, v + 6], fill=LINE)
            out.append(dict(text=text.replace("\n", " "), x=round(u), y=round(v)))
    return out


def shot(model, data, cam, size):
    ren = FilamentRenderer(model, size[0] * SS, size[1] * SS)
    im = Image.fromarray(ren.render(data, cam)).resize(size, Image.LANCZOS)
    ren.close()
    return im


def hotdog():
    spec = mujoco.MjSpec.from_string(stage_xml(FLOOR, ground=False, fovy=FOVY))
    spec.attach(go2_spec(), frame=spec.worldbody.add_frame(), prefix="r/")
    m = spec.compile()
    d = mujoco.MjData(m)
    from hotdog.robot.go2 import Go2

    Go2(m, "r/").reset(d, (0.0, 0.0), 0.0, 0.0)
    mujoco.mj_forward(m, d)
    size = (1600, 900)
    cam = free_camera((0.02, 0.0, 0.25), 2.1, 148.0, -14.0)
    im = shot(m, d, cam, size)
    base = m.body("r/base").id
    pos, rot = d.xpos[base], d.xmat[base].reshape(3, 3)
    cam_id = m.camera("r/body_cam").id
    px = lambda p: project(cam, size, p)
    items = [
        ("Body 카메라 자리\n(모양 없음, 화각 75°)", px(d.cam_xpos[cam_id]), "r", True),
        ("물대포 노즐", px(d.site_xpos[m.site("r/nozzle").id]), "r", False),
        ("팬 · 틸트 물대포", px(d.geom_xpos[m.geom("r/cannon_pan_geom").id]), "r", False),
        ("물탱크", px(d.geom_xpos[m.geom("r/water_tank").id] + rot @ [0.0, 0.07, 0.0]), "l", False),
        ("라이다 (수평 360°)", px(d.geom_xpos[m.geom("r/lidar_geom").id]), "l", False),
        ("Unitree Go2\n(다리 관절 12개)", px(pos + rot @ [-0.22, 0.05, -0.02]), "l", False),
    ]
    marks = callouts(im, items)
    im.save(ASSETS / "objects" / "hotdog_parts.png")
    return dict(size=size, camera=dict(lookat=[0.02, 0, 0.25], distance=2.1, azimuth=148, elevation=-14, fovy=FOVY), marks=marks)


def drone():
    from hotdog.world.building import BuildingConfig
    from hotdog.scene import DRONE_REST_Z

    pad = ('<geom name="drone_pad" class="visual" type="cylinder" material="roof_pad" pos="0 0 0.009" size="0.7 0.001"/>'
           '<geom name="drone_pad_ring" class="visual" type="cylinder" material="marking" pos="0 0 0.008" size="0.8 0.001"/>')
    spec = mujoco.MjSpec.from_string(stage_xml(FLOOR + pad, ground=False, fovy=FOVY))
    spec.attach(x2_spec(), frame=spec.worldbody.add_frame(pos=[0, 0, DRONE_REST_Z - 0.1]), prefix="d/")
    m = spec.compile()
    d = mujoco.MjData(m)
    from hotdog.robot.x2 import Drone

    dr = Drone(m, "d/")
    size = (800, 700)
    tiles, marks = [], {}
    for name, z, cam, title in (("pad", DRONE_REST_Z, free_camera((0, 0, 0.08), 2.6, 150.0, -22.0), "이착륙장 위"),
                                ("flight", 1.2, free_camera((0, 0, 1.2), 1.7, 150.0, 8.0), "비행 중 (아래에서 본 모습)")):
        dr.reset(d, (0.0, 0.0, z), 0.0)
        mujoco.mj_forward(m, d)
        im = shot(m, d, cam, size)
        px = lambda p: project(cam, size, p)
        items = [("앞 카메라 자리\n(화각 70°)", px(d.cam_xpos[m.camera("d/front_cam").id]), "r", True),
                 ("아래 카메라 자리\n(화각 80°)", px(d.cam_xpos[m.camera("d/down_cam").id]), "l", True)]
        if name == "pad":
            items.append(("이착륙장", px((0.55, -0.45, 0.0)), "l", False))
        marks[name] = callouts(im, items, size=22)
        ImageDraw.Draw(im).text((16, 12), title, font=font(26), fill=INK)
        tiles.append(im)
    sheet = Image.new("RGB", (size[0] * 2 + 8, size[1]), (255, 255, 255))
    sheet.paste(tiles[0], (0, 0))
    sheet.paste(tiles[1], (size[0] + 8, 0))
    sheet.save(ASSETS / "objects" / "drone_parts.png")
    return dict(size=sheet.size, mass=round(dr.mass, 3), marks=marks)


if __name__ == "__main__":
    (ASSETS / "objects").mkdir(parents=True, exist_ok=True)
    info = dict(hotdog=hotdog(), drone=drone())
    (WORK / "objects").mkdir(parents=True, exist_ok=True)
    (WORK / "objects" / "parts.json").write_text(json.dumps(info, ensure_ascii=False, indent=1))
    print(json.dumps(info, ensure_ascii=False), flush=True)
    sys.stdout.flush()
    os._exit(0)
