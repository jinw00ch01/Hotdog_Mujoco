#!/usr/bin/env python3
"""감지가 그림 한 장에서 결과까지 가는 과정을 네 칸 그림으로 보여 준다: Hotdog Body 카메라와 드론 앞 카메라 (.venv 로 실행).

    MUJOCO_GL=egl ../../.venv/bin/python perception_pipeline.py            # docs/assets/perception/{hotdog,drone}_pipeline.png

씨앗 1 시나리오다. Hotdog 는 불이 난 층의 빈 자리 가운데 불 · 연기 · 사람이 함께 보이는 곳을 골라 세운다.
드론은 정찰 때 지나가는 자리(--drone-pose) 에 띄운다. 칸에 그리는 값은 감지기(hotdog/perception)가 실제로 쓰는 것이다:
세그멘테이션 그림은 감지기의 렌더러에서, 깊이 점은 감지기의 _visible 이 되쏜 점에서 가져온다.
"""

import argparse
import json
import math
import os
import sys

import mujoco
import numpy as np
from PIL import Image, ImageDraw

from common import ASSETS, WORK, draw_seen, font

from hotdog.mission.core import FIRE, PERSON, SMOKE
from hotdog.nav.gridmap import build_grids
from hotdog.perception import aerial, camera
from hotdog.scene import Spawn, make_scene

CLASS_COLOR = {FIRE: (255, 70, 40), SMOKE: (205, 205, 215), PERSON: (60, 150, 255)}
GLASS_COLOR = (0, 184, 148)
RAMP = np.array([(68, 1, 84), (59, 82, 139), (33, 145, 140), (94, 201, 98), (253, 231, 37)], float)   # 가까움 → 멂
BAR, GAP, INK, PAPER = 40, 10, (25, 25, 25), (255, 255, 255)


def ramp(v):
    """0..1 → 색 (N, 3)."""
    x = np.clip(np.asarray(v, float), 0, 1) * (len(RAMP) - 1)
    i = np.minimum(x.astype(int), len(RAMP) - 2)
    return (RAMP[i] + (RAMP[i + 1] - RAMP[i]) * (x - i)[:, None]).astype(np.uint8)


def seg_image(det, ids, glass=()):
    """geom 번호 그림 → 종류별 색 그림. 불 · 연기 · 사람이 아닌 것은 geom 마다 조금씩 다른 어두운 회청색."""
    shade = (np.arange(det.scene.model.ngeom + 1) * 37 % 40 + 38).astype(np.uint8)
    base = shade[ids + 1]
    out = np.stack([base * 0.8, base * 0.9, base * 1.15], -1).astype(np.uint8)
    out[ids < 0] = (12, 14, 20)
    if len(glass):
        out[np.isin(ids, glass)] = GLASS_COLOR
    inst = det._lut[ids + 1]
    kinds = np.array(det.kinds)
    for kind, color in CLASS_COLOR.items():
        out[(inst >= 0) & (kinds[np.maximum(inst, 0)] == kind)] = color
    return out


def panel(tiles, titles, legends, out, tile_size):
    """네 칸(2x2) 그림. 칸 위에 제목과 범례를 적는다."""
    w, h = tile_size
    sheet = Image.new("RGB", (2 * w + GAP, 2 * (h + BAR) + GAP), PAPER)
    dr = ImageDraw.Draw(sheet)
    f, small = font(21), font(16)
    for i, (im, title, legend) in enumerate(zip(tiles, titles, legends)):
        x, y = (i % 2) * (w + GAP), (i // 2) * (h + BAR + GAP)
        dr.text((x + 4, y + BAR // 2), title, font=f, fill=INK, anchor="lm")
        lx = x + w - 4
        for text, color in reversed(legend):
            tw = dr.textlength(text, font=small)
            dr.text((lx - tw, y + BAR // 2), text, font=small, fill=INK, anchor="lm")
            dr.rectangle([lx - tw - 20, y + BAR // 2 - 7, lx - tw - 6, y + BAR // 2 + 7], fill=color, outline=INK)
            lx -= tw + 34
        sheet.paste(im.resize((w, h), Image.NEAREST if im.info.get("nearest") else Image.LANCZOS), (x, y + BAR))
    sheet.save(out)
    print(f"{out.relative_to(ASSETS.parents[1])}  {sheet.size[0]}x{sheet.size[1]}  {out.stat().st_size / 1e6:.2f} MB", flush=True)


def nearest(arr):
    im = Image.fromarray(arr)
    im.info["nearest"] = True
    return im


KIND_LEGEND = [("불", CLASS_COLOR[FIRE]), ("연기", CLASS_COLOR[SMOKE]), ("사람", CLASS_COLOR[PERSON]), ("그 밖", (48, 54, 70))]


def depth_tile(rgb, points, cam_pos, cam_rot, fovy, far):
    """컬러 그림을 어둡게 깔고, 감지기가 깊이를 잰 점들을 거리 색으로 찍는다. points: 개체마다 (N, 3) 세계 좌표."""
    H, W = rgb.shape[:2]
    grey = (rgb.astype(float).mean(-1, keepdims=True) * 0.28 + 8).repeat(3, -1).astype(np.uint8)
    scale = 2                                             # 점을 또렷하게 찍으려고 두 배로 키워 그린다
    im = Image.fromarray(grey).resize((W * scale, H * scale), Image.LANCZOS)
    dr = ImageDraw.Draw(im)
    f = (H / 2) / math.tan(math.radians(fovy) / 2)
    total = 0
    for p in points:
        local = (p - cam_pos) @ cam_rot                   # 카메라 좌표 (x 오른쪽, y 위, -z 앞)
        u = (f * local[:, 0] / -local[:, 2] + W / 2) * scale
        v = (-f * local[:, 1] / -local[:, 2] + H / 2) * scale
        for (x, y), c in zip(np.stack([u, v], 1), ramp(np.linalg.norm(p - cam_pos, axis=1) / far)):
            dr.ellipse([x - 3, y - 3, x + 3, y + 3], fill=tuple(int(a) for a in c))
        total += len(p)
    # 거리 눈금 막대
    bw, bh, x0, y0 = 300, 18, W * scale - 372, H * scale - 62
    dr.rectangle([x0 - 16, y0 - 12, x0 + bw + 56, y0 + bh + 36], fill=(0, 0, 0))
    bar = ramp(np.linspace(0, 1, bw))
    im.paste(Image.fromarray(np.repeat(bar[None], bh, 0)), (x0, y0))
    fs = font(22)
    for t in range(0, int(far) + 1, max(1, int(far) // 5)):
        dr.text((x0 + bw * t / far, y0 + bh + 4), f"{t}", font=fs, fill=(255, 255, 255), anchor="ma")
    dr.text((x0 + bw + 22, y0 + bh + 4), "m", font=fs, fill=(255, 255, 255), anchor="la")
    return im, total


def robot_pose(scene, det, poses: int, seed: int):
    """불이 난 층의 빈 자리 가운데 불 · 연기 · 사람이 함께, 2~6 m 에 보이는 자리."""
    from perception_poses import free_poses

    d, sc = scene.data, scene.scenario
    grids = build_grids(scene.model, d, scene.cfg)
    rng = np.random.default_rng(seed)
    best = None
    for floor in sc.fire_floors:
        for x, y, yaw in free_poses(grids[floor], poses, rng):
            scene.reset(Spawn(float(x), float(y), floor, float(yaw)))
            seen = det.observe(d)
            kinds = {s.kind for s in seen}
            if kinds != {FIRE, SMOKE, PERSON}:
                continue
            solid = [s for s in seen if s.kind != SMOKE]
            edge = min(min(s.box[0], det.width - s.box[2]) for s in solid)        # 상자가 그림 가장자리에 걸리지 않게
            score = (edge > 12, len(solid), -float(np.mean([abs(s.distance - 4.0) for s in solid])))
            if best is None or score > best[0]:
                best = (score, (float(x), float(y), int(floor), float(yaw)))
    if best is None:
        raise SystemExit("세 종류가 함께 보이는 자리를 찾지 못했습니다 (--poses 를 늘려 보세요)")
    return best[1]


def hotdog(args):
    scene = make_scene(lamp_shadows=False, seed=args.fire_seed)
    m, d = scene.model, scene.data
    det = camera.CameraDetector(scene)
    pose = tuple(args.robot_pose) if args.robot_pose else robot_pose(scene, det, args.poses, args.seed)
    scene.reset(Spawn(pose[0], pose[1], int(pose[2]), pose[3]))
    rgb = det.image(d)
    ids = det.renderer.render(d, det.cam, hide=det._water)
    vis = list(det._visible(d, det.cam, det._water, camera.MIN_PIXELS))
    seen = det.observe(d)
    names = {s.name for s in seen}
    points = [p for k, p, box, count, pos in vis if det.names[k] in names]
    cam_pos, cam_rot = d.cam_xpos[det.cam].copy(), d.cam_xmat[det.cam].reshape(3, 3).copy()
    depth, total = depth_tile(rgb, points, cam_pos, cam_rot, float(m.cam_fovy[det.cam]), 8.0)
    result = draw_seen(Image.fromarray(rgb).resize((1280, 720), Image.LANCZOS), seen, 2.0, 0.0, size=26)
    panel([Image.fromarray(rgb), nearest(seg_image(det, ids)), depth, result],
          ["(a) Body 카메라 컬러 그림", "(b) 세그멘테이션: 픽셀마다 종류", f"(c) 깊이를 잰 픽셀 {total}개", "(d) 결과: 종류와 거리"],
          [[], KIND_LEGEND, [], []], ASSETS / "perception" / "hotdog_pipeline.png", (800, 450))
    info = dict(pose=dict(x=round(pose[0], 3), y=round(pose[1], 3), floor=int(pose[2]), yaw=round(pose[3], 3)),
                detector=[camera.WIDTH, camera.HEIGHT], fovy=float(m.cam_fovy[det.cam]), sampled_pixels=total,
                seen=[dict(kind=int(s.kind), name=s.name, distance=round(s.distance, 2), pixels=int(s.pixels),
                           box=[int(v) for v in s.box], x=round(s.x, 2), y=round(s.y, 2), size=round(s.size, 2))
                      for s in seen])
    det.close()
    return info


def drone(args):
    scene = make_scene(lamp_shadows=False, seed=args.fire_seed)
    m, d = scene.model, scene.data
    det = aerial.AerialDetector(scene)
    x, y, z, yaw = args.drone_pose
    scene.reset("entrance")
    scene.drone.reset(d, (x, y, z), yaw)
    mujoco.mj_forward(m, d)
    front = scene.drone.front_cam
    rgb = det.image(d, front)
    with_glass = det.renderer.render(d, front, hide=det._water)
    glass = np.setdiff1d(det._hide, det._water)
    hidden = det.renderer.render(d, front, hide=det._hide)
    seen = [s for s in det.observe(d, cameras=(front,))]
    share = float(np.isin(with_glass, glass).mean())
    result = draw_seen(Image.fromarray(rgb), seen, 1.0, 0.0, size=15, floors=True)
    glass_legend = [("유리", GLASS_COLOR)] + KIND_LEGEND
    panel([Image.fromarray(rgb), nearest(seg_image(det, with_glass, glass)), nearest(seg_image(det, hidden)), result],
          ["(a) 드론 앞 카메라 컬러 그림", "(b) 세그멘테이션 (유리 포함)", "(c) 세그멘테이션 (유리를 뺌)", "(d) 결과: 종류 · 층 · 거리"],
          [[], glass_legend, KIND_LEGEND, []], ASSETS / "perception" / "drone_pipeline.png", (960, 540))
    info = dict(pose=dict(x=x, y=y, z=z, yaw=yaw), detector=[aerial.WIDTH, aerial.HEIGHT],
                fovy=float(m.cam_fovy[m.camera(front).id]), glass_geoms=int(len(glass)), glass_pixel_share=round(share, 3),
                seen=[dict(kind=int(s.kind), name=s.name, floor=int(s.floor), distance=round(s.distance, 2),
                           pixels=int(s.pixels), outside=bool(s.outside)) for s in seen])
    det.close()
    return info


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--fire-seed", type=int, default=1, help="화재 시나리오의 씨앗")
    ap.add_argument("--poses", type=int, default=400, help="Hotdog 를 세워 볼 자리 수 (불이 난 층마다)")
    ap.add_argument("--seed", type=int, default=0, help="자리를 고르는 씨앗")
    ap.add_argument("--robot-pose", type=float, nargs=4, metavar=("X", "Y", "FLOOR", "YAW"), help="Hotdog 자리를 직접 준다")
    ap.add_argument("--drone-pose", type=float, nargs=4, metavar=("X", "Y", "Z", "YAW"), default=(17.728, -9.185, 17.891, 1.5708),
                    help="드론 자리 (기본: 씨앗 1 정찰에서 9.6초에 지나는 자리)")
    ap.add_argument("--only", choices=["hotdog", "drone"])
    args = ap.parse_args()
    (ASSETS / "perception").mkdir(parents=True, exist_ok=True)
    out = {}
    if args.only != "drone":
        out["hotdog"] = hotdog(args)
    if args.only != "hotdog":
        out["drone"] = drone(args)
    path = WORK / "perception" / "pipeline.json"
    old = json.loads(path.read_text()) if path.exists() else {}
    old.update(out)
    path.write_text(json.dumps(old, ensure_ascii=False, indent=1))
    print(json.dumps(out, ensure_ascii=False), flush=True)
    sys.stdout.flush()
    os._exit(0)


if __name__ == "__main__":
    main()
