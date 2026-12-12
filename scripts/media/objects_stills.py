#!/usr/bin/env python3
"""씨앗 1 건물 안팎의 것들을 가까이서 찍는다: 불 · 연기 · 사람 · 계단 · 거리 (.venv 로 실행, 임무는 돌리지 않는다).

    MUJOCO_GL=egl ../../.venv/bin/python objects_stills.py            # docs/assets/objects/ 의 그림과 gif
    MUJOCO_GL=egl ../../.venv/bin/python objects_stills.py --only fire_big people_kinds

실내는 사람 눈높이(1.45 m)의 자유 카메라다. 자리는 그 층의 빈 칸 가운데 대상이 가리지 않고 보이는 곳을 고른다.
사람은 crowd 만 시간을 앞으로 돌려 움직인다 (사람은 mocap 이라 물리 스텝이 필요 없다). 로봇은 출입구 앞에 서 있다.
"""

import argparse
import json
import math
import os
import sys

import mujoco
import numpy as np
from PIL import Image

from common import ASSETS, WORK, Mp4, fit_gif, label

from hotdog.nav.gridmap import build_grids
from hotdog.render import FilamentRenderer, free_camera
from hotdog.scene import make_scene, set_cutaway
from hotdog.world.crowd import TICK
from hotdog.world.hazards import HazardAnimator
from hotdog.world.interior import ROOF_ASSEMBLY

OUT = ASSETS / "objects"
SIZE = (1280, 720)
EYE = 1.45
GROUP = np.array([1, 0, 0, 0, 0, 0], dtype=np.uint8)


class Stage:
    def __init__(self, seed: int):
        self.scene = make_scene(lamp_shadows=False, seed=seed, robots=2)
        s = self.scene
        self.m, self.d, self.cfg, self.sc = s.model, s.data, s.cfg, s.scenario
        s.reset("entrance")
        self.anim = HazardAnimator(self.m, self.sc)
        self.grids = build_grids(self.m, self.d, self.cfg)
        self.ren = None
        self.info = {}
        self.tick = 0

    def renderer(self, size=SIZE):
        if self.ren is None or (self.ren.width, self.ren.height) != tuple(size):
            if self.ren is not None:
                self.ren.close()
            self.ren = FilamentRenderer(self.m, *size)
        return self.ren

    def advance(self, until: float):
        """사람들만 until (s) 까지 움직인다."""
        while self.tick * TICK < until:
            self.tick += 1
            self.d.time = self.tick * TICK
            self.scene.crowd.update(self.d)
        mujoco.mj_forward(self.m, self.d)

    def clear(self, eye, target, slack=0.7) -> bool:
        v = np.asarray(target, float) - eye
        dist = float(np.linalg.norm(v))
        hit = mujoco.mj_ray(self.m, self.d, np.asarray(eye, float), v / dist, GROUP, 1, -1, np.zeros(1, np.int32))
        return hit < 0 or hit >= dist - slack

    def crowded(self, eye, target, near=1.1, lane=0.75) -> bool:
        """눈 자리 바로 옆이나 눈과 대상 사이에 (대상이 아닌) 사람이 서 있는가."""
        e, t = np.asarray(eye, float), np.asarray(target, float)
        for p in self.sc.people:
            q = self.d.xpos[self.m.body(p.name).id]
            if abs(q[2] + 0.9 - e[2]) > 1.6 or np.hypot(*(q[:2] - t[:2])) < 0.5:
                continue
            if np.hypot(*(q[:2] - e[:2])) < near:
                return True
            v = t[:2] - e[:2]
            u = float(np.clip(np.dot(q[:2] - e[:2], v) / max(float(v @ v), 1e-9), 0.0, 1.0))
            if np.hypot(*(q[:2] - (e[:2] + u * v))) < lane:
                return True
        return False

    def view(self, floor: int, target, want=3.6, span=(2.4, 5.5), spread=0.5, margin=0.5, toward=None):
        """floor 층의 빈 칸에서 target(세계 좌표)이 가리지 않고 보이는 눈 자리. toward 를 주면 그쪽에서 보는 자리를 고른다."""
        g = self.grids[floor]
        occ = g.occ.astype(bool)
        k = int(round(margin / g.res))
        blocked = occ.copy()
        for dy in range(-k, k + 1):
            for dx in range(-k, k + 1):
                if dx * dx + dy * dy <= k * k:
                    blocked |= np.roll(np.roll(occ, dy, 0), dx, 1)
        iy, ix = np.nonzero(~blocked)
        xs, ys = g.x0 + (ix + 0.5) * g.res, g.y0 + (iy + 0.5) * g.res
        z0 = self.cfg.floor_z(floor)
        t = np.asarray(target, float)
        dist = np.hypot(xs - t[0], ys - t[1])
        best = None
        for i in np.argsort(np.abs(dist - want)):
            if not span[0] <= dist[i] <= span[1]:
                continue
            eye = np.array([xs[i], ys[i], z0 + EYE])
            side = np.array([-(t[1] - eye[1]), t[0] - eye[0], 0.0]) / max(dist[i], 1e-6) * spread
            if not all(self.clear(eye, p) for p in (t, t + side, t - side, t + (0, 0, 0.5))) or self.crowded(eye, t):
                continue
            score = -abs(dist[i] - want)
            if toward is not None:
                score += 2.0 * float(np.dot((eye[:2] - t[:2]) / dist[i], toward))
            if best is None or score > best[0]:
                best = (score, eye)
            if toward is None:
                break
        if best is None:
            raise RuntimeError(f"{floor}층에서 {t} 이(가) 보이는 자리를 찾지 못했습니다")
        return best[1]

    def camera(self, eye, target):
        v = np.asarray(target, float) - eye
        dist = float(np.linalg.norm(v))
        return free_camera(target, dist, math.degrees(math.atan2(v[1], v[0])), math.degrees(math.asin(v[2] / dist)))

    def shot(self, cam, t=0.0, size=SIZE) -> Image.Image:
        self.anim.update(t)
        return Image.fromarray(self.renderer(size).render(self.d, cam))

    def fire(self, name):
        return next(f for f in self.sc.fires if f.name == name)

    def fire_point(self, f, up=0.45):
        return np.array([f.x, f.y, self.cfg.floor_z(f.floor) + f.dz + up * f.scale])

    def note(self, key, **kw):
        def tidy(v):
            if isinstance(v, np.ndarray) or (isinstance(v, (list, tuple)) and v and all(isinstance(a, (int, float, np.floating)) for a in v)):
                return np.round(np.asarray(v, float), 2).tolist()
            return v

        self.info[key] = {k: tidy(v) for k, v in kw.items()}
        print(key, json.dumps(self.info[key], ensure_ascii=False), flush=True)


def save(im: Image.Image, name: str, text: str | None = None):
    if text:
        label(im, text, (14, im.height - 14), size=24, anchor="ld")
    im.save(OUT / name)
    print(f"docs/assets/objects/{name}  {im.size[0]}x{im.size[1]}  {(OUT / name).stat().st_size / 1e6:.2f} MB", flush=True)


def row(tiles, gap=8) -> Image.Image:
    w, h = tiles[0].size
    sheet = Image.new("RGB", (len(tiles) * w + (len(tiles) - 1) * gap, h), (255, 255, 255))
    for i, im in enumerate(tiles):
        sheet.paste(im, (i * (w + gap), 0))
    return sheet


# --- 그림들 --------------------------------------------------------------------

def fire_big(st: Stage):
    f = st.fire("fire_6f_lobby")
    t = st.fire_point(f, 0.5)
    eye = st.view(f.floor, t, want=5.0, span=(3.8, 7.0), spread=0.9)
    st.note("fire_big", fire=f.name, floor=f.floor, scale=f.scale, hp=f.hp, eye=eye, target=t)
    save(st.shot(st.camera(eye, t)), "fire_big.png", f"큰불 ({f.floor}층 로비) · 크기 {f.scale:.1f}배 · 체력 {f.hp:.0f}")


def fire_stair(st: Stage):
    f = st.fire("fire_5f_stairs")
    t = st.fire_point(f, 0.4)
    eye = st.view(f.floor, t, want=3.5, span=(2.0, 6.0), spread=0.3)
    st.note("fire_stair", fire=f.name, floor=f.floor, dz=f.dz, scale=f.scale, eye=eye, target=t)
    save(st.shot(st.camera(eye, t)), "fire_stair.png", f"계단참의 불 ({f.floor}층과 {f.floor + 1}층 사이)")


def ember(st: Stage):
    f = st.fire("fire_6f_n3")
    t = st.fire_point(f, 0.4)
    eye = st.view(f.floor, t, want=3.0, span=(2.2, 4.5))
    cam = st.camera(eye, t)
    tiles = []
    for level, text in ((1.0, "세기 1.0: 처음 그대로"), (0.2, "세기 0.2: 속불꽃과 잉걸불"), (0.0, "세기 0: 꺼짐 (그을음만 남음)")):
        st.anim.set_level(f.name, level)
        im = st.shot(cam, size=(640, 480))
        label(im, text, (10, 470), size=20, anchor="ld")
        tiles.append(im)
    st.anim.set_level(f.name, 1.0)
    st.note("ember", fire=f.name, floor=f.floor, scale=f.scale, eye=eye, target=t, levels=[1.0, 0.2, 0.0])
    save(row(tiles), "ember.png")


def fire_normal(st: Stage):
    f = st.fire("fire_6f_n3")
    t = st.fire_point(f, 0.5)
    eye = st.view(f.floor, t, want=3.0, span=(2.2, 4.5))
    cam = st.camera(eye, t)
    size, fps, seconds = (800, 450), 15, 6.0
    tmp = WORK / "objects" / "fire_normal.mp4"
    video = Mp4(tmp, *size, fps, crf=18)
    for k in range(int(seconds * fps)):
        im = st.shot(cam, t=k / fps, size=size)
        label(im, f"보통 불 ({f.floor}층) · 실제 속도", (10, size[1] - 10), size=18, anchor="ld")
        video.write(im)
    video.close()
    st.note("fire_normal", fire=f.name, floor=f.floor, scale=f.scale, eye=eye, seconds=4.0,
            gif=fit_gif(tmp, OUT / "fire_normal.gif", duration=4.0, limit=1.9, tries=((640, 12, 96), (640, 10, 64), (640, 10, 48))))


def smoke_window(st: Stage):
    z = st.cfg.floor_z(7) + 1.0
    cam = free_camera((11.0, 0.0, z), 17.0, 68.0, -4.0)
    st.note("smoke_window", plumes=[p.name for p in st.sc.plumes], lookat=[11.0, 0.0, z], distance=17.0, azimuth=68.0)
    save(st.shot(cam), "smoke_window.png", "남쪽 유리 외벽: 불이 난 6층 · 8층 창틈으로 새는 연기")


def people_kinds(st: Stage):
    size = (480, 560)
    tiles = []
    cfg = st.cfg

    def tile(eye, target, text):
        im = st.shot(st.camera(eye, target), size=size)
        label(im, text, (8, size[1] - 8), size=19, anchor="ld")
        tiles.append(im)

    still = next(p for p in st.sc.people if p.role == "still" and not p.lying and p.floor not in st.sc.fire_floors)
    t = np.array([still.x, still.y, cfg.floor_z(still.floor) + 0.95])
    eye = st.view(still.floor, t, want=3.4, span=(2.8, 4.4), spread=0.6,
                  toward=(math.cos(still.yaw), math.sin(still.yaw)))
    tile(eye, t, "서 있는 사람 (still)")
    lying = next(p for p in st.sc.people if p.lying)
    t2 = np.array([lying.x, lying.y, cfg.floor_z(lying.floor) + 0.25])
    eye2 = st.view(lying.floor, t2, want=3.0, span=(2.2, 4.5), spread=0.6)
    tile(eye2, t2, "쓰러진 사람 (lying)")
    walker, eye3 = None, None
    for step in range(400):                          # 걷는 중인 사람이 잘 보이는 때를 찾는다 (0.25초씩)
        st.advance(st.tick * TICK + 0.25)
        for w in st.scene.crowd.walkers:
            if w.p.role != "wander" or w.amp < 0.95 or w.p.floor in st.sc.fire_floors or w.section:
                continue
            t3 = np.array([w.x, w.y, w.z + 0.95])
            try:
                eye3 = st.view(w.p.floor, t3, want=3.4, span=(2.8, 4.4), spread=0.7, margin=0.7,
                               toward=(-math.sin(w.yaw), math.cos(w.yaw)))
            except RuntimeError:
                continue
            walker = w
            break
        if walker is not None:
            break
    tile(eye3, t3, "돌아다니는 사람 (wander)")
    zr = cfg.floor_z(cfg.roof_level)
    t4 = np.array([ROOF_ASSEMBLY[0], ROOF_ASSEMBLY[1], zr + 1.0])
    roof = [p for p in st.sc.people if p.role == "roof"]
    cx, cy = np.mean([p.x for p in roof]), np.mean([p.y for p in roof])
    t4 = np.array([cx, cy, zr + 1.05])
    tile(t4 + (-3.2, -4.2, 0.6), t4, "옥상에서 손 흔드는 사람 (roof)")
    st.note("people_kinds", still=still.name, lying=lying.name, walker=walker.p.name, walker_time=round(st.d.time, 2),
            roof=[p.name for p in roof], floors=[still.floor, lying.floor, walker.p.floor, cfg.roof_level])
    save(row(tiles), "people_kinds.png")


def people_evacuate(st: Stage, start=62.0, seconds=10.0):
    """3층 사람 둘이 계단으로 내려와 출입구로 나가는 때 (임무 없이 사람만 움직인 장면)."""
    if st.tick * TICK > start:
        raise RuntimeError("people_evacuate 는 시간을 앞으로 돌리기 전에 찍어야 합니다 (--only 로 따로 실행)")
    for i, robot in enumerate(st.scene.robots):           # 로봇은 그림 밖으로 치운다
        robot.reset(st.d, (60.0 + 2 * i, -40.0), 0.0, 0.0)
    size, fps = (960, 540), 15
    cam = free_camera((18.6, -0.9, 1.0), 9.5, 118.0, -13.0)
    tmp = WORK / "objects" / "people_evacuate.mp4"
    video = Mp4(tmp, *size, fps, crf=20)
    st.advance(start)
    for k in range(int(seconds * fps)):
        st.advance(start + k / fps)
        im = st.shot(cam, t=st.d.time, size=size)
        label(im, "대피하는 사람이 1층 출입구로 나온다 · 실제 속도", (10, size[1] - 10), size=20, anchor="ld")
        video.write(im)
    video.close()
    cr = st.scene.crowd
    st.note("people_evacuate", start=start, seconds=seconds, out=[w.p.name for w in cr.walkers if w.p.role == "evacuate" and w.z < 0.5 and w.y < 0.5],
            gif=fit_gif(tmp, OUT / "people_evacuate.gif", limit=1.6, tries=((720, 10, 64), (640, 10, 64), (640, 10, 48))))


def drone_pad_street(st: Stage):
    cam = free_camera((17.8, -4.2, 0.6), 16.5, 125.0, -30.0)
    st.note("drone_pad_street", lookat=[17.8, -4.2, 0.6], distance=16.5, azimuth=125.0, elevation=-30.0)
    save(st.shot(cam), "drone_pad_street.png", "출입구 앞 도로: 드론 이착륙장 · 소방차 · 러버콘 · 소화전")


def stairs_cutaway(st: Stage):
    set_cutaway(st.m)                               # 외벽을 반투명하게 (렌더러를 새로 만들어야 반영된다)
    if st.ren is not None:
        st.ren.close()
        st.ren = None
    z = st.cfg.floor_z(6) + 0.6
    cam = free_camera((21.8, 12.2, z), 15.0, 248.0, -12.0)
    st.note("stairs_cutaway", lookat=[21.8, 12.2, z], distance=15.0, azimuth=248.0, elevation=-12.0)
    save(st.shot(cam, size=(900, 900)), "stairs_cutaway.png", "북동쪽 비상계단 (외벽을 반투명하게 한 모습)")


JOBS = dict(people_evacuate=people_evacuate, fire_big=fire_big, fire_stair=fire_stair, ember=ember, fire_normal=fire_normal,
            smoke_window=smoke_window, drone_pad_street=drone_pad_street, people_kinds=people_kinds,
            stairs_cutaway=stairs_cutaway)        # 순서: 시간을 돌리는 것 → 나머지 → 외벽을 바꾸는 것


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--only", nargs="+", choices=list(JOBS), help="이것들만 만든다")
    ap.add_argument("--fire-seed", type=int, default=1)
    args = ap.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    (WORK / "objects").mkdir(parents=True, exist_ok=True)
    st = Stage(args.fire_seed)
    for name, job in JOBS.items():
        if args.only and name not in args.only:
            continue
        if name == "people_evacuate" and args.only is None:
            # 사람을 치운 로봇과 흘러간 시간이 다른 그림에 남지 않게, 대피 영상은 --only 로 따로 찍는다
            continue
        job(st)
    path = WORK / "objects" / "stills.json"
    old = json.loads(path.read_text()) if path.exists() else {}
    old.update(st.info)
    path.write_text(json.dumps(old, ensure_ascii=False, indent=1))
    sys.stdout.flush()
    os._exit(0)


if __name__ == "__main__":
    main()
