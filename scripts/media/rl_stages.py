#!/usr/bin/env python3
"""학습 단계별 보행 정책을 학습 지형 위에서 같은 출발 자세로 걷게 하고 영상으로 찍는다 (.venv 로 실행).

    .venv-rl/bin/python scripts/media/export_stages.py           # 체크포인트를 numpy 정책으로 (먼저 한 번)
    .venv/bin/python scripts/media/rl_stages.py --layout train   # docs/assets/rl/train_stages.{mp4,gif}
    .venv/bin/python scripts/media/rl_stages.py --layout stairs  # docs/assets/rl/stairs_stages.{mp4,gif}

물리는 학습 환경(hotdog/rl/model.py)과 같게 맞춘다: 4 ms, 피라미드 마찰 원뿔, 위치(PD) 구동기, 50 Hz 제어,
로봇끼리는 부딪히지 않고 지형과만 부딪힌다. 관측도 학습 환경과 같은 식으로 만든다 (잡음 없음, 높이 스캔은 높이 표).
학습 때와 다른 점은 눈에 보이는 메시를 그대로 둔 것, 명령이 '앞으로 0.6 m/s' 하나로 고정인 것, 마찰 · 질량 · 이득을
흔들지 않는 것, 넘어진 로봇을 1초 뒤에 출발 자리로 되돌리는 것이다 (학습은 바로 되돌린다).
"""

from __future__ import annotations

import argparse
import json
from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image

from common import ASSETS, ROOT, WORK, Mp4, label, stage_xml, to_gif

from hotdog.control.walk import WalkPolicy
from hotdog.render import FilamentRenderer, free_camera
from hotdog.rl import model as tmodel
from hotdog.rl.terrain import TerrainConfig, generate
from hotdog.robot.go2 import HOME_LEG_QPOS, LEG_ACTUATORS, LEG_JOINTS, go2_spec

CONTROL_DT, ACTION_SCALE, BASE_HEIGHT = 0.02, 0.25, 0.30         # hotdog/rl/env.py 와 같은 값
POL = WORK / "pol"
STAGES = {                                                        # 이름: (정책 파일, 화면에 적을 말)
    "b0": ("b_0.npz", "학습 전 (0회)"), "b100": ("b_100.npz", "학습 100회"), "b200": ("b_200.npz", "학습 200회"),
    "b300": ("b_300.npz", "학습 300회"), "b500": ("b_500.npz", "학습 500회"), "b1000": ("b_1000.npz", "학습 1000회"),
    "b2000": ("b_2000.npz", "학습 2000회"), "b3000": ("b_3000.npz", "학습 3000회"),
    "final": ("c_1499.npz", "최종 (3000 + 1500회)"),
}


@dataclass
class Layout:
    starts: np.ndarray            # (N, 3) 출발 자리 x, y, yaw
    window: tuple                 # 그릴 지형 범위 (x0, x1, y0, y1)
    camera: tuple                 # lookat(3), distance, azimuth, elevation
    fovy: float
    size: tuple                   # 한 칸의 (폭, 높이)
    seconds: float
    note: str


def layouts(t) -> dict[str, Layout]:
    o = t.origins                                                    # (난이도, 열, 3)
    # train: 난이도 6 의 울퉁불퉁한 칸(열 2)과 오르는 계단 칸(열 3). 울퉁불퉁한 칸에 8대, 계단 구덩이 바닥에 6대
    rough, pit = o[6, 2], o[6, 3]
    a = [(rough[0] + dx, rough[1] + dy, 0.0) for dx in (-0.5, 1.0) for dy in (-1.8, -0.6, 0.6, 1.8)]
    b = [(pit[0] + dx, pit[1] + dy, 0.0) for dx in (-0.6, 0.3) for dy in (-0.7, 0.0, 0.7)]
    train = Layout(np.array(a + b), (rough[0] - 7.0, pit[0] + 10.0, rough[1] - 6.0, rough[1] + 8.0),
                   (rough[0] + 6.3, rough[1] - 0.4, -0.3, 17.0, 90.0, -38.0), 20.0, (1280, 480), 8.0,
                   "난이도 6 (단 높이 13.3 cm): 왼쪽 울퉁불퉁한 칸, 오른쪽 오르는 계단 칸")
    # stairs: 난이도 7 (단 높이 14.9 cm) 의 오르는 계단 칸. 구덩이 바닥에서 3대가 +x 로 오른다
    pit = o[7, 3]
    c = [(pit[0] - 0.55, pit[1] + dy, 0.0) for dy in (-0.7, 0.0, 0.7)]
    stairs = Layout(np.array(c), (pit[0] - 5.0, pit[0] + 9.0, pit[1] - 6.0, pit[1] + 6.0),
                    (pit[0] + 1.1, pit[1], -0.95, 10.5, 22.0, -30.0), 30.0, (480, 540), 9.0,
                    "난이도 7 (단 높이 14.9 cm) 의 오르는 계단 칸")
    return {"train": train, "stairs": stairs}


class Stage:
    """지형 조각 + 로봇 N 대. 학습 환경과 같은 물리 · 관측으로 정책을 돌린다."""

    def __init__(self, layout: Layout, speed: float = 0.6):
        self.layout, self.speed = layout, speed
        self.t = generate(TerrainConfig())                       # 학습에 쓴 것과 같은 지형 (씨앗 0)
        res = self.t.cfg.res
        x0, x1, y0, y1 = layout.window
        c0, c1, r0, r1 = (int(round(v / res)) for v in (x0, x1, y0, y1))
        self.patch = self.t.heights[r0:r1 + 1, c0:c1 + 1].astype(np.float64)
        lo, hi = float(self.patch.min()), float(self.patch.max())
        rows, cols = self.patch.shape
        sx, sy = (cols - 1) * res / 2, (rows - 1) * res / 2
        asset = f'<hfield name="terrain" nrow="{rows}" ncol="{cols}" size="{sx:.4f} {sy:.4f} {max(hi - lo, 1e-3):.4f} 0.5"/>'
        geom = (f'<geom name="terrain" type="hfield" hfield="terrain" pos="{c0 * res + sx:.4f} {r0 * res + sy:.4f} {lo:.4f}" '
                f'material="matte" rgba="0.5 0.52 0.55 1" contype="0" conaffinity="1" condim="3" friction="1.0"/>')
        option = (f'<option timestep="{tmodel.SIM_DT}" cone="pyramidal" impratio="10" integrator="implicitfast" '
                  f'iterations="10" ls_iterations="10"/>')
        spec = mujoco.MjSpec.from_string(stage_xml(geom, asset, option, center=(layout.camera[0], layout.camera[1], 0),
                                                   extent=12.0, ground=False, fovy=layout.fovy, exposure=1.8))
        self.n = n = len(layout.starts)
        for i in range(n):
            robot = go2_spec()
            for g in robot.geoms:                                 # 지형과만 부딪힌다 (hotdog/rl/model.py 와 같게)
                if g.type != mujoco.mjtGeom.mjGEOM_MESH and (g.contype or g.conaffinity):
                    g.contype, g.conaffinity, g.condim = 1, 0, 3
            for name in LEG_ACTUATORS:
                act = robot.actuator(name)
                lo_f, hi_f = act.ctrlrange
                act.set_to_position(kp=tmodel.KP, kv=tmodel.KD)
                act.forcerange, act.ctrlrange, act.ctrllimited = [lo_f, hi_f], [-10, 10], False
            spec.attach(robot, frame=spec.worldbody.add_frame(), prefix=f"r{i}/")
        self.model = m = spec.compile()
        h = m.hfield("terrain")
        m.hfield_data[h.adr[0]:h.adr[0] + self.patch.size] = ((self.patch - lo) / max(hi - lo, 1e-3)).ravel()
        self.data = mujoco.MjData(m)
        j = lambda i, name: m.joint(f"r{i}/{name}")
        self.qadr = np.array([m.joint(m.body(f"r{i}/base").jntadr[0]).qposadr[0] for i in range(n)])
        self.vadr = np.array([m.joint(m.body(f"r{i}/base").jntadr[0]).dofadr[0] for i in range(n)])
        self.leg_q = np.array([[j(i, name).qposadr[0] for name in LEG_JOINTS] for i in range(n)])
        self.leg_v = np.array([[j(i, name).dofadr[0] for name in LEG_JOINTS] for i in range(n)])
        self.leg_act = np.array([[m.actuator(f"r{i}/{a}").id for a in LEG_ACTUATORS] for i in range(n)])
        self.base_body = np.array([m.body(f"r{i}/base").id for i in range(n)])
        terrain = m.geom("terrain").id
        box = mujoco.mjtGeom.mjGEOM_BOX
        self.trunk = {g: int(np.flatnonzero(self.base_body == m.geom_bodyid[g])[0]) for g in range(m.ngeom)
                      if m.geom_bodyid[g] in self.base_body and m.geom_contype[g] and m.geom_type[g] == box}
        self.terrain_geom = terrain
        gx, gy = np.meshgrid(np.arange(-0.6, 0.8001, 0.1), np.arange(-0.4, 0.4001, 0.1), indexing="ij")
        self.scan_pts = np.stack([gx.ravel(), gy.ravel()], -1)
        self.substeps = int(round(CONTROL_DT / m.opt.timestep))
        self.substeps_per_frame = None

    # ---------------------------------------------------------------- 상태
    def place(self, i: int) -> None:
        d, (x, y, yaw) = self.data, self.layout.starts[i]
        pts = np.array([[0, 0], [0.3, 0.2], [0.3, -0.2], [-0.3, 0.2], [-0.3, -0.2]])
        c, s = np.cos(yaw), np.sin(yaw)
        ground = self.t.height_at(x + c * pts[:, 0] - s * pts[:, 1], y + s * pts[:, 0] + c * pts[:, 1]).max()
        a, v = self.qadr[i], self.vadr[i]
        d.qpos[a:a + 7] = [x, y, ground + 0.36, np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)]      # 학습 환경의 출발 높이
        d.qpos[self.leg_q[i]] = HOME_LEG_QPOS
        d.qvel[v:v + 6] = 0
        d.qvel[self.leg_v[i]] = 0
        d.ctrl[self.leg_act[i]] = HOME_LEG_QPOS
        self.actions[i] = 0

    def reset(self) -> None:
        mujoco.mj_resetData(self.model, self.data)
        self.actions = np.zeros((self.n, 12))
        self.down_since = np.full(self.n, -1.0)       # 넘어진 시각 (서 있으면 -1)
        self.falls = np.zeros(self.n, dtype=int)
        self.travel = np.zeros(self.n)                # 출발 자리에서 앞으로 나아간 거리의 합
        for i in range(self.n):
            self.place(i)
        mujoco.mj_forward(self.model, self.data)

    def observe(self) -> np.ndarray:
        d = self.data
        q = np.stack([d.qpos[a:a + 7] for a in self.qadr])
        v = np.stack([d.qvel[a:a + 6] for a in self.vadr])
        w, x, y, z = q[:, 3], q[:, 4], q[:, 5], q[:, 6]
        rot = np.stack([np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], -1),
                        np.stack([2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)], -1),
                        np.stack([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], -1)], 1)
        lin = np.einsum("nji,nj->ni", rot, v[:, :3])                 # 몸 좌표의 몸통 속도
        grav = -rot[:, 2, :]                                          # 몸 좌표의 중력 방향
        yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        c, s = np.cos(yaw)[:, None], np.sin(yaw)[:, None]
        px, py = self.scan_pts[:, 0][None], self.scan_pts[:, 1][None]
        h = self.t.height_at(q[:, 0:1] + c * px - s * py, q[:, 1:2] + s * px + c * py)
        scan = np.clip(q[:, 2:3] - BASE_HEIGHT - h, -1.0, 1.0)
        dq = d.qpos[self.leg_q] - HOME_LEG_QPOS
        dqd = d.qvel[self.leg_v]
        cmd = np.tile(np.array([self.speed, 0.0, 0.0]) * np.array([2.0, 2.0, 0.25]), (self.n, 1))
        self.grav_z = grav[:, 2]
        return np.concatenate([lin * 2.0, v[:, 3:6] * 0.25, grav, cmd, dq, dqd * 0.05, self.actions, scan], -1)

    def control(self, policy: WalkPolicy, std: np.ndarray | None, rng) -> None:
        obs = self.observe()
        x = (obs - policy.mean) / (policy.std + policy.eps)
        for k, (wt, b) in enumerate(policy.layers):
            x = x @ wt.T + b
            if k < len(policy.layers) - 1:
                x = np.where(x > 0, x, np.expm1(np.minimum(x, 0)))
        if std is not None:                                           # 학습 때처럼 탐색 잡음을 섞는다
            x = x + std * rng.standard_normal(x.shape)
        self.actions = np.clip(x, -10, 10)
        up = self.down_since < 0
        target = HOME_LEG_QPOS + ACTION_SCALE * self.actions
        self.data.ctrl[self.leg_act[up]] = target[up]

    def check_falls(self) -> None:
        d = self.data
        fell = self.grav_z > -0.3
        for k in range(d.ncon):
            con = d.contact[k]
            g1, g2 = con.geom1, con.geom2
            if con.dist < 0.005 and (g1 == self.terrain_geom or g2 == self.terrain_geom):
                other = g2 if g1 == self.terrain_geom else g1
                if other in self.trunk:
                    fell[self.trunk[other]] = True
        new = fell & (self.down_since < 0)
        self.down_since[new] = d.time
        self.falls[new] += 1
        for i in np.flatnonzero((self.down_since >= 0) & (d.time - self.down_since >= 1.0)):
            self.place(i)                                             # 1초 누워 있다가 출발 자리에서 다시
            self.down_since[i] = -1.0

    def progress(self) -> np.ndarray:
        """지금 출발 자리에서 앞으로 나아가 있는 거리 (m)."""
        st = self.layout.starts
        pos = np.stack([self.data.qpos[a:a + 2] for a in self.qadr])
        return (pos[:, 0] - st[:, 0]) * np.cos(st[:, 2]) + (pos[:, 1] - st[:, 1]) * np.sin(st[:, 2])


def run(stage: Stage, name: str, out: Path, explore: bool, fps: int = 30, seed: int = 0) -> dict:
    file, text = STAGES[name]
    z = np.load(POL / file)
    policy = WalkPolicy(POL / file)
    std = z["explore_std"] if explore and "explore_std" in z else None
    rng = np.random.default_rng(seed)
    lay = stage.layout
    w, h = lay.size
    ren = run.renderer if getattr(run, "renderer", None) else FilamentRenderer(stage.model, w, h)
    run.renderer = ren
    cam = free_camera(lay.camera[:3], *lay.camera[3:])
    video = Mp4(out, w, h, fps)
    stage.reset()
    d = stage.data
    next_frame, best = 0.0, np.zeros(stage.n)
    while d.time < lay.seconds - 1e-9:
        stage.control(policy, std, rng)
        for _ in range(stage.substeps):
            mujoco.mj_step(stage.model, d)
        stage.observe()
        stage.check_falls()
        best = np.maximum(best, stage.progress())
        if d.time + 1e-9 >= next_frame:
            next_frame += 1.0 / fps
            im = Image.fromarray(ren.render(d, cam))
            label(im, text, (14, 12), size=26)
            label(im, "실제 속도", (w - 14, 12), size=18, anchor="ra")
            label(im, f"명령: 앞으로 {stage.speed:g} m/s" + (" · 탐색 잡음 포함" if std is not None else ""),
                  (14, h - 12), size=16, anchor="ld")
            video.write(im)
    video.close()
    return dict(stage=name, label=text, file=file, robots=stage.n, seconds=lay.seconds, falls=int(stage.falls.sum()),
                robots_fell=int((stage.falls > 0).sum()), mean_best_progress_m=round(float(best.mean()), 2),
                min_best_progress_m=round(float(best.min()), 2), explore=bool(std is not None))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--layout", choices=("train", "stairs"), default="train")
    ap.add_argument("--stages", default="", help="쉼표로 나눈 단계 이름 (기본: 배치마다 정해 둔 것)")
    ap.add_argument("--explore", action="store_true", help="학습 때의 탐색 잡음(표준편차)을 행동에 섞는다")
    ap.add_argument("--still", type=Path, help="영상 대신 처음 장면 한 장만 저장")
    args = ap.parse_args()
    stage = Stage(layouts(generate(TerrainConfig()))[args.layout])
    lay = stage.layout
    if args.still:
        stage.reset()
        ren = FilamentRenderer(stage.model, *lay.size)
        Image.fromarray(ren.render(stage.data, free_camera(lay.camera[:3], *lay.camera[3:]))).save(args.still)
        print(args.still)
        return
    names = args.stages.split(",") if args.stages else (
        ["b0", "b100", "b300", "b1000", "final"] if args.layout == "train" else ["b300", "b1000", "final"])
    work = WORK / "rl" / (args.layout + ("_explore" if args.explore else ""))
    work.mkdir(parents=True, exist_ok=True)
    stats = []
    for name in names:
        s = run(stage, name, work / f"{name}.mp4", args.explore)
        stats.append(s)
        print(json.dumps(s, ensure_ascii=False), flush=True)
    (work / "stats.json").write_text(json.dumps(dict(layout=args.layout, note=lay.note, speed=stage.speed, stats=stats),
                                                ensure_ascii=False, indent=1))
    compose(args.layout, work, names)


def compose(layout: str, work: Path, names: list[str]) -> None:
    """단계별 영상을 README 용 mp4 · gif 로 묶는다."""
    import subprocess

    out = ASSETS / "rl"
    out.mkdir(parents=True, exist_ok=True)
    ff = ["ffmpeg", "-y", "-loglevel", "error"]
    enc = ["-an", "-c:v", "libx264", "-preset", "slow", "-pix_fmt", "yuv420p", "-movflags", "+faststart"]
    inputs = [x for n in names for x in ("-i", str(work / f"{n}.mp4"))]
    k = len(names)
    if layout == "train":
        # mp4: 단계를 차례로 이어 붙인다. gif: 처음 · 가운데 · 마지막 세 단계를 위아래로 쌓는다
        subprocess.run(ff + inputs + ["-filter_complex", "".join(f"[{i}:v]" for i in range(k)) + f"concat=n={k}:v=1[v]",
                                      "-map", "[v]", *enc, "-crf", "28", str(out / "train_stages.mp4")], check=True)
        pick = [names[1], names[len(names) // 2], names[-1]] if k >= 3 else names
        stack = work / "stack.mp4"
        subprocess.run(ff + [x for n in pick for x in ("-i", str(work / f"{n}.mp4"))] +
                       ["-filter_complex", "".join(f"[{i}:v]" for i in range(len(pick))) + f"vstack=inputs={len(pick)}[v]",
                        "-map", "[v]", *enc, "-crf", "18", str(stack)], check=True)
        print("train_stages.gif", round(to_gif(stack, out / "train_stages.gif", width=640, fps=10, colors=64), 2), "MB", pick)
    else:
        row = work / "row.mp4"
        subprocess.run(ff + inputs + ["-filter_complex", "".join(f"[{i}:v]" for i in range(k)) + f"hstack=inputs={k}[v]",
                                      "-map", "[v]", *enc, "-crf", "18", str(row)], check=True)
        subprocess.run(ff + ["-i", str(row), *enc, "-crf", "25", str(out / "stairs_stages.mp4")], check=True)
        print("stairs_stages.gif", round(to_gif(row, out / "stairs_stages.gif", width=960, fps=12, colors=96), 2), "MB")


if __name__ == "__main__":
    main()
    import os
    import sys
    sys.stdout.flush()
    os._exit(0)
