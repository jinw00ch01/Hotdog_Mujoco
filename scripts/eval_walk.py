#!/usr/bin/env python3
"""학습한 정책이 계단을 단 높이별 · 명령 속도별로 얼마나 오르내리는지 잰다 (GPU, .venv-rl).

    .venv-rl/bin/python scripts/eval_walk.py logs/walk/<run>/model_1000.pt
    .venv-rl/bin/python scripts/eval_walk.py logs/walk/<run>/model_1000.pt --levels 5 7 --speed 0.3 0.45 0.6 0.75

학습 지형의 계단 칸 가운데에 로봇을 놓고 한 방향으로 곧게 걸으라고 명령한 뒤, 정해진 시간 안에 계단 끝(가운데에서
3.5 m)까지 간 비율, 그 전에 넘어진 비율, 넘어지지 않았는데 끝날 때 서 있던 비율(마지막 2초 동안 10 cm 도 못 감)을
출력한다. 느린 명령에서 서 버리는 버릇은 맨 뒤 숫자에 드러난다. 학습 중에 돌려도 된다.
"""

import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts"))

import numpy as np
import torch


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("checkpoint", type=Path)
    ap.add_argument("--levels", type=int, nargs="+", default=[3, 5, 6, 7, 8, 9])
    ap.add_argument("--per-case", type=int, default=128, help="단 높이와 방향마다 로봇 수")
    ap.add_argument("--speed", type=float, nargs="+", default=[0.6], help="명령 속도들 (m/s)")
    ap.add_argument("--seconds", type=float, default=12.0)
    ap.add_argument("--nominal", action="store_true", help="마찰 · PD 이득 · 질량을 흔들지 않는다 (건물 장면과 같은 값)")
    ap.add_argument("--goal", type=float, default=3.5)
    ap.add_argument("--fall-on", choices=("base", "thigh"), default="base",
                    help="넘어짐 판정 (학습 때와 같게: legged 묶음은 base, mjlab 묶음은 thigh)")
    args = ap.parse_args()

    import warp as wp
    from train_walk import policy_arrays

    from hotdog.rl.env import CONTROL_DT, EnvConfig, HotdogWalkEnv

    wp.config.quiet = True
    z = policy_arrays(args.checkpoint)
    dev = torch.device("cuda:0")
    t = lambda a: torch.as_tensor(np.asarray(a), dtype=torch.float32, device=dev)
    mean, std, eps = t(z["obs_mean"]), t(z["obs_std"]), float(z["obs_eps"])
    layers = [(t(z[f"w{i}"]), t(z[f"b{i}"])) for i in range(int(z["layers"]))]

    def policy(obs):
        x = (obs - mean) / (std + eps)
        for i, (w, b) in enumerate(layers):
            x = x @ w.T + b
            if i < len(layers) - 1:
                x = torch.nn.functional.elu(x)
        return x

    cases = [(speed, kind, lv) for speed in args.speed for kind in ("stairs_up", "stairs_down") for lv in args.levels]
    n = len(cases) * args.per_case
    fixed = dict(friction=(1.0, 1.0), kp_scale=(1.0, 1.0), added_mass=(0.0, 0.0)) if args.nominal else {}
    cfg = EnvConfig(num_envs=n, episode_s=args.seconds, obs_noise=False, push_s=1e9, command_s=(1e9, 2e9),
                    fall_on=args.fall_on, lin_vel_obs=z["w0"].shape[1] == 183, **fixed)
    env = HotdogWalkEnv(cfg, seed=7)
    env.curriculum = False
    kinds = env.terrain.kinds
    case_of = torch.arange(n, device=dev) // args.per_case
    speed = torch.tensor([c[0] for c in cases], device=dev)[case_of]
    for i, (_, kind, lv) in enumerate(cases):
        cols = torch.tensor([c for c, k in enumerate(kinds) if k == kind], device=dev)
        sel = case_of == i
        env.level[sel] = lv
        env.column[sel] = cols[torch.randint(len(cols), (int(sel.sum()),), device=dev)]
    everyone = torch.ones(n, dtype=torch.bool, device=dev)
    env._randomize_dynamics(everyone)
    env._reset_envs(everyone)
    env.episode_length_buf[:] = 0

    def command():
        env.commands[:, 0], env.commands[:, 1] = speed, 0.0
        env.heading_mode[:] = True
        env.heading_target[:] = 0.0
        env.cmd_left[:] = 1e9
        env._heading_command()

    command()
    obs = env._observations()
    alive = torch.ones(n, dtype=torch.bool, device=dev)
    fell = torch.zeros(n, dtype=torch.bool, device=dev)
    reached = torch.zeros(n, dtype=torch.bool, device=dev)
    far = torch.zeros(n, device=dev)
    start = env.start_xy.clone()
    window = int(round(2.0 / CONTROL_DT))            # 끝날 때 서 있었는지: 마지막 2초 동안 간 거리
    before_window = env.qpos[:, :2].clone()
    with torch.no_grad():
        for k in range(env.max_episode_length):
            before = (env.qpos[:, :2] - start).norm(dim=1)
            far = torch.where(alive, torch.maximum(far, torch.nan_to_num(before)), far)
            reached |= alive & (before >= args.goal)
            if k == env.max_episode_length - window:
                before_window = env.qpos[:, :2].clone()
            if k == env.max_episode_length - 1:
                stopped = alive & ~reached & ((env.qpos[:, :2] - before_window).norm(dim=1) < 0.1)
            obs, _, done, extras = env.step(policy(obs["policy"]))
            done = done.bool()
            fell |= alive & done & ~extras["time_outs"] & ~reached
            alive &= ~done
            command()
            obs = env._observations()
    riser = lambda lv: cfg.terrain.riser[0] + (cfg.terrain.riser[1] - cfg.terrain.riser[0]) * lv / (cfg.terrain.levels - 1)
    print(f"{args.checkpoint}  ({args.seconds:.0f}초, 경우마다 {args.per_case}대, "
          f"{'마찰 · 이득 · 질량 고정' if args.nominal else '마찰 · 이득 · 질량 무작위'})")
    for i, (v, kind, lv) in enumerate(cases):
        sel = case_of == i
        print(f"명령 {v:.2f} m/s  {'오르기' if kind == 'stairs_up' else '내리기'}  난이도 {lv}  단 높이 {riser(lv) * 100:4.1f} cm:"
              f"  끝까지 {reached[sel].float().mean().item():.2f}  넘어짐 {fell[sel].float().mean().item():.2f}"
              f"  서 있음 {stopped[sel].float().mean().item():.2f}  평균 최대 이동 {far[sel].mean().item():.2f} m")
    sys.stdout.flush()
    import os
    os._exit(0)


if __name__ == "__main__":
    main()
