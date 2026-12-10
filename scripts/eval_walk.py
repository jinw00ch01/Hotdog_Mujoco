#!/usr/bin/env python3
"""학습한 정책이 계단을 단 높이별로 얼마나 오르내리는지 잰다 (GPU, .venv-rl).

    .venv-rl/bin/python scripts/eval_walk.py logs/walk/<run>/model_1000.pt
    .venv-rl/bin/python scripts/eval_walk.py logs/walk/<run>/model_1000.pt --levels 5 6 7 8 --speed 0.6

학습 지형의 계단 칸 가운데에 로봇을 놓고 한 방향으로 곧게 걸으라고 명령한 뒤, 정해진 시간 안에
계단 끝(가운데에서 3.5 m)까지 간 비율과 넘어진 비율을 단 높이마다 출력한다. 학습 중에 돌려도 된다.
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
    ap.add_argument("--speed", type=float, default=0.6)
    ap.add_argument("--seconds", type=float, default=12.0)
    ap.add_argument("--goal", type=float, default=3.5)
    ap.add_argument("--fall-on", choices=("base", "thigh"), default="base",
                    help="넘어짐 판정 (학습 때와 같게: legged 묶음은 base, mjlab 묶음은 thigh)")
    args = ap.parse_args()

    import warp as wp
    from train_walk import policy_arrays

    from hotdog.rl.env import EnvConfig, HotdogWalkEnv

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

    cases = [(kind, lv) for kind in ("stairs_up", "stairs_down") for lv in args.levels]
    n = len(cases) * args.per_case
    cfg = EnvConfig(num_envs=n, episode_s=args.seconds, obs_noise=False, push_s=1e9, command_s=(1e9, 2e9),
                    fall_on=args.fall_on, lin_vel_obs=z["w0"].shape[1] == 183)
    env = HotdogWalkEnv(cfg, seed=7)
    env.curriculum = False
    kinds = env.terrain.kinds
    case_of = torch.arange(n, device=dev) // args.per_case
    for i, (kind, lv) in enumerate(cases):
        cols = torch.tensor([c for c, k in enumerate(kinds) if k == kind], device=dev)
        sel = case_of == i
        env.level[sel] = lv
        env.column[sel] = cols[torch.randint(len(cols), (int(sel.sum()),), device=dev)]
    env._reset_envs(torch.ones(n, dtype=torch.bool, device=dev))
    env.episode_length_buf[:] = 0

    def command():
        env.commands[:, 0], env.commands[:, 1] = args.speed, 0.0
        env.heading_mode[:] = True
        env.heading_target[:] = 0.0
        env.cmd_left[:] = 1e9
        env._heading_command()

    command()
    obs = env._observations()
    alive = torch.ones(n, dtype=torch.bool, device=dev)
    fell = torch.zeros(n, dtype=torch.bool, device=dev)
    far = torch.zeros(n, device=dev)
    start = env.start_xy.clone()
    with torch.no_grad():
        for _ in range(env.max_episode_length):
            before = (env.qpos[:, :2] - start).norm(dim=1)
            far = torch.where(alive, torch.maximum(far, torch.nan_to_num(before)), far)
            obs, _, done, extras = env.step(policy(obs["policy"]))
            done = done.bool()
            fell |= alive & done & ~extras["time_outs"]
            alive &= ~done
            command()
            obs = env._observations()
    riser = lambda lv: cfg.terrain.riser[0] + (cfg.terrain.riser[1] - cfg.terrain.riser[0]) * lv / (cfg.terrain.levels - 1)
    print(f"{args.checkpoint}  (명령 {args.speed} m/s, {args.seconds:.0f}초, 경우마다 {args.per_case}대)")
    for i, (kind, lv) in enumerate(cases):
        sel = case_of == i
        print(f"{'오르기' if kind == 'stairs_up' else '내리기'}  난이도 {lv}  단 높이 {riser(lv) * 100:4.1f} cm:"
              f"  끝까지 {(far[sel] >= args.goal).float().mean().item():.2f}"
              f"  넘어짐 {fell[sel].float().mean().item():.2f}  평균 최대 이동 {far[sel].mean().item():.2f} m")
    sys.stdout.flush()
    import os
    os._exit(0)


if __name__ == "__main__":
    main()
