#!/usr/bin/env python3
"""Hotdog 보행 정책을 학습한다 (GPU, 학습용 가상환경 .venv-rl 에서 실행).

    .venv-rl/bin/python scripts/train_walk.py                        # 처음부터 (기본 2000번 갱신, 약 40분)
    .venv-rl/bin/python scripts/train_walk.py --resume logs/walk/<run>/model_1000.pt --iterations 1000
    .venv-rl/bin/python scripts/train_walk.py --export logs/walk/<run>/model_2000.pt   # 건물 장면용으로 내보내기

학습이 끝나면 마지막 체크포인트를 policies/walk.npz 로 내보낸다. 건물 장면(.venv)은 이 파일만 읽으므로
PyTorch 가 필요 없다 (hotdog/control/walk.py). 진행 상황은 tensorboard --logdir logs/walk 로 본다.
"""

import argparse
import dataclasses
import datetime
import json
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import numpy as np
import torch


def runner_cfg(iterations: int, num_envs: int, entropy: float = 0.005) -> dict:
    from mujoco_playground._src.rl.rsl_rl import rsl_config as rc

    actor = rc.RslRlMLPModelCfg(hidden_dims=(512, 256, 128), obs_normalization=True,
                                distribution_cfg=rc.RslRlDistributionCfg(init_std=1.0))
    critic = rc.RslRlMLPModelCfg(hidden_dims=(512, 256, 128), obs_normalization=True)
    cfg = rc.RslRlOnPolicyRunnerCfg(
        nworld=num_envs, max_iterations=iterations, num_steps_per_env=24, save_interval=250,
        experiment_name="walk", obs_groups={"actor": ["policy"], "critic": ["critic"]},
        actor=actor, critic=critic,
        algorithm=rc.RslRlPpoAlgorithmCfg(learning_rate=1e-3, entropy_coef=entropy, num_learning_epochs=5,
                                          num_mini_batches=4, gamma=0.99, lam=0.95, desired_kl=0.01))
    return dataclasses.asdict(cfg)


def export_npz(checkpoint: Path, out: Path) -> None:
    """체크포인트의 정책(관측 정규화 + MLP)을 numpy 배열로 저장한다."""
    state = torch.load(checkpoint, map_location="cpu", weights_only=False)
    actor = state.get("actor_state_dict") or state.get("model_state_dict")
    arrays, k = {}, 0
    for name, value in actor.items():
        if name.startswith("obs_normalizer.") and name.split(".")[-1] in ("_mean", "_std"):
            arrays["obs_" + name.split(".")[-1].strip("_")] = value.numpy().reshape(-1)
        elif name.startswith("mlp.") and name.endswith(".weight"):
            idx = name.split(".")[1]
            arrays[f"w{k}"] = value.numpy()
            arrays[f"b{k}"] = actor[f"mlp.{idx}.bias"].numpy()
            k += 1
    arrays["layers"] = np.array(k)
    arrays["obs_eps"] = np.array(1e-2)          # rsl_rl EmpiricalNormalization 의 기본값
    from hotdog.rl import env as E
    arrays["action_scale"] = np.array(E.ACTION_SCALE)
    arrays["base_height"] = np.array(E.BASE_HEIGHT)
    arrays["scan_x"] = E.SCAN_X.numpy()
    arrays["scan_y"] = E.SCAN_Y.numpy()
    from hotdog.robot.go2 import HOME_LEG_QPOS
    arrays["default_leg"] = HOME_LEG_QPOS.astype(np.float64)   # 행동은 이 자세에서의 관절 각도 차이
    out.parent.mkdir(parents=True, exist_ok=True)
    np.savez(out, **arrays)
    print(f"내보냄: {out}  (층 {k}개, 관측 {arrays['w0'].shape[1]}개)")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--iterations", type=int, default=2000)
    ap.add_argument("--num-envs", type=int, default=4096)
    ap.add_argument("--resume", type=Path)
    ap.add_argument("--export", type=Path, help="학습하지 않고 이 체크포인트만 내보낸다")
    ap.add_argument("--out", type=Path, default=ROOT / "policies" / "walk.npz")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--entropy", type=float, default=0.005, help="PPO 엔트로피 계수 (탐색 잡음을 키우려는 힘)")
    args = ap.parse_args()

    if args.export:
        export_npz(args.export, args.out)
        return

    import warp as wp
    from rsl_rl.runners import OnPolicyRunner

    from hotdog.rl.env import EnvConfig, HotdogWalkEnv

    wp.config.quiet = True
    torch.manual_seed(args.seed)
    run = datetime.datetime.now().strftime("%Y%m%d-%H%M%S")
    log_dir = ROOT / "logs" / "walk" / run
    log_dir.mkdir(parents=True, exist_ok=True)
    cfg = EnvConfig(num_envs=args.num_envs)
    env = HotdogWalkEnv(cfg, seed=args.seed)
    train_cfg = runner_cfg(args.iterations, args.num_envs, args.entropy)
    (log_dir / "config.json").write_text(json.dumps({"env": dataclasses.asdict(cfg), "runner": train_cfg},
                                                    indent=2, default=str, ensure_ascii=False))
    runner = OnPolicyRunner(env, train_cfg, log_dir=str(log_dir), device="cuda:0")
    if args.resume:
        runner.load(str(args.resume), load_cfg={"actor": True, "critic": True, "optimizer": True, "iteration": False})
    runner.learn(num_learning_iterations=args.iterations, init_at_random_ep_len=True)
    last = sorted(log_dir.glob("model_*.pt"), key=lambda p: int(p.stem.split("_")[1]))[-1]
    export_npz(last, args.out)
    sys.stdout.flush()
    os._exit(0)


if __name__ == "__main__":
    main()
