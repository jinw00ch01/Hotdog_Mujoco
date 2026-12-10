#!/usr/bin/env python3
"""Hotdog 보행 정책을 학습한다 (GPU, 학습용 가상환경 .venv-rl 에서 실행).

    .venv-rl/bin/python scripts/train_walk.py --run logs/walk/stairs --iterations 2000     # 약 45분
        # 그 폴더에 체크포인트가 있으면 가장 최근 것에서 이어서 2000번째 갱신까지 (중간에 멈췄을 때 같은 명령을 다시 실행)
    .venv-rl/bin/python scripts/train_walk.py --resume logs/walk/<run>/model_1000.pt --iterations 1000   # 새 폴더에서 이어 학습
    .venv-rl/bin/python scripts/train_walk.py --export logs/walk/<run>/model_2000.pt   # 건물 장면용으로 내보내기
    .venv-rl/bin/python scripts/train_walk.py --check logs/walk/<run>/model_2000.pt    # 내보낸 정책이 학습 쪽과 같은 행동을 내는지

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


def runner_cfg(iterations: int, num_envs: int, entropy: float = 0.003) -> dict:
    from mujoco_playground._src.rl.rsl_rl import rsl_config as rc

    actor = rc.RslRlMLPModelCfg(hidden_dims=(512, 256, 128), obs_normalization=True,
                                distribution_cfg=rc.RslRlDistributionCfg(init_std=1.0))
    critic = rc.RslRlMLPModelCfg(hidden_dims=(512, 256, 128), obs_normalization=True)
    cfg = rc.RslRlOnPolicyRunnerCfg(
        nworld=num_envs, max_iterations=iterations, num_steps_per_env=24, save_interval=100,
        experiment_name="walk", obs_groups={"actor": ["policy"], "critic": ["critic"]},
        actor=actor, critic=critic,
        algorithm=rc.RslRlPpoAlgorithmCfg(learning_rate=1e-3, entropy_coef=entropy, num_learning_epochs=5,
                                          num_mini_batches=4, gamma=0.99, lam=0.95, desired_kl=0.01))
    return dataclasses.asdict(cfg)


def policy_arrays(checkpoint: Path) -> dict:
    """체크포인트의 정책(관측 정규화 + MLP)을 numpy 배열로 꺼낸다."""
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
    from hotdog.rl import model as M
    arrays["kp"], arrays["kd"] = np.array(M.KP), np.array(M.KD)   # 학습 때의 PD 이득과 제어 주기도 함께 내보낸다
    arrays["control_dt"] = np.array(E.CONTROL_DT)
    return arrays


def export_npz(checkpoint: Path, out: Path) -> None:
    arrays = policy_arrays(checkpoint)
    k = int(arrays["layers"])
    out.parent.mkdir(parents=True, exist_ok=True)
    np.savez(out, **arrays)
    print(f"내보냄: {out}  (층 {k}개, 관측 {arrays['w0'].shape[1]}개)")


def check_export(checkpoint: Path, steps: int = 50) -> float:
    """같은 관측에 학습 쪽 정책(rsl_rl)과 건물 쪽 정책(numpy 로 내보낸 것)이 같은 행동을 내는지 본다."""
    import tempfile

    import warp as wp
    from rsl_rl.runners import OnPolicyRunner

    from hotdog.control.walk import WalkPolicy
    from hotdog.rl.env import EnvConfig, HotdogWalkEnv

    wp.config.quiet = True
    with tempfile.TemporaryDirectory() as tmp:
        out = Path(tmp) / "policy.npz"
        export_npz(checkpoint, out)
        exported = WalkPolicy(out)
    env = HotdogWalkEnv(EnvConfig(num_envs=64, lin_vel_obs=exported.lin_vel), seed=0)
    runner = OnPolicyRunner(env, runner_cfg(1, 64), log_dir=None, device="cuda:0")
    runner.load(str(checkpoint), load_cfg={"actor": True, "critic": True, "optimizer": False, "iteration": False})
    policy = runner.get_inference_policy(device="cuda:0")
    obs, worst = env.get_observations(), 0.0
    with torch.no_grad():
        for _ in range(steps):                       # 걷는 동안의 여러 관측에서 비교
            action = policy(obs)
            mine = np.stack([exported(o) for o in obs["policy"].cpu().numpy().astype(np.float64)])
            worst = max(worst, float(np.abs(mine - action.cpu().numpy()).max()))
            obs, *_ = env.step(action)
    print(f"학습 쪽과 내보낸 정책의 행동 차이 (최대): {worst:.2e}  ->  {'일치' if worst < 1e-3 else '불일치'}")
    return worst


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--iterations", type=int, default=2000)
    ap.add_argument("--num-envs", type=int, default=4096)
    ap.add_argument("--resume", type=Path)
    ap.add_argument("--run", type=Path, help="학습 폴더. 체크포인트가 있으면 가장 최근 것에서 --iterations 번째까지 이어 간다")
    ap.add_argument("--export", type=Path, help="학습하지 않고 이 체크포인트만 내보낸다")
    ap.add_argument("--check", type=Path, help="이 체크포인트를 내보낸 정책이 학습 쪽과 같은 행동을 내는지 확인한다")
    ap.add_argument("--out", type=Path, default=ROOT / "policies" / "walk.npz")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--preset", choices=("legged", "mjlab"), default="legged", help="보상과 넘어짐 판정 묶음")
    ap.add_argument("--no-lin-vel", action="store_true", help="정책 관측에서 몸통 속도를 뺀다")
    ap.add_argument("--entropy", type=float, default=0.003, help="PPO 엔트로피 계수 (탐색 잡음을 키우려는 힘)")
    args = ap.parse_args()

    if args.export:
        export_npz(args.export, args.out)
        return
    if args.check:
        worst = check_export(args.check)
        sys.stdout.flush()
        os._exit(0 if worst < 1e-3 else 1)

    import warp as wp
    from rsl_rl.runners import OnPolicyRunner

    from hotdog.rl.env import REWARDS, EnvConfig, HotdogWalkEnv

    wp.config.quiet = True
    torch.manual_seed(args.seed)
    number = lambda p: int(p.stem.split("_")[1])
    log_dir = args.run or ROOT / "logs" / "walk" / datetime.datetime.now().strftime("%Y%m%d-%H%M%S")
    log_dir.mkdir(parents=True, exist_ok=True)
    saved = sorted(log_dir.glob("model_*.pt"), key=number)
    done = number(saved[-1]) if saved else 0          # 이 폴더에서 이미 끝낸 갱신 횟수
    if done >= args.iterations:
        export_npz(saved[-1], args.out)
        return
    cfg = EnvConfig(num_envs=args.num_envs, rewards=dict(REWARDS[args.preset]), lin_vel_obs=not args.no_lin_vel,
                    fall_on="thigh" if args.preset == "mjlab" else "base")
    env = HotdogWalkEnv(cfg, seed=args.seed + done)
    train_cfg = runner_cfg(args.iterations, args.num_envs, args.entropy)
    (log_dir / "config.json").write_text(json.dumps({"env": dataclasses.asdict(cfg), "runner": train_cfg},
                                                    indent=2, default=str, ensure_ascii=False))
    runner = OnPolicyRunner(env, train_cfg, log_dir=str(log_dir), device="cuda:0")
    if saved:
        print(f"이어서 학습: {saved[-1]}", flush=True)
        runner.load(str(saved[-1]), load_cfg={"actor": True, "critic": True, "optimizer": True, "iteration": True})
        if (log_dir / "levels.pt").exists():
            env.load_levels(log_dir / "levels.pt")
    elif args.resume:
        runner.load(str(args.resume), load_cfg={"actor": True, "critic": True, "optimizer": True, "iteration": False})
    save = runner.save

    def save_with_levels(path, *a, **kw):             # 체크포인트마다 로봇들의 난이도 배치도 저장
        save(path, *a, **kw)
        env.save_levels(log_dir / "levels.pt")
    runner.save = save_with_levels
    runner.learn(num_learning_iterations=args.iterations - done, init_at_random_ep_len=not saved)
    last = sorted(log_dir.glob("model_*.pt"), key=number)[-1]
    export_npz(last, args.out)
    sys.stdout.flush()
    os._exit(0)


if __name__ == "__main__":
    main()
