#!/usr/bin/env python3
"""학습 체크포인트 몇 개를 numpy 정책(build/readme_media/pol/*.npz)으로 내보낸다. 탐색 표준편차도 함께 (.venv-rl 로 실행)."""

import sys
from pathlib import Path

import numpy as np
import torch

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts"))

from train_walk import policy_arrays  # noqa: E402

OUT = ROOT / "build" / "readme_media" / "pol"
RUNS = {"b": ("b_legged", (0, 100, 200, 300, 500, 1000, 2000, 3000)), "c": ("c_progress", (1499,))}

OUT.mkdir(parents=True, exist_ok=True)
for tag, (run, iterations) in RUNS.items():
    for it in iterations:
        ckpt = ROOT / "logs" / "walk" / run / f"model_{it}.pt"
        arrays = policy_arrays(ckpt)
        actor = torch.load(ckpt, map_location="cpu", weights_only=False)["actor_state_dict"]
        arrays["explore_std"] = actor["distribution.std_param"].numpy().astype(np.float64)
        np.savez(OUT / f"{tag}_{it}.npz", **arrays)
        print(f"{run}/model_{it}.pt -> {tag}_{it}.npz  (탐색 표준편차 평균 {arrays['explore_std'].mean():.3f})")
