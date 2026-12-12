#!/usr/bin/env python3
"""보행 학습 두 번(b_legged 3000회, c_progress 1500회)의 텐서보드 기록을 한 그림과 csv 로 만든다 (.venv-rl 로 실행)."""

import csv
import glob
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib import font_manager
from tensorboard.backend.event_processing.event_accumulator import EventAccumulator

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "docs" / "assets" / "rl"
FIRST, SECOND = 3000, 1500                       # 첫 학습에서 쓴 갱신 횟수, 이어 학습한 횟수
BLUE, ORANGE, INK, MUTED, GRID = "#257de0", "#f47230", "#191919", "#666666", "#e6e6e6"

for f in ("NanumGothic.ttf", "NanumGothicBold.ttf"):
    font_manager.fontManager.addfont(f"/usr/share/fonts/truetype/nanum/{f}")
plt.rcParams.update({"font.family": "NanumGothic", "axes.unicode_minus": False, "font.size": 10})


def load(run: str) -> dict:
    """태그 -> {갱신 번호: 값}. 같은 번호가 두 파일에 있으면 나중 파일(다시 시작한 쪽)의 값을 쓴다."""
    out: dict = {}
    for path in sorted(glob.glob(str(ROOT / "logs" / "walk" / run / "events.out.tfevents.*"))):
        ea = EventAccumulator(path, size_guidance={"scalars": 0})
        ea.Reload()
        for tag in ea.Tags()["scalars"]:
            out.setdefault(tag, {}).update({e.step: e.value for e in ea.Scalars(tag)})
    return out


def smooth(y: np.ndarray, k: int = 25) -> np.ndarray:
    pad = np.concatenate([np.full(k // 2, y[0]), y, np.full(k - 1 - k // 2, y[-1])])
    return np.convolve(pad, np.ones(k) / k, mode="valid")


b, c = load("b_legged"), load("c_progress")
tags = sorted(set(b) | set(c))
rows = []                                         # (전체 갱신 번호, 학습 이름, 그 학습 안의 번호, {태그: 값})
for it in range(FIRST):
    rows.append((it, "b_legged", it, {t: b[t][it] for t in b if it in b[t]}))
for it in range(SECOND):
    rows.append((FIRST + it, "c_progress", it, {t: c[t][it] for t in c if it in c[t]}))
OUT.mkdir(parents=True, exist_ok=True)
with open(OUT / "curves.csv", "w", newline="") as fh:
    w = csv.writer(fh)
    w.writerow(["iteration", "run", "run_iteration"] + tags)
    for it, run, rit, vals in rows:
        w.writerow([it, run, rit] + [f"{vals[t]:.6g}" if t in vals else "" for t in tags])


def series(tag):
    xs = np.array([r[0] for r in rows if tag in r[3]])
    ys = np.array([r[3][tag] for r in rows if tag in r[3]])
    return xs, ys


PANELS = [
    ("평균 보상 (에피소드 합)", [("Train/mean_reward", None)]),
    ("평균 에피소드 길이 (스텝, 1000 스텝 = 20초)", [("Train/mean_episode_length", None)]),
    ("지형 난이도 평균 (0 ~ 9)", [("Curriculum/terrain_level", "모든 칸"), ("Curriculum/stairs_up_level", "오르는 계단 칸")]),
    ("넘어져서 끝난 에피소드의 비율", [("Episode/fell", None)]),
    ("탐색 표준편차 평균 (행동 잡음)", [("Policy/mean_std", None)]),
    ("토크가 한도에 닿은 비율 (이어 학습 때부터 기록)", [("Sim/torque_saturation", None)]),
]
fig, axes = plt.subplots(2, 3, figsize=(13.5, 6.6), dpi=150)
summary = {}
for ax, (title, items) in zip(axes.ravel(), PANELS):
    for (tag, name), color in zip(items, (BLUE, ORANGE)):
        x, y = series(tag)
        ax.plot(x, y, color=color, lw=0.6, alpha=0.25)
        ax.plot(x, smooth(y), color=color, lw=2.0, label=name)
        ax.annotate(f"{y[-25:].mean():.3g}", (x[-1], smooth(y)[-1]), xytext=(4, 0), textcoords="offset points",
                    va="center", fontsize=9, color=INK)
        summary[tag] = dict(first=float(y[0]), at_3000=float(y[x < FIRST][-25:].mean()) if (x < FIRST).any() else None,
                            last=float(y[-25:].mean()))
    ax.axvline(FIRST, color=MUTED, lw=1.0, ls=(0, (4, 3)))
    ax.set_title(title, loc="left", fontsize=11, color=INK)
    ax.set_xlim(0, FIRST + SECOND)
    ax.set_xticks(range(0, FIRST + SECOND + 1, 1000))
    ax.margins(x=0)
    ax.grid(True, color=GRID, lw=0.8)
    ax.tick_params(colors=MUTED, length=0)
    for side in ("top", "right", "left"):
        ax.spines[side].set_visible(False)
    ax.spines["bottom"].set_color(GRID)
    if len(items) > 1:
        ax.legend(frameon=False, fontsize=9, loc="lower right")
for ax in axes[1]:
    ax.set_xlabel("정책 갱신 횟수 (3000 뒤는 progress 보상을 넣고 이어 학습)", color=MUTED, fontsize=9)
top = axes[0, 0]
top.annotate("이어 학습 시작", (FIRST, top.get_ylim()[0]), xytext=(-4, 6), textcoords="offset points", ha="right",
             fontsize=9, color=MUTED)
fig.suptitle("Hotdog 보행 정책 학습 곡선: Go2 4096대, PPO, 갱신 한 번에 24 스텝 (굵은 선은 25회 이동 평균)",
             x=0.01, ha="left", fontsize=12, color=INK)
fig.tight_layout(rect=(0, 0, 0.99, 0.95))
fig.savefig(OUT / "curves.png", facecolor="white")
for tag, s in summary.items():
    print(tag, {k: (round(v, 4) if v is not None else None) for k, v in s.items()})
print("rows", len(rows), "tags", len(tags))
