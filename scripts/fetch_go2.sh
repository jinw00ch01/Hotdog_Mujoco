#!/usr/bin/env bash
# MuJoCo Menagerie 에서 Unitree Go2 모델만 third_party/ 로 받는다.
# ~/mujoco_menagerie 가 이미 있으면 받을 필요가 없다 (hotdog/robot/go2.py 가 거기서도 찾는다).
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
DEST="$ROOT/third_party/mujoco_menagerie"
if [ -f "$DEST/unitree_go2/go2.xml" ]; then
  echo "이미 있음: $DEST/unitree_go2"; exit 0
fi
mkdir -p "$ROOT/third_party"
git clone --depth 1 --filter=blob:none --sparse https://github.com/google-deepmind/mujoco_menagerie.git "$DEST"
git -C "$DEST" sparse-checkout set unitree_go2
echo "받음: $DEST/unitree_go2"
