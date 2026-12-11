#!/usr/bin/env bash
# MuJoCo Menagerie 에서 Unitree Go2 와 Skydio X2(정찰 드론) 모델만 third_party/ 로 받는다.
# ~/mujoco_menagerie 가 이미 있으면 받을 필요가 없다 (hotdog/robot/go2.py 와 x2.py 가 거기서도 찾는다).
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
DEST="$ROOT/third_party/mujoco_menagerie"
if [ -f "$DEST/unitree_go2/go2.xml" ] && [ -f "$DEST/skydio_x2/x2.xml" ]; then
  echo "이미 있음: $DEST/unitree_go2, $DEST/skydio_x2"; exit 0
fi
if [ ! -d "$DEST/.git" ]; then
  mkdir -p "$ROOT/third_party"
  git clone --depth 1 --filter=blob:none --sparse https://github.com/google-deepmind/mujoco_menagerie.git "$DEST"
fi
git -C "$DEST" sparse-checkout set unitree_go2 skydio_x2      # Go2 만 받아 둔 예전 폴더에는 X2 를 더 받는다
echo "받음: $DEST/unitree_go2, $DEST/skydio_x2"
