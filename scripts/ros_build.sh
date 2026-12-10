#!/usr/bin/env bash
# ROS 2 워크스페이스(ros2/)를 build/ros2 아래에 빌드한다. 인자는 colcon build 에 그대로 넘긴다.
#
#   scripts/ros_build.sh
#   source build/ros2/install/setup.bash
set -eo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ROS_DISTRO_DIR="${ROS_DISTRO_DIR:-/opt/ros/jazzy}"
if [ ! -f "$ROS_DISTRO_DIR/setup.bash" ]; then
  echo "ROS 2 를 찾지 못했습니다: $ROS_DISTRO_DIR (다른 곳에 있으면 ROS_DISTRO_DIR 로 알려 주세요)" >&2
  exit 1
fi
source "$ROS_DISTRO_DIR/setup.bash"
cd "$REPO"
colcon --log-base build/ros2/log build --base-paths ros2 --build-base build/ros2/build \
  --install-base build/ros2/install --cmake-args -DCMAKE_BUILD_TYPE=Release "$@"
