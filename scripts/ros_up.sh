#!/usr/bin/env bash
# Hotdog 를 ROS 2 로 띄운다: 시뮬레이터 + 로봇마다 C++ 임무 노드 + 정찰 · 배정 노드 + 웹 HUD (http://127.0.0.1:8080).
#
#   scripts/ros_up.sh                              # 드론 정찰 → Go2 두 대 출동, 실제 속도
#   scripts/ros_up.sh autostart:=false             # HUD 의 "임무 개시" 단추 (또는 대상마다의 단추)를 누르면 시작
#   scripts/ros_up.sh robots:=1 scout:=false       # Go2 한 대, 드론 정찰 없이 (화재 층을 미리 안다)
#   scripts/ros_up.sh scenario:=all top_floor:=2   # 모든 층에 불이 난 건물에서 2층까지만
#   scripts/ros_up.sh rate:=0 exit_when_done:=true # 가장 빠르게 돌리고 끝나면 내린다
#
# 인자는 ros2 launch 에 그대로 넘긴다 (ros2/hotdog_mission/launch/hotdog.launch.py 참고).
# 워크스페이스가 빌드되어 있지 않거나 소스가 바뀌었으면 먼저 빌드한다.
# 토픽은 이 컴퓨터 밖으로 나가지 않게 해 둔다 (ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST). 다른 컴퓨터에서
# 보려면 그 값을 SUBNET 으로 주고 hud_host:=0.0.0.0 을 붙인다.
set -eo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
"$REPO/scripts/ros_build.sh" --event-handlers console_cohesion- status- > /dev/null
source "${ROS_DISTRO_DIR:-/opt/ros/jazzy}/setup.bash"
source "$REPO/build/ros2/install/setup.bash"
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"
export HOTDOG_REPO="$REPO"
exec ros2 launch hotdog_mission hotdog.launch.py repo:="$REPO" "$@"
