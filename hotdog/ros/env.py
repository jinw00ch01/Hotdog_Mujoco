"""ROS 2 의 파이썬 패키지(rclpy, 메시지)를 이 프로젝트의 가상환경에서 쓸 수 있게 한다.

시뮬레이터는 가상환경(.venv)의 MuJoCo 4 와 numpy 2 가 필요하고, rclpy 는 시스템 파이썬(3.12)용으로 깔려 있다.
둘 다 파이썬 3.12 라서, ROS 환경을 잡은 뒤(source ... setup.bash → PYTHONPATH) 가상환경 파이썬에서 그대로
불러올 수 있다. rclpy 가 쓰는 yaml 만 시스템 패키지 폴더에 있어서 그 폴더를 검색 경로 맨 뒤에 더한다
(맨 뒤라서 가상환경의 numpy 가 먼저 잡힌다).
"""

from __future__ import annotations

import os
import sys

SYSTEM_PACKAGES = "/usr/lib/python3/dist-packages"
HELP = ("먼저 ROS 2 와 이 저장소의 워크스페이스 환경을 잡으세요:\n"
        "    source /opt/ros/jazzy/setup.bash\n"
        "    source build/ros2/install/setup.bash      # scripts/ros_build.sh 가 만든다\n"
        "scripts/ros_up.sh 는 이 과정을 대신 해 줍니다.")


def setup() -> None:
    """rclpy 와 hotdog_msgs 를 불러올 수 있게 한다. 안 되면 무엇을 해야 하는지 적어서 알린다."""
    if "AMENT_PREFIX_PATH" not in os.environ:
        raise RuntimeError("ROS 2 환경이 잡혀 있지 않습니다. " + HELP)
    if SYSTEM_PACKAGES not in sys.path and os.path.isdir(SYSTEM_PACKAGES):
        sys.path.append(SYSTEM_PACKAGES)
    try:
        import rclpy  # noqa: F401
    except ImportError as e:
        raise RuntimeError(f"rclpy 를 불러오지 못했습니다 ({e}). " + HELP) from e
    try:
        import hotdog_msgs.msg  # noqa: F401
    except ImportError as e:
        raise RuntimeError(f"hotdog_msgs 를 불러오지 못했습니다 ({e}). 워크스페이스를 빌드했는지 확인하세요. " + HELP) from e
