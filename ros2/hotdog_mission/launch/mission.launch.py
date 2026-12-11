"""임무 노드만 띄운다. 시뮬레이터, HUD 와 함께 띄우려면 hotdog.launch.py 나 저장소의 scripts/ros_up.sh 를 쓴다."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("top_floor", default_value="0", description="이 층까지 수색 (0 이면 꼭대기까지)"),
        DeclareLaunchArgument("return_home", default_value="true", description="다 끝나면 출입구로 돌아온다"),
        DeclareLaunchArgument("autostart", default_value="true", description="도면과 odom 을 받으면 바로 시작한다"),
        DeclareLaunchArgument("namespace", default_value="hotdog1", description="로봇의 네임스페이스 (토픽이 그 아래에 놓인다)"),
        Node(package="hotdog_mission", executable="mission_node", name="hotdog_mission", output="screen",
             namespace=LaunchConfiguration("namespace"),
             parameters=[{
                 "top_floor": ParameterValue(LaunchConfiguration("top_floor"), value_type=int),
                 "return_home": ParameterValue(LaunchConfiguration("return_home"), value_type=bool),
                 "autostart": ParameterValue(LaunchConfiguration("autostart"), value_type=bool),
             }]),
    ])
