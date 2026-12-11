"""Hotdog 전체를 ROS 2 로 띄운다: 시뮬레이터(파이썬, MuJoCo) + 임무 노드(C++) + 웹 HUD.

    ros2 launch hotdog_mission hotdog.launch.py repo:=/path/to/Hotdog_Mujoco

시뮬레이터는 저장소의 가상환경(.venv)으로 돌아야 해서 (MuJoCo 4, numpy 2) 저장소가 어디 있는지 알려 줘야 한다.
scripts/ros_up.sh 가 빌드와 환경 설정까지 해서 이 파일을 불러 준다.
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def sim_process(context):
    repo = LaunchConfiguration("repo").perform(context)
    python = os.path.join(repo, ".venv", "bin", "python")
    script = os.path.join(repo, "scripts", "ros_sim.py")
    for path in (python, script):
        if not os.path.exists(path):
            raise RuntimeError(f"{path} 가 없습니다. repo:=<Hotdog_Mujoco 저장소> 를 확인하세요.")
    value = lambda name: LaunchConfiguration(name).perform(context)
    cmd = [python, script, "--floors", value("top_floor"), "--detector", value("detector"), "--rate", value("rate"),
           "--scenario", value("scenario")]
    if value("seed"):
        cmd += ["--seed", value("seed")]
    if value("return_home").lower() in ("false", "0"):
        cmd.append("--no-return")
    if value("camera").lower() in ("false", "0"):
        cmd += ["--no-camera", "--no-chase"]
    if value("exit_when_done").lower() in ("true", "1"):
        cmd.append("--exit-when-done")
    if value("result"):
        cmd += ["--json", value("result")]
    # 시뮬레이터가 끝나면(임무 완료 후 종료, 또는 오류) 나머지도 함께 내린다
    return [ExecuteProcess(cmd=cmd, cwd=repo, name="hotdog_sim", output="screen", on_exit=Shutdown())]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("repo", default_value=os.environ.get("HOTDOG_REPO", os.getcwd()),
                              description="Hotdog_Mujoco 저장소가 있는 곳"),
        DeclareLaunchArgument("top_floor", default_value="0", description="이 층까지 수색 (0 이면 꼭대기까지)"),
        DeclareLaunchArgument("return_home", default_value="true", description="다 끝나면 출입구로 돌아온다"),
        DeclareLaunchArgument("autostart", default_value="true",
                              description="바로 시작한다. false 면 HUD 의 '임무 시작' 단추를 기다린다"),
        DeclareLaunchArgument("detector", default_value="camera", description="camera 또는 truth"),
        DeclareLaunchArgument("scenario", default_value="random",
                              description="random: 2~3개 층에 불. all: 모든 층에 불이 두세 곳씩"),
        DeclareLaunchArgument("seed", default_value="", description="화재 시나리오의 씨앗 (비우면 매번 다르다)"),
        DeclareLaunchArgument("rate", default_value="1.0", description="실제 시간에 대한 배속 (0 이면 가장 빠르게)"),
        DeclareLaunchArgument("camera", default_value="true", description="카메라 그림을 내보낸다"),
        DeclareLaunchArgument("hud", default_value="true", description="웹 HUD 를 띄운다"),
        DeclareLaunchArgument("hud_host", default_value="127.0.0.1", description="HUD 가 열리는 주소"),
        DeclareLaunchArgument("hud_port", default_value="8080", description="HUD 포트"),
        DeclareLaunchArgument("exit_when_done", default_value="false", description="임무가 끝나면 모두 내린다"),
        DeclareLaunchArgument("result", default_value="", description="끝났을 때 결과 요약(JSON)을 적을 파일"),
        Node(package="hotdog_mission", executable="mission_node", name="hotdog_mission", output="screen",
             parameters=[{
                 "top_floor": ParameterValue(LaunchConfiguration("top_floor"), value_type=int),
                 "return_home": ParameterValue(LaunchConfiguration("return_home"), value_type=bool),
                 "autostart": ParameterValue(LaunchConfiguration("autostart"), value_type=bool),
             }]),
        Node(package="hotdog_hud", executable="hud", name="hotdog_hud", output="screen",
             condition=IfCondition(LaunchConfiguration("hud")),
             parameters=[{
                 "host": LaunchConfiguration("hud_host"),
                 "port": ParameterValue(LaunchConfiguration("hud_port"), value_type=int),
             }]),
        OpaqueFunction(function=sim_process),
    ])
