"""Hotdog 전체를 ROS 2 로 띄운다: 시뮬레이터(파이썬, MuJoCo) + 로봇마다 임무 노드(C++) + 정찰 · 배정 노드(C++) + 웹 HUD.

    /hotdog1/hotdog_mission, /hotdog2/hotdog_mission    로봇마다의 임무 상태기계 (네임스페이스 hotdog1, hotdog2)
    /hotdog_scout                                       드론 정찰과 층 나누기
    /hotdog_hud                                         웹 HUD
    hotdog_sim                                          시뮬레이터 (저장소의 가상환경으로 돈다)

    ros2 launch hotdog_mission hotdog.launch.py repo:=/path/to/Hotdog_Mujoco

시뮬레이터는 저장소의 가상환경(.venv)으로 돌아야 해서 (MuJoCo 4, numpy 2) 저장소가 어디 있는지 알려 줘야 한다.
scripts/ros_up.sh 가 빌드와 환경 설정까지 해서 이 파일을 불러 준다.
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def truthy(text: str) -> bool:
    return text.strip().lower() in ("true", "1", "yes", "on")


def nodes(context):
    """로봇 수만큼의 임무 노드와 정찰 · 배정 노드, HUD."""
    value = lambda name: LaunchConfiguration(name).perform(context)
    robots = max(1, int(value("robots")))
    scout = truthy(value("scout")) and value("scenario") == "random"      # 모든 층에 불이 난 시나리오에는 정찰이 없다
    out = []
    for i in range(robots):
        out.append(Node(
            package="hotdog_mission", executable="mission_node", name="hotdog_mission", namespace=f"hotdog{i + 1}",
            output="screen",
            parameters=[{
                "robot_id": i,
                "peers": [f"/hotdog{j + 1}" for j in range(robots) if j != i] or [""],
                "top_floor": int(value("top_floor")),
                "return_home": truthy(value("return_home")),
                "autostart": False,          # 출발은 정찰 · 배정 노드가 시킨다
            }]))
    out.append(Node(
        package="hotdog_mission", executable="scout_node", name="hotdog_scout", output="screen",
        parameters=[{
            "robots": robots,
            "top_floor": int(value("top_floor")),
            "autostart": truthy(value("autostart")),
            "scout": scout,
        }]))
    if truthy(value("hud")):
        out.append(Node(
            package="hotdog_hud", executable="hud", name="hotdog_hud", output="screen",
            parameters=[{"host": value("hud_host"), "port": int(value("hud_port")), "robots": robots}]))
    return out


def sim_process(context):
    repo = LaunchConfiguration("repo").perform(context)
    python = os.path.join(repo, ".venv", "bin", "python")
    script = os.path.join(repo, "scripts", "ros_sim.py")
    for path in (python, script):
        if not os.path.exists(path):
            raise RuntimeError(f"{path} 가 없습니다. repo:=<Hotdog_Mujoco 저장소> 를 확인하세요.")
    value = lambda name: LaunchConfiguration(name).perform(context)
    cmd = [python, script, "--floors", value("top_floor"), "--detector", value("detector"), "--rate", value("rate"),
           "--scenario", value("scenario"), "--robots", value("robots")]
    if not truthy(value("scout")):
        cmd.append("--no-scout")
    if not truthy(value("movers")):
        cmd.append("--no-movers")
    if value("seed"):
        cmd += ["--seed", value("seed")]
    if value("return_home").lower() in ("false", "0"):
        cmd.append("--no-return")
    if value("camera").lower() in ("false", "0"):
        cmd.append("--no-camera")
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
        DeclareLaunchArgument("robots", default_value="2", description="Go2 의 수 (1 또는 2)"),
        DeclareLaunchArgument("scout", default_value="true",
                              description="드론이 먼저 정찰해서 화재 층을 알려 준다. false 면 로봇들이 화재 층을 미리 안다"),
        DeclareLaunchArgument("movers", default_value="true", description="움직이는 사람을 둔다"),
        DeclareLaunchArgument("autostart", default_value="true",
                              description="바로 시작한다 (드론 정찰 → 로봇 출동). false 면 HUD 의 '임무 개시' 단추를 기다린다"),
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
        OpaqueFunction(function=nodes),
        OpaqueFunction(function=sim_process),
    ])
