# ROS 2 와 웹 HUD

[README](../../README.md) · [문서 목록](README.md)

![웹 HUD: Hotdog1](../images/hud.png)

Hotdog1 을 고른 화면이다 (실제 속도로 돌린 임무의 5분 4초). Hotdog1 이 8층에서 불 #26 에 물을 쏘고 있고, Body 카메라에는 감지기가 찾은 불 · 연기 · 사람의 상자가 겹쳐 보인다. 지도에는 Hotdog1 이 지나온 길과 이미 끈 불(체크 표시), 드론이 밖에서 본 것(마름모)이 있고, 오른쪽에는 드론이 찾은 화재 층을 누가 맡았는지(8층 H1, 6층 H2)와 층마다 찾은 것이 있다. 위의 단추로 드론 · Hotdog1 · Hotdog2 를 바꿔 보고, 오른쪽 위 단추 둘로 고른 대상만 또는 모두를 멈추고 잇는다.

![웹 HUD: 드론](../images/hud_drone.png)

드론을 고른 화면이다 (같은 임무의 8초). 드론이 외벽을 따라 6층 높이를 올라가는 중이고, 앞 카메라에 창 너머의 불 · 연기 · 사람이 상자로 보인다. 지도의 마름모가 드론이 밖에서 본 것, 오른쪽 숫자가 층마다 본 불 · 연기 · 사람의 수다. 로봇들은 정찰이 끝나 층을 나눌 때까지 1층에서 기다린다.

같은 임무를 ROS 2 (Jazzy) 노드들로 나눠 돌린다. 물리와 판단이 서로 다른 프로세스에 있고, 토픽으로만 주고받는다.
로봇마다의 토픽은 네임스페이스 `hotdog1`, `hotdog2` 아래에, 드론의 토픽은 `drone` 아래에, 팀의 것은 `team` 아래에 있다.

```
hotdog_sim (파이썬, MuJoCo)                                      hotdog_scout (C++, 정찰 · 배정 노드)
┌──────────────────────────────┐  drone/odom, drone/detections    ┌──────────────────────────────────┐
│ 물리, 보행 정책, 드론 비행,  │ ───────────────────────────────▶ │ 드론의 비행 계획과 보고,         │
│ 카메라 감지, 사람, 물 구슬   │ ◀─────────────────────────────── │ 화재 층을 로봇들에게 나누기      │
│                              │  drone/goal                      └───────┬──────────────────────────┘
│                              │                         team/plan (누가 어느 층), hotdogN/mission/command (출동)
│                              │                                          ▼
│                              │  hotdogN/odom, detections,       ┌──────────────────────────────────┐
│                              │  people, building                │ hotdog1/hotdog_mission (C++)     │
│                              │ ───────────────────────────────▶ │ hotdog2/hotdog_mission (C++)     │
│                              │ ◀─────────────────────────────── │ 임무 상태기계, 경로 계획.        │
└──────────────┬───────────────┘  hotdogN/cmd_vel, cannon         │ 서로의 hotdogN/peer 와           │
               │                                                  │ mission/events 를 직접 듣는다    │
               │ scan, imu, joint_states,                         └───────┬──────────────────────────┘
               │ 카메라 그림, sim/truth                                   │ mission/status, events, path
               ▼                                                          ▼
┌───────────────────────────────────────────────────────────────────────────────────────────────────┐
│ hotdog_hud (파이썬, rclpy + 표준 라이브러리 HTTP 서버)  ──▶  브라우저 (http://127.0.0.1:8080)     │
└──────────────────────────────────────────────┬────────────────────────────────────────────────────┘
                                               │ team/command (start · pause · resume, 뒤에 대상 이름)
                                               ▼ hotdog_scout
```

- `hotdog_mission` (`ros2/hotdog_mission/src/mission_node.cpp`, C++): `hotdog_core` 의 `Mission` 을 감싼 rclcpp 노드로, 로봇마다
  하나씩 그 로봇의 네임스페이스에서 뜬다. odom 을 받을 때마다 상태기계를 한 걸음 돌리고 속도 명령과 물대포 명령을 낸다.
  시간은 odom 에 적힌 시각을 쓴다. 다른 로봇의 자리와 계단 차지(`peer`), 불을 껐다는 소식(`mission/events`)은 그 로봇의 토픽에서
  직접 듣는다. 맡을 층은 `team/plan` 에서 받고, 출발은 `mission/command` 의 `start` 를 기다린다.
- `hotdog_scout` (`ros2/hotdog_mission/src/scout_node.cpp`, C++): `hotdog_core` 의 `Scout` 을 감싼 정찰 · 배정 노드다. 드론의 자세와
  감지를 받아 갈 자리(`drone/goal`)를 내고, 확인한 불 · 연기 · 사람과 화재 층을 보고한다(`drone/status`, `drone/events`). 정찰이 끝나면
  화재 층을 로봇들에게 나눠 `team/plan` 으로 알리고 3초 간격으로 출발시킨다. HUD 의 명령(`team/command`)도 이 노드가 받아서
  드론은 직접, 로봇은 그 로봇의 임무 노드에 전한다. 한 프로세스로 돌릴 때 `Team` 과 `ScoutRunner` 가 하던 일이다.
- `hotdog_sim` (`hotdog/ros/`, `scripts/ros_sim.py`, 파이썬): 창 없는 임무 실행과 같은 코드(`Team`, `ScoutRunner`)로 물리 · 보행 정책 ·
  드론 비행 · 카메라 감지 · 사람 · 물 구슬을 돌린다. 다른 점은 판단하는 자리뿐이다. 같은 프로세스의 라이브러리 대신 토픽 너머의
  노드에 묻는다 (`hotdog/ros/bridge.py` 의 `RosBrain` 과 `RosScoutBrain`). 가상환경의 MuJoCo 4 · numpy 2 와 시스템의 rclpy 를 한
  프로세스에서 쓴다 (둘 다 파이썬 3.12).
- `hotdog_hud` (`ros2/hotdog_hud`, 파이썬): 토픽을 모아 브라우저에 보여 준다. rosbridge 없이, 노드가 작은 HTTP 서버를 같이 띄운다.
  표준 라이브러리와 rclpy 만 쓴다.
- `hotdog_msgs` (`ros2/hotdog_msgs`): 감지(`Detection`, `DetectionArray`), 물대포 명령(`CannonCommand`), 임무 상태와 사건
  (`MissionStatus`, `MissionObject`, `MissionEvent`), 건물 도면(`Building`, `FloorMap`), 둘레에 보이는 사람(`Person`, `PersonArray`),
  다른 로봇에게 알리는 자리와 계단 차지(`PeerState`), 층 배정(`TeamPlan`), 드론이 갈 자리(`DroneGoal`), 드론의 상태와 본 것
  (`ScoutStatus`, `ScoutSighting`).

## 토픽

`hotdogN` 은 `hotdog1`, `hotdog2` 다. 빈도는 모의 시간 기준이다.

| 토픽 | 타입 | 빈도 | 내는 노드 | 내용 |
|---|---|---|---|---|
| `hotdogN/odom` | `nav_msgs/Odometry` | 50 Hz | sim | 몸통 자세(map 기준)와 속도(몸 기준) |
| `hotdogN/detections` | `hotdog_msgs/DetectionArray` | 5 Hz | sim | 카메라가 본 불 · 연기 · 사람: 세계 좌표, 크기, 거리, 그림 안의 상자. 사람은 추적 번호와 서 있는지도 |
| `hotdogN/people` | `hotdog_msgs/PersonArray` | 10 Hz | sim | 로봇 둘레에 지금 보이는, 서 있거나 걷는 사람: 추적 번호, 발 자리, 속도. 임무 노드는 이 사람들을 피해 간다 |
| `hotdogN/building` | `hotdog_msgs/Building` | 한 번 (늦게 붙어도 받음) | sim | 층마다의 격자 지도와 살필 곳, 건물 크기, 계단과 계단실 자리, 돌아올 곳, 미리 아는 화재 층 (드론이 정찰하면 비어 있다) |
| `hotdogN/cmd_vel` | `geometry_msgs/Twist` | 50 Hz | mission | 몸 기준 속도 명령. 보행 정책이 받는다 |
| `hotdogN/cannon` | `hotdog_msgs/CannonCommand` | 50 Hz | mission | 물대포 팬 · 틸트, 물 on/off, 이 명령을 만든 odom 의 시각 |
| `hotdogN/peer` | `hotdog_msgs/PeerState` | 50 Hz | mission | 다른 로봇에게 알리는 내 자리와 계단 차지 (어느 구간을 어느 방향으로 쓰는지) |
| `hotdogN/mission/status` | `hotdog_msgs/MissionStatus` | 10 Hz + 바뀔 때 | mission | 상태, 층, 맡은 층, 끄는 불, 살필 곳 진행, 다른 로봇이나 사람을 기다리는지, 찾은 것 목록 |
| `hotdogN/mission/events` | `hotdog_msgs/MissionEvent` | 일어날 때 (지난 것도 받음) | mission | 불 발견 · 꺼짐 · 같은 불로 합침, 사람 발견, 층 도착, 다른 로봇을 기다림 같은 사건 |
| `hotdogN/mission/path` | `nav_msgs/Path` | 2 Hz | mission | 지금 따라가는 경로 |
| `hotdogN/mission/command` | `std_msgs/String` | 명령이 있을 때 | scout | `start`, `pause`, `resume` (정찰 · 배정 노드가 전한다) |
| `hotdogN/scan` | `sensor_msgs/LaserScan` | 10 Hz | sim | 2차원 라이다 360점 |
| `hotdogN/imu` | `sensor_msgs/Imu` | 50 Hz | sim | 자세, 각속도, 가속도 |
| `hotdogN/joint_states` | `sensor_msgs/JointState` | 50 Hz | sim | 다리 12개와 물대포 2개 관절의 각도 · 속도 · 힘 |
| `hotdogN/camera/image_raw/compressed` | `sensor_msgs/CompressedImage` | 10 Hz (구독자가 있을 때) | sim | Body 카메라 (JPEG, 640x360) |
| `hotdogN/chase/image_raw/compressed` | `sensor_msgs/CompressedImage` | 10 Hz (구독자가 있을 때) | sim | 추적 카메라 (JPEG, 640x360) |
| `drone/odom` | `nav_msgs/Odometry` | 50 Hz | sim | 드론의 자세와 속도 |
| `drone/detections` | `hotdog_msgs/DetectionArray` | 정찰 중 5 Hz, 그 뒤 1 Hz | sim | 드론 카메라가 본 불 · 연기 · 사람과 창밖 연기: 세계 좌표, 층, 건물 밖인지, 앞 카메라 그림 안의 상자 |
| `drone/goal` | `hotdog_msgs/DroneGoal` | 50 Hz | scout | 드론이 갈 자리와 방향 · 속도, 이 명령을 만든 odom 의 시각. 앉아 있을 때는 `fly` 가 거짓이다 |
| `drone/status` | `hotdog_msgs/ScoutStatus` | 5 Hz + 바뀔 때 | scout | 드론의 상태와 정찰 진행, 화재 층, 층마다 확인한 수, 본 것 목록 |
| `drone/events` | `hotdog_msgs/MissionEvent` | 일어날 때 (지난 것도 받음) | scout | 정찰 시작, 불 · 연기 · 사람 · 창밖 연기 보임, 화재 층 확인, 정찰 끝 |
| `drone/camera/image_raw/compressed` | `sensor_msgs/CompressedImage` | 10 Hz (구독자가 있을 때) | sim | 드론 앞 카메라 (JPEG, 640x360) |
| `drone/down/image_raw/compressed` | `sensor_msgs/CompressedImage` | 10 Hz (구독자가 있을 때) | sim | 드론 아래 카메라 |
| `team/plan` | `hotdog_msgs/TeamPlan` | 층을 나눌 때 (늦게 붙어도 받음) | scout | 수색할 층과 층마다 맡은 로봇, 드론이 찾은 층인지 |
| `team/command` | `std_msgs/String` | 누를 때 | hud | `start`, `pause`, `resume`. 뒤에 `drone`, `hotdog1`, `hotdog2` 를 붙이면 그 대상만 |
| `sim/truth` | `std_msgs/String` (JSON) | 바뀔 때 | sim | 시뮬레이터만 아는 정답: 화재 층, 불의 HP, 사람 위치와 대피 현황 (평가와 HUD 의 HP 막대용) |
| `/tf`, `/tf_static`, `/clock` | | 50 Hz (`/tf_static` 은 한 번) | sim | map → `hotdogN/base_link` · `drone/base_link`, 몸에 붙은 센서들의 자리, 모의 시간 |

## 발맞춤

시뮬레이터와 판단 노드들이 따로 돌면 명령이 한 박자씩 늦거나, 시뮬레이션을 빨리 돌릴 때 노드가 따라오지 못할 수 있다.
그래서 물대포 명령과 드론 명령에 "이 명령을 만들 때 쓴 odom 의 시각" 을 적어 보내고, 시뮬레이터는 odom 을 내보낸 뒤 같은 시각이
적힌 답이 올 때까지 물리 계산을 멈추고 기다린다. 한 틱에 드론과 로봇 두 대를 차례로 묻는다: 드론, Hotdog1, Hotdog2 순서다.
Hotdog1 의 답을 받은 뒤에 Hotdog2 에게 묻기 때문에, Hotdog2 의 임무 노드는 같은 틱의 Hotdog1 소식(`hotdog1/peer`)을 이미 받은 채로
판단한다. 한 프로세스의 `Team` 이 로봇을 번호 순서로 돌리는 것과 같은 순서다. 덕분에 결과가 벽시계에 달리지 않는다:
노드가 느리든 빠르든, 실제 속도로 돌리든 가장 빠르게 돌리든 로봇은 같은 odom 에 같은 답을 받는다. 정답 감지기로는 돌릴 때마다 사건 기록이
한 줄도 다르지 않다 (아래 표). 카메라 감지는 실행마다 본 위치가 0.1 m 쯤 달라서 시간이 몇 초씩 다르다.
노드가 없거나 답이 0.2초 안에 안 오면 기다리지 않고 지나가며, 명령이 0.5초 넘게 끊기면 로봇을 세우고 물을 잠근다.

시작할 때도 맞춘다. 시뮬레이터가 건물 도면을 보내면 노드들은 그 도면으로 준비하고 "준비됨" 상태를 알린다. 시뮬레이터는
그것을 본 뒤에 첫 odom 을 보낸다. 노드들을 둔 채 시뮬레이터만 다시 띄워도 정찰과 임무가 처음부터 다시 시작된다.
층을 나누는 일은 모의 시간이 흐르기 시작한 뒤에만 하고, 출동 명령은 배정이 임무 노드에 닿도록 0.2초 뒤에 보낸다.

## HUD

- 보는 대상: 맨 위의 단추 셋(드론, Hotdog1, Hotdog2)으로 고른다. 단추마다 그 대상의 상태와 있는 층이 적혀 있다.
  고르면 지도가 따라가는 대상, 카메라, 센서 줄, 맨 위의 상태 줄이 그 대상의 것으로 바뀐다.
- 수동 개시: `autostart:=false` 로 띄우면 모두 기다린다. "임무 개시" 는 드론 정찰부터 층 나누기, 로봇 출동까지 한 번에 시작한다.
  그 옆의 단추는 고른 대상만 움직인다: 드론이면 "정찰 개시", 로봇이면 "출동" 이다. 드론만 먼저 보내 화재 층을 본 뒤 로봇을 한 대씩
  보낼 수 있다. 정찰 없이 로봇을 먼저 출동시키면 그때 아는 것(미리 아는 화재 층, 없으면 모든 층)으로 층을 나눈다.
  시작한 뒤에는 같은 단추가 일시정지 · 계속이 된다 (고른 대상만, 또는 모두). 멈춘 드론은 그 자리에 떠 있는다.
- 지도: 층을 고르거나 고른 대상을 따라간다. 벽과 가구, 살필 곳, 로봇마다 제 색의 지나온 길과 갈 길, 고른 로봇의 라이다 점과
  카메라 시야, 물줄기 방향, 로봇들이 찾은 불(타는 중 · 꺼짐 · 포기) · 사람 · 연기가 그려진다. 두 로봇이 같은 것을 찾으면 하나로 합쳐
  그린다. 드론이 밖에서 본 것은 속이 빈 마름모로 그리고, 건물 밖을 도는 드론은 지도 가장자리에 고도와 함께 그린다.
- 카메라: 고른 대상의 카메라 영상 (MJPEG). 로봇은 Body · 추적, 드론은 앞 · 아래다. Body 카메라와 드론 앞 카메라 위에는 감지 상자와
  거리가 겹쳐진다. HUD 는 화면에서 보고 있는 카메라만 구독하고, 시뮬레이터는 구독자가 없는 카메라는 그리지 않는다.
- 알림: 불 발견, 소화 시작, 불 꺼짐, 사람 발견, 층 도착, 드론이 본 것 같은 사건이 누구의 것인지와 함께 새 것부터 쌓인다.
  누르면 지도에서 그 자리를 보여 준다. "고른 대상만" 으로 추릴 수 있다.
- 화재 현황: 찾은 불 · 끈 불 · 사람 · 연기의 수, 고른 로봇이 끄는 불과 그 세기, 누가 어느 층을 맡았는지, 층별 현황 (옥상 포함).
  층마다 점은 로봇이 안에서 찾은 것, 숫자는 드론이 밖에서 본 것이다.
- 센서: 로봇은 속도, 회전, 몸통 기울기, 라이다로 잰 가장 가까운 장애물, 물대포 각도와 물 on/off, 이 층의 살필 곳 진행.
  드론은 속도, 오르내리는 속도, 고도, 본 것의 수, 화재 층, 정찰 진행.

HUD 가 보여 주는 것은 노드들이 "안다고 믿는 것" 이다. 불의 세기(HP)와 맨 아래의 정답 줄만 시뮬레이터가 알려 주는 값이고,
화면에 그렇게 적혀 있다.

## 결과

6 · 8층에 불이 난 시나리오(`seed:=1`)를 드론 정찰부터 돌린 것이다. 드론이 34초 만에 화재 층을 찾고, Hotdog1 이 8층, Hotdog2 가 6층을 맡는다.

| 시험 | 결과 |
|---|---|
| 정답 감지기, 가장 빠르게, HUD 없이 (`ros_up.sh seed:=1 detector:=truth camera:=false rate:=0 hud:=false exit_when_done:=true`) | 성공. 드론 정찰 34초 + 로봇 임무 668초 (Hotdog1 8층 668초 · 268 m, Hotdog2 6층 619초 · 233 m). 불 17곳 모두 끔, 화재 층의 사람 5명 모두 발견, 사람과 닿은 횟수 0. 제어 틱 103,056번 (드론과 로봇 두 대) 가운데 답을 놓친 틱 0, 답을 기다린 시간 평균 0.48 ms. 모의 시간 11.7분에 실제 7.2분 |
| 같은 것을 한 번 더, 그리고 노드들은 둔 채 시뮬레이터만 다시 띄워서 | 두 실행의 사건 기록 217줄이 한 줄도 다르지 않다. 다시 띄운 쪽은 첫 시뮬레이터를 모의 시간 150초(로봇들이 1층을 지나는 중)에서 끊고 새로 띄운 것이다. 노드들이 새 도면을 받고 정찰부터 다시 해서 성공 |
| 한 프로세스로 돌린 같은 임무 (`mission.py --seed 1 --detector truth`) | 드론 정찰 34초 + 로봇 임무 668초 (Hotdog1 668초 · 268 m, Hotdog2 600초 · 221 m). ROS 2 쪽은 배정이 임무 노드에 닿을 시간을 두느라 로봇이 0.2초 늦게 출발한다. 그만큼 사람들과 마주치는 때가 달라져서 Hotdog2 가 계단 앞에서 기다리는 횟수와 걸은 길이 조금 다르다. Hotdog1 은 초 단위까지 같다 |
| 카메라 감지, 가장 빠르게, HUD 의 주소와 명령 확인 (`ros_test.py --seed 1 --no-camera`) | 22개 항목 통과. 드론이 6 · 8층을 찾고, 불 17곳 모두 끔, 사람 5명 모두 발견, 잘못 안 것 0. 로봇 임무 674초 (한 프로세스 677초). 제어 틱 102,620번 가운데 놓친 틱 0, 평균 0.54 ms |
| HUD 의 명령으로 하나씩 개시 (`ros_test.py --seed 1 --manual-start --detector truth`) | 34개 항목 통과. 명령 전에는 드론도 로봇도 제자리에서 기다린다. "정찰 개시" 로 드론만 띄우면 정찰이 끝나도 로봇은 기다리고 층도 나누지 않는다. Hotdog2 만 "출동" 시키면 그때 층을 나누고 Hotdog2 만 떠난다. "임무 개시" 로 Hotdog1 이 뒤따른다. 모두 일시정지 · 계속, 하나만 일시정지 · 계속, 대상마다의 카메라 그림 여섯 가지, 임무 성공 (로봇 임무 670초) |
| 예전 시나리오의 1 · 2층을 한 대씩, 정찰 없이, 카메라 감지와 영상 (`ros_test.py`) | 28개 항목 통과. 1층은 Hotdog2, 2층은 Hotdog1. 불 5곳 모두 끔, 사람 4명 모두 발견, 모의 시간 295초 (실제 244초). 제어 틱 40,690번 가운데 놓친 틱 0, 평균 0.52 ms. 보는 화면이 없는 카메라는 그리지 않고, 청하면 그 카메라만 그리는 것도 확인 |
| Go2 한 대 (`ros_test.py --robots 1 --seed 1 --detector truth --no-camera`) | 20개 항목 통과. Hotdog1 이 6 · 8층을 모두 맡아 불 17곳을 끄고 돌아온다. 로봇 임무 965초 (시험이 잠깐 멈췄다 잇는다. 멈춤 없이 돌리면 963초, 한 프로세스는 985초) |
| 카메라 감지, 실제 속도, HUD 를 띄우고 (`ros_up.sh seed:=1`) | 성공. 모의 시간 709초를 실제 713초에 돌았다. 드론 정찰 34초 + 로봇 임무 675초 (Hotdog1 675초 · 275 m, Hotdog2 602초 · 216 m), 불 17곳 모두 끔, 사람 5명 모두 발견, 사람과 닿은 횟수 0. 제어 틱 102,873번 가운데 놓친 틱 0, 평균 0.51 ms. HUD 화면 둘이 카메라를 계속 보고 있으면 조금 느려진다 (위 그림을 찍은 실행은 708초를 731초에, 배속 0.97) |
| 실제 속도로 돌리다 찾은 것: 문설주 뒤의 큰불 | 위 줄은 고친 뒤의 결과다. 고치기 전에는 실제 속도로 돌린 네 번 가운데 세 번이 6층 구석 방의 큰불 한 곳을 45초 동안 쏘다가 포기했다 (나머지 16곳은 껐다). 세 번 모두 같은 시각(381초)에 쏘기 시작해 426초에 포기했다. 그 구간을 기록해 보니 Hotdog2 가 복도에서 문설주 너머로 불의 한쪽 끝만 보고 서서, 물이 문설주에 맞고 있었다. 가장 빠르게 돌린 것과 한 프로세스에서는 12~13초 만에 끄던 불이다 (감지가 한두 틱 다르게 들어와 선 자리가 달랐던 것으로 보이는데, 확인하지는 않았다). 물을 18초 넘게 쏴도 불이 그대로면 불이 온전히 보이는 자리로 옮기게 고쳤다 ([수색 · 진압 임무](mission.md) 의 상태기계). 고친 뒤에는 18초 뒤에 문 앞으로 0.75 m 옮겨서 12초 만에 껐다. 정답 감지기로 돌린 사건 기록 217줄은 고치기 전과 한 줄도 다르지 않다 (잘 되던 것은 그대로다). C++ 단위 시험 `test_restand` 가 이 경우를 본다: 고치기 전의 코드로는 실패한다 |
| 7~10단계의 ROS 2 결과 (Go2 한 대, 드론은 앉아 있던 때) | [Go2 두 대](multi-robot.md) 와 "움직이는 사람" 의 결과 표에 있다 |
