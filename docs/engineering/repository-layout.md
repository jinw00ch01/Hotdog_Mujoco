# 저장소 구조

[README](../../README.md) · [문서 목록](README.md)

| 경로 | 내용 |
|---|---|
| `hotdog/world/building.py` | 건물 생성기 (`BuildingConfig` 로 크기 · 층고 · 방 수 · 계단 치수 조절). 옥상 바닥 · 난간 · 옥탑, 해와 하늘빛 |
| `hotdog/world/materials.py` | PBR 재질, 광원 세기, Filament 렌더 옵션 (노출 · 블룸 · 톤매핑) |
| `hotdog/world/textures.py` | 절차적 텍스처와 하늘 (numpy 로 생성) |
| `hotdog/world/interior.py` | 방 용도별 바닥재, 천장, 천장등 |
| `hotdog/world/props.py` | 가구 · 집기 · 거리 소품 (기본 도형 조합 + 마감 재질) |
| `hotdog/world/layout.py` | 층별 방 용도와 소품 배치 |
| `hotdog/world/hazards.py` | 불 · 연기 · 사람 배치 (`Scenario`): 2~3개 층 무작위 화재(`random_scenario`)와 예전 시나리오(`default_scenario`), 큰불 · 계단참의 불 · 창밖 연기. 불꽃 일렁임과 불 세기에 따른 축소(`HazardAnimator`) |
| `hotdog/world/crowd.py` | 움직이는 사람들(`Crowd`): 층 안 돌아다니기, 비상계단으로 건물 밖이나 옥상까지 대피하기, 로봇과 계단 · 길 나누기, 걷는 팔다리. 로봇과 닿은 횟수와 가장 가까웠던 거리를 센다 |
| `hotdog/world/firefield.py` | 불마다 HP (정답). 물 구슬에 맞으면 줄고 0 이면 꺼진다 |
| `hotdog/render.py` | Filament 오프스크린 렌더러 (미리보기, 로봇 카메라 영상), 세그멘테이션 렌더러(`SegmentationRenderer`), 추적 카메라 영상 저장(`ChaseVideo`) |
| `hotdog/robot/go2.py` | Menagerie Go2 불러오기, 물대포 · Body 카메라 · 라이다 · IMU 부착 |
| `hotdog/robot/x2.py` | Menagerie Skydio X2 불러오기, 앞 · 아래 카메라 부착, 쿼드로터 비행 제어기(`DroneController`) |
| `hotdog/sensors/` | 라이다(`mj_multiRay`, 필요할 때만 계산) · IMU 읽기 · 추적 카메라(`ChaseCamera`) |
| `hotdog/scene.py` | 건물 + 소품 + 시나리오 + 로봇(한 대나 두 대) + 드론을 하나의 모델로 합치기, 로봇 하나를 가리키는 장면(`Scene.view`), 드론 이착륙장, 시작 위치, 물 알갱이를 그리는 공(`WaterPool`) |
| `hotdog/control/stand.py` | 서 있기 PD 제어기 |
| `hotdog/control/walk.py` | 학습한 보행 정책 실행기 (numpy, 광선으로 높이 스캔) |
| `hotdog/control/route.py` | 계단 오르내리기 경로와 경로 따라가기 |
| `hotdog/rl/` | 보행 학습: 학습용 모델(`model.py`), 높이맵 지형(`terrain.py`), GPU 병렬 환경(`env.py`) |
| `cpp/` | C++17 핵심 라이브러리 `hotdog_core`: 격자 지도(`grid_map`), 경로 탐색과 순찰 순서(`planner`), 경로 따라가기(`follower`), 임무 상태기계와 로봇끼리 계단 · 길을 나누는 규칙 · 층 나누기(`mission`), 물 구슬(`water`), 정찰 드론의 비행 계획과 보고(`scout`), C ABI(`c_api`), 단위 시험 |
| `hotdog/nav/gridmap.py` | MuJoCo 모델에서 층별 점유 격자 만들기 |
| `hotdog/mission/` | C++ 라이브러리 바인딩(`core.py`), 살필 곳(`viewpoints.py`), 시뮬레이션과 잇는 실행기(`runner.py`), 로봇 두 대를 묶는 팀(`team.py`), 정찰 드론 실행기(`scout.py`), 물대포(`water.py`: C++ 물 구슬에 세계와의 충돌을 알려 주고 불의 HP 에 반영), 지도 그림(`report.py`) |
| `hotdog/perception/camera.py` | 카메라 감지기: Body 카메라의 세그멘테이션 그림과 깊이로 불 · 연기 · 사람의 위치와 크기를 잰다. 감지 상자 그리기 |
| `hotdog/perception/aerial.py` | 드론 카메라 감지기: 유리 외벽 너머의 불 · 연기 · 사람과 창밖으로 새는 연기, 본 높이로 층을 정한다 |
| `hotdog/perception/people.py` | 사람 추적기(`PeopleTracker`): 로봇 둘레 7 m 안에서 라이다 자리로부터 가려지지 않은, 서 있거나 걷는 사람의 자리와 속도 (10 Hz) |
| `hotdog/perception/truth.py` | 정답 감지기 (그림 없이 시야각 · 거리 · 가림만 따진다. 비교와 빠른 시험용) |
| `hotdog/ros/` | ROS 2 연결부: 가상환경에서 rclpy 쓰기(`env.py`), 로봇의 임무 상태기계와 드론의 정찰을 토픽 너머의 노드에 맡기는 `RosBrain` · `RosScoutBrain`(`bridge.py`), 드론과 로봇들의 센서를 토픽으로 내보내는 시뮬레이터 노드(`sim.py`) |
| `ros2/hotdog_msgs/` | ROS 2 메시지: 감지, 물대포 명령, 임무 상태 · 사건, 건물 도면, 둘레의 사람, 로봇끼리의 소식, 층 배정, 드론 명령 · 상태 |
| `ros2/hotdog_mission/` | C++ 임무 노드(`mission_node`, 로봇마다 하나)와 정찰 · 배정 노드(`scout_node`). `cpp/` 의 `hotdog_core` 소스를 함께 컴파일한다. 전체를 띄우는 launch 파일 |
| `ros2/hotdog_hud/` | 웹 HUD 노드 (rclpy + 표준 라이브러리 HTTP 서버)와 화면(`web/`: HTML · CSS · 자바스크립트, 바깥 라이브러리 없음). 드론 · Hotdog1 · Hotdog2 를 골라 보고 개시 명령을 보낸다 |
| `policies/walk.npz` | 학습한 보행 정책 (관측 정규화 + MLP 가중치) |
| `scripts/` | 뷰어, 미리보기 렌더, Go2 받기, 보행 학습(`train_walk.py`), 단 높이별 평가(`eval_walk.py`), 건물 보행 시험(`walk_test.py`), 계단 반복 시험(`stair_soak.py`), 드론 정찰(`drone_scan.py`), 임무(`mission.py`), 카메라 감지 평가(`perception_test.py`), ROS 2 빌드 · 실행 · 시험(`ros_build.sh`, `ros_up.sh`, `ros_sim.py`, `ros_test.py`), HUD 화면 찍기와 녹화(`hud_capture.py`), 데모 영상의 카메라 녹화(`demo_record.py`)와 잘라 붙이기(`make_demo.py`) |
| `scripts/media/` | README 와 문서의 그림 · 영상을 만드는 스크립트: 학습 단계별 영상(`rl_stages.py`), 학습 곡선(`rl_curves.py`), 학습 지형(`rl_terrain.py`), 높이 스캔(`rl_height_scan.py`), HUD 화면에 번호 붙이기(`annotate_hud.py`). 만든 명령은 `docs/assets/MANIFEST.md` 에 있다 |
| `docs/engineering/` | 주제별 기술 문서 ([문서 목록](README.md)) |
| `docs/images/` | 장면 그림 (뷰어와 임무에서 뽑은 것) |
| `docs/assets/` | README 맨 앞의 데모 영상, 강화학습 · 인식 · HUD · 오브젝트 그림과 영상 |
