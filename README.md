# Hotdog_Mujoco — 소방 사족보행 로봇

서울 도심의 10층 건물에 불이 났다. 물대포를 단 사족보행 로봇(Unitree Go2)이 층마다 돌아다니며
카메라로 연기 · 불 · 사람을 찾고, 강화학습 정책으로 계단을 올라 꼭대기 층까지 수색하고, 찾은 불을 끈다.
진행 상황은 웹 HUD 로 지켜본다.

![건물 전경](docs/images/overview.png)

| 길 건너에서 본 건물 | 출입구 앞 거리 | 1층 로비 |
|---|---|---|
| ![건물](docs/images/tower.png) | ![거리](docs/images/street.png) | ![로비](docs/images/lobby.png) |

| 2층 사무실 화재 | 7층 로비 화재 |
|---|---|
| ![2층 화재](docs/images/office_fire_2f.png) | ![7층 화재](docs/images/lobby_fire_7f.png) |

| 추적 카메라 (Hotdog Chase) | 정면 Body 카메라 | 복도 |
|---|---|---|
| ![추적 카메라](docs/images/chase_cam_stairs.png) | ![Body 카메라](docs/images/body_cam_stairs.png) | ![복도](docs/images/corridor.png) |

| 1층 (하늘색 점은 라이다가 맞은 곳) | 2~10층 |
|---|---|
| ![1층](docs/images/lidar_floor1.png) | ![2~10층](docs/images/floors.png) |

## 지금 되는 것 (0~1단계)

- 파이썬 코드로 만드는 10층 건물 MJCF: 24 m x 14 m, 높이 27 m, 층마다 방 6개 · 복도 · 로비, 북동쪽 ㄷ자 계단 (단 높이 15 cm, 디딤판 28 cm)
- 층별 용도 (주상복합): 1층 상가(편의점 · 카페 · 방재실), 2~6층 사무실(서버실 · 회의실 · 휴게실, 5층은 구내식당),
  7~10층 주거(침실 · 거실 · 주방 · 서재). 층수는 `BuildingConfig(floors=...)` 로 바꾼다
- 소품 36종 약 830개: 책상, 의자, 진열대, 냉장 진열장, 소파, 침대, 서버 랙, 가스통, 소화기, 잔해, 움직이는 상자 등
- 건물 밖 거리: 도로 · 인도 · 횡단보도, 소방차, 주차 차량, 라바콘, 소화전, 가로등, 가로수, 주변 건물
- Go2 + 물대포(팬 · 틸트 2축) + 라이다(360도, 필요하면 여러 층) + IMU(자세 · 각속도 · 가속도)
- 카메라 둘, 모두 모양이 없어 화면과 다른 센서에 보이지 않는다
  - 정면 Body 카메라 `go2/body_cam`: 몸통 앞에 붙어 앞을 본다 (인식용)
  - 추적 카메라 `chase_cam`: 로봇 뒤 1.9 m, 위 1.05 m 에서 따라가며 로봇을 본다 (HUD 용). 몸통 기울기는 따라가지 않고,
    방향은 부드럽게 따라가며, 벽이나 가구에 가리면 로봇 쪽으로 당겨진다
- 불 23곳 · 연기 · 사람 17명 대역, 모든 층에 있고 5 · 7 · 10층이 가장 심하다 (불꽃은 일렁이고 주위를 주황빛으로 비춘다. 아직 꺼지지는 않음)
- 사실적인 화면: MuJoCo 4 의 Filament PBR 렌더러. 재질마다 금속성 · 거칠기, 코드로 만든 텍스처(타일 · 나무 · 카펫 ·
  콘크리트 · 아스팔트 · 보도블록 · 외벽), 해 질 녘 하늘빛, 방마다 천장등과 그림자, 가로등, 불 켜진 주변 건물 창,
  주변광 차폐 · 블룸 · ACES 톤매핑
- 강화학습으로 배운 보행 정책: 방향키로 앞뒤 · 옆으로 걷고 제자리에서 돌며, 계단을 오르내린다 (아래 "보행 강화학습").
  1층에서 10층까지 계단으로 올라갔다가 다시 1층까지 내려온다

![계단 오르기](docs/images/walk_stairs.png)

## 설치와 실행

Ubuntu 24.04, Python 3.12 기준.

```bash
uv venv .venv --python 3.12 && uv pip install --python .venv/bin/python -r requirements.txt
./scripts/fetch_go2.sh          # ~/mujoco_menagerie 가 이미 있으면 생략
.venv/bin/python scripts/view.py --cutaway
```

- `--spawn entrance|lobby|stairs|2f|...|10f` 시작 위치
- 뷰어 안에서 로봇 옮기기: 숫자 키 `1`~`9`, `0` 은 그 층으로(0 은 10층), `PageUp`/`PageDown` 한 층 위/아래,
  `E` 출입구 앞, `S` 1층 계단 앞 (`--classic` 에서는 숫자 키와 PageUp/PageDown 만)
- 마우스: 왼쪽 드래그 회전, 오른쪽 드래그 이동(Shift 와 함께면 위아래), 휠 확대/축소
- 키: `C` 시점 바꾸기 (자유 → 추적 카메라 → Body 카메라), `F` 로봇 따라가기, `L` 라이다 점 켜고 끄기, `Esc` 종료
- `--view free|chase|body` 처음 시점
- `--cutaway` 외벽을 반투명하게, `--no-hazards` 불 · 연기 · 사람 없이
- `--lidar` 라이다가 맞은 점을 그리고 IMU 값을 1초마다 출력
- `--fast` 천장등 그림자를 꺼서 더 빠르게 (RTX 5060 노트북, 1280x720: 기본 20~30 fps, `--fast` 약 35 fps)
- `--classic` 예전 MuJoCo 기본 뷰어(고전 OpenGL 렌더러). GPU 가 Vulkan 을 지원하지 않을 때 쓴다
- `.venv/bin/python scripts/render_preview.py` 창 없이 `docs/images/` 그림을 다시 만든다
- 걷기 (`policies/walk.npz` 가 있을 때): 방향키 `↑` `↓` 앞뒤, `←` `→` 제자리 회전, `Shift`+`←` `→` 옆걸음.
  누르는 동안만 움직인다. 계단 앞에서 `U` 를 누르면 한 층 올라가고 `D` 는 한 층 내려가는 경로를 따라간다
  (방향키를 누르면 멈춘다).
  `--stand` 정책 없이 서 있기만, `--command 0.5,0,0` 처음부터 이 속도로 걷기
- `.venv/bin/python scripts/walk_test.py --floors 9` 창 없이 1층에서 10층까지 계단 오르기 시험
  (`--start 10 --down --floors 9` 내려오기, `--lobby` 평지 걷기, `--video out.mp4` 추적 카메라 영상)

텍스처는 처음 실행할 때 `build/textures/` 에 만들어진다 (내려받는 파일 없음).

## 보행 강화학습

건물 장면(`.venv`)은 numpy 만으로 정책을 돌린다. 학습은 GPU 가 있는 별도 가상환경에서 한다.

```bash
uv venv .venv-rl --python 3.12 && uv pip install --python .venv-rl/bin/python -r requirements-rl.txt   # 약 6 GB
.venv-rl/bin/python scripts/train_walk.py --run logs/walk/stairs --iterations 3000
        # RTX 5060 노트북에서 약 65분. 중간에 멈추면 같은 명령을 다시 실행해 최근 체크포인트에서 이어 간다
.venv-rl/bin/tensorboard --logdir logs/walk                                  # 진행 상황
.venv-rl/bin/python scripts/eval_walk.py logs/walk/stairs/model_3000.pt                  # 단 높이별 성공률 (학습 중에도 가능)
.venv-rl/bin/python scripts/train_walk.py --check logs/walk/stairs/model_3000.pt        # 내보낸 정책이 학습 쪽과 같은 행동을 내는지
.venv-rl/bin/python scripts/train_walk.py --export logs/walk/stairs/model_3000.pt       # policies/walk.npz 로 내보내기
```

- 시뮬레이터: [MuJoCo Warp](https://github.com/google-deepmind/mujoco_warp) (GPU) 로 Go2 4096대를 한꺼번에 돌리고,
  [rsl_rl](https://github.com/leggedrobotics/rsl_rl) 의 PPO 로 학습한다. MuJoCo Playground 1.1.0 이 쓰는 것과 같은 조합이지만
  Playground 에 사족보행 환경이 없어 환경(`hotdog/rl/env.py`)은 직접 썼다.
- 로봇은 건물 장면과 같다 (Go2 + 물탱크 + 물대포 + 센서). 보이기만 하는 메시를 빼고 로봇끼리 충돌을 끈 것만 다르다.
- 지형 (`hotdog/rl/terrain.py`): 평지 · 울퉁불퉁한 바닥 · 오르는 계단 · 내려가는 계단을 10단계 난이도로 깐 높이맵.
  계단 단 높이 4~18 cm, 디딤판 26~34 cm (건물 계단은 15 cm, 28 cm). 명령대로라면 갔어야 할 거리의 80% 를 가면
  어려운 칸으로, 절반도 못 가면 쉬운 칸으로 옮긴다.
- 정책 입력 (183개): 몸통 속도, IMU 자이로와 자세, 속도 명령, 관절 각도와 속도, 직전 출력, 몸 주변 15 x 9 점의 바닥 높이
  (건물에서는 아래로 쏜 광선으로 잰다). 출력: 12개 관절 목표 각도 (50 Hz), PD(kp 50, kd 0.5)로 토크를 낸다.
- 보상은 두 묶음 중에서 고른다 (`--preset`). `legged` 는 [legged_gym](https://github.com/leggedrobotics/legged_gym) 과
  Isaac Lab 의 Go2 험지 과제 방식이고 (속도 추종, 발 체공 시간, 토크 · 가속도 벌점, 몸통이 닿으면 넘어짐),
  `mjlab` 은 [mjlab](https://github.com/mujocolab/mjlab) 의 Go1 험지 과제 방식이다 (발을 10 cm 들게 하는 보상, 지형 기울기에
  맞춘 자세 보상, 허벅지가 닿으면 넘어짐). 같은 조건에서 나란히 돌렸을 때 `legged` 가 더 빨리 배워 이쪽을 썼다.
  어느 쪽이든 걸음마다의 보상 합은 0 아래로 내려가지 않게 자른다 (음수가 되면 일찍 넘어지는 쪽으로 배운다).
- 견고함을 위해 바닥 마찰, PD 이득, 몸통 무게(물탱크 물 양), 관측 잡음을 무작위로 바꾸고 가끔 옆에서 민다.
- 정책 파일(`policies/walk.npz`)에는 가중치와 함께 학습 때의 기본 자세, 행동 크기, PD 이득, 제어 주기가 들어 있어
  건물 쪽 실행기(`hotdog/control/walk.py`)가 같은 값을 쓴다. 정책 출력이 깨지면 직전 목표 자세를 유지한다.

결과 (지금 들어 있는 정책: `legged` 묶음, 3000번 갱신. 갱신 한 번에 약 1.3 초, 초당 약 7만 5천 스텝):

| 시험 | 결과 |
|---|---|
| 건물 계단 1층 → 10층 (단 높이 15 cm, 층마다 8단 x 2 + 계단참) | 9개 층 모두 도착, 층마다 18~23초 (모두 202초) |
| 건물 계단 10층 → 1층 | 9개 층 모두 도착, 층마다 22~23초 (모두 203초) |
| 건물 로비, 앞 0.8 m/s 4초 | 3.0 m 전진 |
| 건물 로비, 뒤 0.5 m/s 3초 / 옆 0.4 m/s 3초 / 회전 1 rad/s 3초 | 1.2 m / 0.9 m / 151도 |
| 학습 지형 오르는 계단 12 cm · 15 cm · 16 cm · 18 cm (128대씩, 0.6 m/s 명령, 12초 안에 끝까지) | 91% · 80% · 75% · 63% |
| 학습 지형 내려가는 계단 12 cm · 15 cm · 16 cm · 18 cm | 99% · 98% · 94% · 92% |
| 학습 쪽 정책과 내보낸 정책의 행동 차이 | 최대 9e-7 |

같은 설정의 갱신 횟수별 15 cm 오르기 성공률은 1000번 36%, 2000번 74%, 3000번 80% 였다.

계단이 되기까지 바꾼 것 (처음 정책은 3750번을 갱신하고도 15 cm 오르기가 1% 였고 건물 계단 첫 단 앞에서 멈췄다):

1. 정책이 몸통 속도를 보게 했다. 이것이 가장 컸다. 속도를 못 보면 계단에 걸려 멈춘 것과 걷고 있는 것을 구별하지 못한다.
   1000번 갱신 만에 15 cm 오르기가 36% 가 되었다. 실제 로봇이라면 상태 추정기가 줄 값이고, 여기서는 시뮬레이터 값을 쓴다.
2. 기본 자세를 높였다 (허벅지 0.9 → 0.8/1.0, 종아리 -1.8 → -1.5). 낮은 자세에서는 몸통 앞 아래의 머리 충돌 구가
   15 cm 단 모서리와 1 cm 남짓밖에 떨어지지 않았다.
3. 머리가 계단 모서리에 닿는 것을 넘어짐이 아니라 벌점으로 바꿨다 (닿으면 끝내던 때는 계단 앞에서 얼어붙었다).
4. 난이도를 "명령대로라면 갔어야 할 거리" 에 견준 이동 거리로 조절하고, 오르는 계단 칸을 늘렸다.

## 구성

| 경로 | 내용 |
|---|---|
| `hotdog/world/building.py` | 건물 생성기 (`BuildingConfig` 로 크기 · 층고 · 방 수 · 계단 치수 조절) |
| `hotdog/world/materials.py` | PBR 재질, 광원 세기, Filament 렌더 옵션 (노출 · 블룸 · 톤매핑) |
| `hotdog/world/textures.py` | 절차적 텍스처와 하늘 (numpy 로 생성) |
| `hotdog/world/interior.py` | 방 용도별 바닥재, 천장, 천장등 |
| `hotdog/world/props.py` | 가구 · 집기 · 거리 소품 (기본 도형 조합 + 마감 재질) |
| `hotdog/world/layout.py` | 층별 방 용도와 소품 배치 |
| `hotdog/world/hazards.py` | 불 · 연기 · 사람 배치 (`Scenario`), 불꽃 일렁임(`HazardAnimator`) |
| `hotdog/render.py` | Filament 오프스크린 렌더러 (미리보기, 로봇 카메라 영상) |
| `hotdog/robot/go2.py` | Menagerie Go2 불러오기, 물대포 · Body 카메라 · 라이다 · IMU 부착 |
| `hotdog/sensors/` | 라이다(`mj_multiRay`, 필요할 때만 계산) · IMU 읽기 · 추적 카메라(`ChaseCamera`) |
| `hotdog/scene.py` | 건물 + 소품 + 시나리오 + 로봇을 하나의 모델로 합치기, 시작 위치 |
| `hotdog/control/stand.py` | 서 있기 PD 제어기 |
| `hotdog/control/walk.py` | 학습한 보행 정책 실행기 (numpy, 광선으로 높이 스캔) |
| `hotdog/control/route.py` | 계단 오르내리기 경로와 경로 따라가기 |
| `hotdog/rl/` | 보행 학습: 학습용 모델(`model.py`), 높이맵 지형(`terrain.py`), GPU 병렬 환경(`env.py`) |
| `policies/walk.npz` | 학습한 보행 정책 (관측 정규화 + MLP 가중치) |
| `scripts/` | 뷰어, 미리보기 렌더, Go2 받기, 보행 학습(`train_walk.py`), 단 높이별 평가(`eval_walk.py`), 건물 보행 시험(`walk_test.py`) |

## 로드맵

| 단계 | 내용 | 언어 | 상태 |
|---|---|---|---|
| 0 | 건물 + 소품 + 로봇(센서 포함) 스캐폴드, 뷰어 | Python | 완료 |
| 1 | 보행 RL: 평지 → 계단 (MuJoCo Warp + rsl_rl, GPU 학습), 정책을 이 장면에서 실행 | Python | 완료 |
| 2 | 층별 순찰 경로와 임무 상태기계 (수색 → 접근 → 소화 → 다음 층) | C++ | 예정 |
| 3 | 카메라 인식: 불 · 연기 · 사람 (세그멘테이션 정답 → 필요하면 YOLO 학습) | Python | 예정 |
| 4 | 소화: 노즐에서 물 구슬 발사, 맞으면 불 HP 감소 · 불꽃 축소 | C++ | 예정 |
| 5 | ROS 2 Jazzy 브리지 + 웹 HUD (지도 · 카메라 · 감지 알림 · 화재 현황) | C++ / Python | 예정 |
| 6 | 데모 영상, 마무리 | | 예정 |

C++ 과 Python 을 함께 쓴다. 실시간으로 도는 쪽은 C++(rclcpp + MuJoCo C API): 시뮬레이션 브리지 노드(물리 스텝,
IMU · LaserScan · 관절 상태 발행, 명령 구독), 임무 상태기계, 소화 로직. 학습과 데이터 쪽은 Python: 월드 생성,
RL 학습과 정책 추론, 카메라 인식, 웹 HUD. Python 이 만든 장면을 파일(MJCF/MJB)로 내보내 C++ 노드가 읽는다.

## 한계

- MuJoCo 는 불 · 연기 · 물을 시뮬레이션하지 않는다. 모두 도형과 규칙(HP)으로 흉내 낸다.
- 재질과 조명은 사실적이지만 모양은 여전히 기본 도형이다 (가구는 상자, 사람은 캡슐, 불꽃은 타원체).
  실제 3D 모델과 사진 텍스처를 쓰면 더 나아지지만 외부 자산을 받아야 한다.
- MuJoCo 4.0.1 의 공식 Studio 뷰어 창은 이 노트북에서 오류로 뜨지 않아, Filament 그림을 GLFW 창에 그리는 뷰어를 직접 만들었다.
- 10층 규모에서 속도를 지키려고 세 가지를 했다. 천장등 그림자는 보는 곳에서 가까운 4개에만 준다(`LampShadows`).
  멈춰 있는 상자는 잠재운다(MuJoCo 의 sleep 옵션). 움직이지 않는 소품은 따로 body 를 만들지 않고 world 에 붙인다.
  물리는 실시간의 약 30배로 돈다.
- Filament 렌더러는 실행 중 도형 크기 변화를 반영하지 않는다 (위치 · 색 · 빛 세기는 반영). 불이 꺼지는 표현은 이 제약 안에서 만든다.
- 보행 정책은 몸통 속도를 시뮬레이터에서 바로 읽는다. 실제 로봇에 옮기려면 같은 값을 내는 상태 추정기가 필요하다.
  발밑 높이도 광선으로 잰 정확한 값이다. 학습 지형의 계단은 높이맵이라 단의 수직면이 5 cm 폭의 가파른 경사로 표현된다.
  계단 오르내리기는 정해 둔 경로 점을 따라가는 방식이고, 정책은 단 높이 18 cm 까지만 학습했다.
- Go2 모델은 [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie) (BSD-3-Clause) 것을 그대로 쓰며 저장소에 넣지 않는다.
