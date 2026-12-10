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

## 지금 되는 것 (0단계)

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
- 뷰어에서 로봇이 제자리에 서 있음 (관절 PD). 아직 걷지 못함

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

텍스처는 처음 실행할 때 `build/textures/` 에 만들어진다 (내려받는 파일 없음).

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
| `scripts/` | 뷰어, 미리보기 렌더, Go2 받기 |

## 로드맵

| 단계 | 내용 | 언어 | 상태 |
|---|---|---|---|
| 0 | 건물 + 소품 + 로봇(센서 포함) 스캐폴드, 뷰어 | Python | 완료 |
| 1 | 보행 RL: 평지 → 계단 (MuJoCo Playground 방식, GPU 학습), 정책을 이 장면에서 실행 | Python | 예정 |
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
- Go2 모델은 [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie) (BSD-3-Clause) 것을 그대로 쓰며 저장소에 넣지 않는다.
