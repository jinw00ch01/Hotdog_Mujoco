# Hotdog_Mujoco — 소방 사족보행 로봇

서울 도심의 3층 건물에 불이 났다. 물대포를 단 사족보행 로봇(Unitree Go2)이 층마다 돌아다니며
카메라로 연기 · 불 · 사람을 찾고, 강화학습 정책으로 계단을 올라 2 · 3층까지 수색하고, 찾은 불을 끈다.
진행 상황은 웹 HUD 로 지켜본다.

![건물 전경](docs/images/overview.png)

| 계단실 (외벽 반투명) | 로봇 전방 카메라 |
|---|---|
| ![계단](docs/images/stairs.png) | ![전방 카메라](docs/images/front_cam_stairs.png) |

## 지금 되는 것 (0단계)

- 파이썬 코드로 만드는 3층 건물 MJCF: 층마다 방 4개 · 복도 · 로비, 북동쪽 ㄷ자 계단 (단 높이 15 cm, 디딤판 28 cm)
- Go2 + 물대포(팬 · 틸트 2축) + 전방 카메라
- 불 · 연기 · 사람 대역 (반투명 도형, 아직 움직이거나 꺼지지 않음)
- 뷰어에서 로봇이 제자리에 서 있음 (관절 PD). 아직 걷지 못함

## 설치와 실행

Ubuntu 24.04, Python 3.12 기준.

```bash
uv venv .venv --python 3.12 && uv pip install --python .venv/bin/python -r requirements.txt
./scripts/fetch_go2.sh          # ~/mujoco_menagerie 가 이미 있으면 생략
.venv/bin/python scripts/view.py --cutaway
```

- `--spawn entrance|lobby|stairs|2f|3f` 시작 위치, 뷰어 안에서는 숫자 키 1~5
- `--cutaway` 외벽을 반투명하게, `--no-hazards` 불 · 연기 · 사람 없이
- `.venv/bin/python scripts/render_preview.py` 창 없이 `docs/images/` 그림을 다시 만든다

## 구성

| 경로 | 내용 |
|---|---|
| `hotdog/world/building.py` | 건물 생성기 (`BuildingConfig` 로 크기 · 층고 · 계단 치수 조절) |
| `hotdog/world/hazards.py` | 불 · 연기 · 사람 배치 (`Scenario`) |
| `hotdog/robot/go2.py` | Menagerie Go2 불러오기, 물대포 · 카메라 부착 |
| `hotdog/scene.py` | 건물 + 시나리오 + 로봇을 하나의 모델로 합치기, 시작 위치 |
| `hotdog/control/stand.py` | 서 있기 PD 제어기 |
| `scripts/` | 뷰어, 미리보기 렌더, Go2 받기 |

## 로드맵

| 단계 | 내용 | 상태 |
|---|---|---|
| 0 | 건물 + 로봇 스캐폴드, 뷰어 | 완료 |
| 1 | 보행 RL: 평지 → 계단 (MuJoCo Playground 방식, GPU 학습), 정책을 이 장면에서 실행 | 예정 |
| 2 | 층별 순찰 경로와 임무 상태기계 (수색 → 접근 → 소화 → 다음 층) | 예정 |
| 3 | 카메라 인식: 불 · 연기 · 사람 (세그멘테이션 정답 → 필요하면 YOLO 학습) | 예정 |
| 4 | 소화: 노즐에서 물 구슬 발사, 맞으면 불 HP 감소 · 불꽃 축소 | 예정 |
| 5 | ROS 2 Jazzy 브리지 + 웹 HUD (지도 · 카메라 · 감지 알림 · 화재 현황) | 예정 |
| 6 | 서울 거리 배경, 데모 영상 | 예정 |

## 한계

- MuJoCo 는 불 · 연기 · 물을 시뮬레이션하지 않는다. 모두 도형과 규칙(HP)으로 흉내 낸다.
- Go2 모델은 [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie) (BSD-3-Clause) 것을 그대로 쓰며 저장소에 넣지 않는다.
