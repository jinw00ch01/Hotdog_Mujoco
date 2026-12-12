# 설치와 실행

[README](../../README.md) · [문서 목록](README.md)

Ubuntu 24.04, Python 3.12 기준.

```bash
uv venv .venv --python 3.12 && uv pip install --python .venv/bin/python -r requirements.txt
./scripts/fetch_go2.sh          # Go2 와 드론(Skydio X2) 모델. ~/mujoco_menagerie 가 이미 있으면 생략
.venv/bin/python scripts/view.py --cutaway
```

- `--spawn entrance|lobby|stairs|2f|...|10f|roof` 시작 위치 (Hotdog1 의 자리. Hotdog2 는 늘 출입구 앞에서 시작한다)
- `--robots 1` Go2 한 대만 (기본은 두 대). 두 대일 때 `Tab` 으로 로봇을 고른다. 시점(추적 · Body 카메라), 방향키 조종, 물대포,
  층 옮기기, 계단 오르내리기는 고른 로봇에 듣고, 화면 왼쪽 위에 고른 로봇의 이름이 나온다
- `--seed 1` 화재 시나리오의 씨앗 (주지 않으면 띄울 때마다 다른 층에 불이 난다. 불이 난 층을 터미널에 적는다),
  `--scenario all` 모든 층에 불이 두세 곳씩 있는 예전 시나리오
- 뷰어 안에서 로봇 옮기기: 숫자 키 `1`~`9`, `0` 은 그 층으로(0 은 10층), `PageUp`/`PageDown` 한 층 위/아래,
  `E` 출입구 앞, `S` 1층 계단 앞 (`--classic` 에서는 숫자 키와 PageUp/PageDown 만)
- 마우스: 왼쪽 드래그 회전, 오른쪽 드래그 이동(Shift 와 함께면 위아래), 휠 확대/축소
- 키: `C` 시점 바꾸기 (자유 → 추적 카메라 → Body 카메라 → 드론 카메라), `F` 로봇 따라가기, `L` 라이다 점 켜고 끄기, `Esc` 종료
- `--view free|chase|body|drone` 처음 시점
- `--cutaway` 외벽을 반투명하게, `--no-hazards` 불 · 연기 · 사람 없이
- `--lidar` 라이다가 맞은 점을 그리고 IMU 값을 1초마다 출력
- `--fast` 천장등 그림자를 꺼서 더 빠르게 (RTX 5060 노트북, 1280x720: 기본 20~30 fps, `--fast` 약 35 fps)
- `--classic` 예전 MuJoCo 기본 뷰어(고전 OpenGL 렌더러). GPU 가 Vulkan 을 지원하지 않을 때 쓴다
- `.venv/bin/python scripts/render_preview.py` 창 없이 `docs/images/` 그림을 다시 만든다
- 걷기 (`policies/walk.npz` 가 있을 때): 방향키 `↑` `↓` 앞뒤, `←` `→` 제자리 회전, `Shift`+`←` `→` 옆걸음.
  누르는 동안만 움직인다. 계단 앞에서 `U` 를 누르면 한 층 올라가고 `D` 는 한 층 내려가는 경로를 따라간다
  (방향키를 누르면 멈춘다).
  `--stand` 정책 없이 서 있기만, `--command 0.5,0,0` 처음부터 이 속도로 걷기
- 드론: `R` 을 누르면 정찰 드론이 떠서 건물을 훑고, 불이 난 층을 터미널과 화면 왼쪽 위에 적은 뒤 건물 앞에 떠서 지켜본다.
  드론 시점(`C` 로 바꾼다)에서는 앞 카메라가 보이고 옥상 위를 지날 때는 아래 카메라로 바뀐다.
  `--scout --view drone --boxes` 는 뜨자마자 드론을 띄우고 드론 카메라에 감지 상자를 그린다
- 임무: `M` 을 누르면 수색 · 진압 임무를 시작한다. 로봇이 1층에 있고 드론이 아직 정찰하지 않았으면 드론이 먼저 정찰하고,
  드론이 찾은 층으로 로봇이 출발한다 (기다리는 중에 `M` 을 한 번 더 누르면 바로 출발, `--no-scout` 는 늘 드론 없이).
  다른 층에 있으면 그 층부터 바로 시작한다. 임무 중에 다시 누르면 잠깐 멈추고 또 누르면 이어 간다.
  방향키를 누르면 임무가 멈추고 직접 조종한다. `--mission` 은 뜨자마자 시작한다 (`--view chase` 와 함께 보면 좋다).
  화면 왼쪽 위에 끈 불 수, 찾은 사람 수, 로봇마다의 상태 · 지금 있는 층 · 맡은 층 (다른 로봇을 기다리는 중이면 `WAIT`),
  드론의 상태와 드론이 찾은 화재 층이 나온다
- 감지 상자: `B` 를 누르면 Body 카메라 시점과 드론 카메라 시점(`C` 로 바꾼다)에 불 · 연기 · 사람의 상자와 거리가 그려진다.
  `--view body --boxes` 는 처음부터 그렇게 뜬다
- 물대포: `Space` 를 누르고 있는 동안 정면으로 물을 쏜다 (2.5 m 앞 바닥쯤에 떨어진다). 불 앞 2~3 m 에 서서 쏘면
  불꽃이 줄다가 꺼진다. 임무 중에는 임무가 알아서 겨누고 쏜다 (`--classic` 에서는 임무 중에만 물이 나온다)
- `.venv/bin/python scripts/walk_test.py --floors 10` 창 없이 1층에서 옥상까지 계단 오르기 시험
  (`--start 11 --down --floors 10` 옥상에서 내려오기, `--lobby` 평지 걷기, `--video out.mp4` 추적 카메라 영상.
  계단의 불은 걷기를 막지 않는다. 불을 끄고 지나가는 것은 임무의 일이다)
- `.venv/bin/python scripts/stair_soak.py --trials 48` 건물 계단을 출발 자리 · 방향 · 속도를 조금씩 바꿔 가며 여러 번 오르내려,
  넘어지거나 선 채로 굳는 일을 센다 (`--speed 0.3 0.9` 속도 범위, `--jobs 8` 동시에 돌릴 수, `--json out.json`)
- `.venv/bin/python scripts/drone_scan.py --seed 1` 창 없이 드론 정찰만 돌리고, 드론이 짚은 화재 층을 정답과 견준다
  (`--seeds 1 2 3 4 5` 여러 시나리오를 차례로, `--image out.png` 드론 카메라에 감지 상자를 그린 그림 여섯 장,
  `--video out.mp4` 드론 앞 카메라 영상, `--json out.json` 결과 숫자)
- `.venv/bin/python scripts/mission.py --seed 1` 창 없이 드론 정찰과 임무를 처음부터 끝까지 돌리고 결과를 정답과 견준다.
  드론이 찾은 층만 수색하고, Go2 두 대가 그 층을 나눠 맡는다 (씨앗 1 은 Hotdog1 이 8층, Hotdog2 가 6층. `--seed` 를 빼면 매번 다른 층)
  (`--robots 1` Go2 한 대가 다 하기, `--no-movers` 움직이는 사람 없이,
  `--no-scout` 드론 없이 시나리오가 아는 화재 층으로, `--scenario all` 모든 층에 불이 있는 예전 시나리오로 드론 없이 1층부터 10층까지,
  `--floors 2` 2층까지만, `--targets 3 5` 수색할 층을 직접,
  `--no-return` 마지막 층에서 끝, `--map out.png` 지나간 길 그림, `--video out.mp4` 추적 카메라 영상,
  `--json out.json` 결과 숫자, `--detector truth` 카메라 그림 없이 정답 위치로 감지).
  영상은 실제 속도로 저장된다. `--video-speed 4` 로 줄이면 화면 구석에 "x4 speed" 가 찍힌다. `--video-size 1600x900` 으로 크기를 바꾼다.
  두 대일 때 영상은 화면을 둘로 나눠 두 로봇의 추적 카메라를 같이 담는다 (`--video-robot 1` 은 Hotdog1 만, `2` 는 Hotdog2 만)
- `.venv/bin/python scripts/perception_test.py` 창 없이 카메라 감지기를 정답과 견준다
  (`--poses 100` 층마다 볼 자리 수, `--image out.png` 감지 상자를 그린 그림, `--fire-seed 1` 화재 시나리오의 씨앗,
  `--scenario all` 예전 시나리오)

임무에는 C++ 라이브러리가 필요하다. 처음 실행할 때 `build/cpp/` 에 저절로 빌드되며 cmake 와 g++ 이 있어야 한다
(`sudo apt install cmake g++`). 직접 빌드하고 단위 시험을 돌리려면:

```bash
cmake -S cpp -B build/cpp -DCMAKE_BUILD_TYPE=Release && cmake --build build/cpp -j
ctest --test-dir build/cpp --output-on-failure
```

텍스처는 처음 실행할 때 `build/textures/` 에 만들어진다 (내려받는 파일 없음).

## ROS 2 로 실행

ROS 2 Jazzy (`/opt/ros/jazzy`) 와 colcon 이 있어야 한다. 더 받는 패키지는 없다.

```bash
scripts/ros_up.sh
```

워크스페이스(`ros2/`)를 `build/ros2/` 에 빌드하고 시뮬레이터, 임무 노드 둘, 정찰 · 배정 노드, HUD 를 한꺼번에 띄운다.
드론이 먼저 정찰하고 Go2 두 대가 화재 층으로 출동한다. 브라우저에서 <http://127.0.0.1:8080> 을 열면 HUD 가 나온다.
`Ctrl-C` 로 모두 내린다.

- `scripts/ros_up.sh seed:=1` 화재 시나리오의 씨앗 (비우면 매번 다른 층), `scenario:=all` 모든 층에 불이 있는 예전 시나리오
- `top_floor:=2` 2층까지만, `return_home:=false` 마지막 층에서 끝
- `autostart:=false` HUD 의 "임무 개시" 단추(또는 대상마다의 "정찰 개시" · "출동" 단추)를 누를 때까지 기다린다
- `robots:=1` Go2 한 대만, `scout:=false` 드론 정찰 없이 (로봇들이 화재 층을 미리 안다), `movers:=false` 움직이는 사람 없이
- `rate:=0` 낼 수 있는 가장 빠른 속도로 (기본은 실제 속도인 1), `camera:=false` 카메라 그림을 내보내지 않는다
- `detector:=truth` 카메라 그림 대신 정답 위치로 감지, `hud:=false` HUD 없이, `hud_port:=9000` 다른 포트
- `exit_when_done:=true` 임무가 끝나면 결과를 적고 모두 내린다
- `python3 scripts/ros_test.py` 위의 것을 예전 시나리오의 1 · 2층만 (두 대가 한 층씩) 가장 빠르게 돌리며 HUD 의 주소들과 명령,
  임무 결과를 확인한다 (`--seed 1` 드론 정찰부터 하는 2~3개 층 화재 시나리오, `--manual-start` HUD 의 개시 명령들까지,
  `--robots 1` 한 대, `--floors 10` 예전 시나리오의 전체)
- 따로 띄우려면 `scripts/ros_build.sh` 로 빌드하고 `source build/ros2/install/setup.bash` 를 한 뒤
  `ros2 launch hotdog_mission mission.launch.py namespace:=hotdog1` (로봇마다), `ros2 run hotdog_mission scout_node`,
  `ros2 run hotdog_hud hud`, `.venv/bin/python scripts/ros_sim.py` 를 각각 돌린다

토픽은 이 컴퓨터 밖으로 나가지 않게 해 두었다 (`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`). HUD 도 이 컴퓨터에서만 열린다.

## 데모 영상 만들기

README 맨 앞의 영상(`docs/assets/demo/hotdog_demo.mp4`, 9분 16초)을 만든 방법이다. 같은 씨앗의 임무를 두 번 돌린다. 한 번은 카메라 여섯 개를 녹화하고, 한 번은 HUD 화면을 녹화한다. 그다음 장면을 잘라 붙인다.
ffmpeg, google-chrome, 한글 글꼴(나눔고딕이나 Noto Sans CJK)을 쓴다.

```bash
mkdir -p build/demo
# 1. 카메라 영상 여섯 개와 사건 기록 (영상은 실제 속도로 찍히고, 그리는 데는 40분쯤 걸린다)
.venv/bin/python scripts/demo_record.py --seed 1 --dir build/demo | tee build/demo/cams.log
# 2. 다른 터미널에서 임무를 대기 상태로 띄워 두고 (녹화가 끝나면 Ctrl-C)
scripts/ros_up.sh seed:=1 autostart:=false | tee build/demo/hud.log
# 3. HUD 를 녹화한다. 3초 뒤에 "임무 개시" 단추를 누르고, 모의 시간에 맞춰 보는 대상을 바꾼다 (임무가 끝나면 녹화도 끝난다, 13분쯤)
.venv/bin/python scripts/hud_capture.py --video build/demo/hud.mp4 --times build/demo/hud.json --unit drone \
    --after "3:document.getElementById('team').click()" \
    --at "40:selectUnit('hotdog2')" --at "245:selectUnit('hotdog1')" --at "330:selectUnit('hotdog2')" \
    --at "420:selectUnit('hotdog1')" --at "600:selectUnit('hotdog2')" --at "630:selectUnit('hotdog1')" \
    --until "m => m.units.hotdog1.status.state === 7 && m.units.hotdog2.status.state === 7" --tail 6
# 4. 장면을 잘라 붙인다
.venv/bin/python scripts/make_demo.py --dir build/demo --out build/demo/hotdog_demo.mp4
```

- `demo_record.py` 는 `mission.py --seed N` 과 같은 임무를 돌리면서 드론의 앞 카메라, 드론을 뒤에서 따라가는 카메라, 로봇마다의
  몸체 정면 카메라와 추적 카메라를 저마다의 파일로 남긴다 (800x450, 초당 30장). 드론을 비추는 카메라는 모델에 없는 자유 카메라다.
  드론의 2.3 m 뒤 위에서 기체가 보는 쪽을 천천히 따라간다. 녹화한 임무의 결과는 녹화 없이 돌린 것과 같다 (로봇 임무 677초, 불 17곳, 사람 5명).
- 장면은 기록(`cams.log`, `hud.log`)에 적힌 사건의 시각으로 고른다. 역할 장면은 드론이 첫 화재 층을 확인한 때부터 12초, Hotdog1 이 맡은 층의
  둘째 불, Hotdog2 가 맡은 층의 셋째 불이다. 시나리오 장면은 정찰 시작, 정찰 끝, 임무 시작, 사람을 기다림, 첫 계단, 맡은 층의 첫 불,
  마지막 불, 임무 완료다. HUD 설명은 화면에 보이는 로봇이 불을 가장 오래 끄던 때 (이번에는 6층 문설주 뒤의 큰불, 34초) 위에 얹는다.
- HUD 녹화는 헤드리스 크롬의 화면을 초당 10장씩 실제 시간에 맞춰 찍고, 장면마다 모의 시간과 보는 대상을 `hud.json` 에 적는다.
  `--after S:JS` 는 녹화를 시작하고 S 초 뒤에, `--at T:JS` 는 모의 시간 T 초에 자바스크립트를 실행한다 (단추 누르기, 보는 대상 바꾸기).
  `scripts/hud_capture.py --out hud.png` 는 한 장만 찍고, `--unit hotdog1 --when "m => m.units.hotdog1.cannon.spray"` 처럼
  볼 대상과 찍을 순간을 고를 수 있다 ([Web HUD](web-hud.md) 의 그림을 이렇게 찍었다).
- 두 번째 실행의 가운데만 빨리 감는다 (`--speed`, 기본 2. 16 을 주면 영상이 3분 49초로 줄고 1600x900 이 유지된다). 영상이 19 MiB 를 넘으면 화질을 낮추고, 그래도 넘으면 1280x720 으로 줄인다
  (`--max-mib`).
- `--hud-only` 를 주면 HUD 에서 돌린 실행만 담는다 (임무 개시와 임무 완료는 실제 속도, 그 사이는 `--speed` 배속. 2배속이면 6분 30초, 1600x900).
- `--sheet out.png` 는 장면 아홉 개를 한 장씩 뽑아 한 그림으로 붙이고 (`docs/images/demo.png`), `--stills docs/images` 는 README 와 문서의
  계단 오르기 · 임무 장면 · 물줄기 그림을 카메라 영상에서 뽑는다. `--no-hud` 는 HUD 녹화 없이 카메라 장면만 붙인다.
