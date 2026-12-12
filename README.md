# Hotdog_Mujoco: 드론과 사족보행 로봇 두 대의 화재 수색 · 진압 시뮬레이션

![MuJoCo 4.0.1](https://img.shields.io/badge/MuJoCo-4.0.1-0B5FFF)
![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros)
![Python 3.12](https://img.shields.io/badge/Python-3.12-3776AB?logo=python&logoColor=white)
![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus&logoColor=white)
![PyTorch PPO](https://img.shields.io/badge/PyTorch-PPO%20(rsl__rl)-EE4C2C?logo=pytorch&logoColor=white)
![MuJoCo Warp](https://img.shields.io/badge/MuJoCo%20Warp-GPU%204096%20envs-76B900?logo=nvidia&logoColor=white)
![Ubuntu 24.04](https://img.shields.io/badge/Ubuntu-24.04-E95420?logo=ubuntu&logoColor=white)

> 서울 도심의 10층 건물에서 2~3개 층에 불이 난다. 정찰 드론이 건물 밖을 훑어 불이 난 층을 찾고, 물대포를 단 사족보행 로봇 두 대가 그 층을 나눠 맡는다.
> 로봇은 강화학습으로 익힌 걸음으로 비상계단을 올라가 불을 끄고 사람을 찾는다. 대피하는 사람들은 피해 다닌다.

개인 프로젝트 · PinkLAB 로보월드 2026 세미나(MuJoCo + ROS 2)에서 배운 MuJoCo 를 활용 · 2026-12-10 ~ 2026-12-12 · MuJoCo 시뮬레이션

**바로 가기** · [맵과 오브젝트](docs/engineering/world-and-objects.md) · [보행 강화학습](docs/engineering/locomotion-rl.md) · [객체 탐지와 거리 측정](docs/engineering/perception.md) · [Web HUD](docs/engineering/web-hud.md) · [시작하기](docs/engineering/getting-started.md) · [문서 목록](docs/engineering/README.md)

<!-- GitHub 편집 화면에 docs/assets/demo/hotdog_demo.mp4 를 끌어다 놓으면 user-attachments 주소가 생긴다. 그 주소를 이 줄 아래에 한 줄로 적으면 재생기가 뜬다. -->

<p align="center">
  <a href="docs/assets/demo/hotdog_demo.mp4"><img src="docs/assets/demo/demo_preview.gif" alt="데모 영상에서 뽑은 장면들. 외벽을 훑는 드론, 계단을 오르는 Hotdog, 불을 끄는 Hotdog, 관제 화면" width="900"></a><br>
  <sub>최종 데모 영상에서 뽑은 15초다. 그림을 누르면 전체 영상(9분 16초, <a href="docs/assets/demo/hotdog_demo.mp4">저장소의 파일</a>)이 열린다. 6층과 8층에 불이 난 시나리오를 두 번 돌렸다. 앞 2분 40초쯤은 드론과 Hotdog 두 대의 카메라를 나란히 놓은 실제 속도 장면과 관제 화면 설명이고, 뒤 6분 30초쯤은 관제 화면(Web HUD)의 "임무 개시" 단추로 시작한 실행을 2배속으로 담았다.</sub>
</p>

---

## 목차

1. [프로젝트 개요](#1-프로젝트-개요)
2. [시나리오와 임무 흐름](#2-시나리오와-임무-흐름)
3. [시스템 구성](#3-시스템-구성)
4. [맵과 오브젝트](#4-맵과-오브젝트)
5. [보행 강화학습](#5-보행-강화학습)
6. [객체 탐지와 거리 측정](#6-객체-탐지와-거리-측정)
7. [핵심 기술](#7-핵심-기술)
8. [관제 화면 (Web HUD)](#8-관제-화면-web-hud)
9. [주요 설계 결정](#9-주요-설계-결정)
10. [문제 해결 사례](#10-문제-해결-사례)
11. [검증 결과](#11-검증-결과)
12. [빠른 시작](#12-빠른-시작)
13. [리포지토리 구조](#13-리포지토리-구조)
14. [문서 지도](#14-문서-지도)
15. [한계와 다음 단계](#15-한계와-다음-단계)

---

## 1. 프로젝트 개요

| 항목 | 내용 |
|---|---|
| 한 줄 설명 | 정찰 드론 한 대와 소방 사족보행 로봇 두 대가 불이 난 건물을 수색하고 진압하는 MuJoCo 시뮬레이션 |
| 임무 | 드론이 화재 층을 찾는다. 로봇이 계단으로 올라가 그 층의 불을 모두 끄고, 사람의 위치를 알리고, 출입구로 돌아온다 |
| 로봇 | Hotdog1, Hotdog2 (Unitree Go2 에 물탱크와 팬 · 틸트 물대포), 정찰 드론 (Skydio X2) |
| 센서 | Body 카메라(깊이 포함), 추적 카메라, 360도 라이다, IMU, 드론의 앞 · 아래 카메라. 위치(odom)는 시뮬레이터 값 |
| 소프트웨어 | MuJoCo 4.0.1 (Filament 렌더러), MuJoCo Warp, rsl_rl (PPO), ROS 2 Jazzy, Python 3.12, C++17 |
| 실행 환경 | Ubuntu 24.04, RTX 5060 노트북 한 대 |
| 규모 | Python 약 12,300줄, C++ 약 6,600줄, 웹 HUD 약 1,400줄, ROS 2 메시지 15종, PR 22건 |

이 프로젝트는 PinkLAB 의 로보월드 2026 세미나(MuJoCo + ROS 2)에서 배운 MuJoCo 를 직접 써 보려고 시작했다. 세미나는 주행형 양팔 로봇을 MuJoCo 로 띄우고 ROS 2 브리지, 센서, Nav2, 웹 대시보드를 차례로 붙여 가는 19강짜리 과정이다. 여기서는 그 가운데 MJCF 모델링, 시뮬레이터와 ROS 2 를 잇는 브리지, 센서 토픽, 웹 대시보드를 가져와 새 시나리오에 맞게 다시 만들었다. 세미나에서 다루지 않은 강화학습 보행, 로봇 두 대의 협조, 드론 비행은 새로 공부해서 더했다.

| 세미나에서 배운 것 | 이 프로젝트에서 쓴 곳 |
|---|---|
| MJCF 모델과 뷰어 (3 · 4강) | 건물, 소품, 불, 사람을 파이썬으로 MJCF 로 만들고 Go2 와 드론에 물대포와 센서를 붙였다 |
| MuJoCo 와 ROS 2 의 브리지 (5강) | 시뮬레이터 노드 `hotdog_sim` 이 odom 과 센서를 내고 속도 명령과 물대포 명령을 받는다 |
| 센서, TF, odom (6 · 7강) | 라이다, IMU, 관절 상태, `/tf` 를 표준 메시지로 낸다 |
| Navigation 과 충돌 회피 (9 · 10강) | Nav2 를 쓰지 않고 격자 지도, A*, 사람 회피 규칙을 C++ 로 직접 썼다 |
| 웹 대시보드와 Web FMS (11 · 18강) | 드론과 로봇을 골라 보고 임무를 개시하는 [Web HUD](#8-관제-화면-web-hud) |

2026년 12월 10일에 적은 첫 시나리오는 "3층 건물, 물대포를 단 4족보행 로봇 한 대, 계단은 강화학습, 불을 보면 끄기, HUD 로 지켜보기" 였다. 같은 날의 첫 커밋에서 로봇은 3층 건물 앞에 서 있기만 했다. 사흘 동안 12단계를 거치며 건물은 10층이 되고 드론, 두 번째 로봇, 걸어 다니는 사람이 들어왔다. 단계별 이력과 세미나와의 대응은 [개발 이력](docs/engineering/development-history.md)에 있다.

<p align="center">
  <img src="docs/assets/history/first_commit_overview.png" alt="첫 커밋의 3층 건물" width="48%">
  <img src="docs/images/overview.png" alt="지금의 10층 건물과 거리" width="48%"><br>
  <sub>왼쪽은 첫 커밋(2026-12-10)의 장면, 오른쪽은 지금의 장면이다.</sub>
</p>

## 2. 시나리오와 임무 흐름

한낮의 10층 주상복합 건물이다. 1층을 뺀 층 가운데 2~3개 층이 무작위로 골라져 그 층 전체에 불이 난다. 그 층으로 올라가는 비상계단의 계단참에도 불이 있다. 모든 층에 사람이 있고, 일부는 걸어 다니거나 비상계단으로 대피한다. 씨앗(`--seed`)이 같으면 같은 시나리오가 나온다.

```mermaid
flowchart LR
  A["드론 이륙"] --> B["남쪽 유리 외벽을<br/>1층부터 옥상까지 정찰<br/>(34초)"]
  B --> C["화재 층 보고"]
  C --> D["층 나누기<br/>높은 층은 Hotdog1"]
  D --> E["Hotdog1 · Hotdog2 출동"]
  E --> F["비상계단<br/>계단참의 불을 끄며 오름"]
  F --> G["맡은 층 수색<br/>방 6개와 로비"]
  G --> H["불 소화 · 사람 위치 알림"]
  H --> G
  G --> I["출입구로 복귀"]
  B -.-> J["건물 앞에서<br/>계속 지켜봄"]
```

로봇 한 대의 임무는 C++ 상태기계가 정한다.

```mermaid
stateDiagram-v2
  [*] --> 계단: 출동
  계단 --> 계단: 계단참에 불이 보이면 그 자리에서 소화
  계단 --> 수색: 맡은 층 도착
  수색 --> 둘러보기: 살필 곳 도착
  둘러보기 --> 수색: 한 바퀴 돎
  수색 --> 접근: 불 발견
  둘러보기 --> 접근: 불 발견
  접근 --> 소화: 2.2 m 앞 도착
  소화 --> 수색: 불이 안 보임
  수색 --> 계단: 이 층 완료
  계단 --> 복귀: 마지막 층 완료
  복귀 --> [*]: 출입구 도착
```

어느 상태에서든 4초 동안 15 cm 도 못 움직이면 잠깐 물러났다가 경로를 다시 잡는다. 가는 길에 사람이 있으면 서서 기다리거나 돌아간다. 상태별 조건과 예외 처리는 [수색 · 진압 임무](docs/engineering/mission.md)에 있다.

<p align="center">
  <img src="docs/images/mission_frames.png" alt="임무의 여섯 장면. 외벽을 훑는 드론, 로비로 들어선 Hotdog1, 사람을 기다리는 Hotdog2, 불을 끄는 Hotdog2, Body 카메라로 본 불, 출입구로 돌아온 두 대" width="900"><br>
  <sub>6층과 8층에 불이 난 임무(씨앗 1)의 장면. 왼쪽 위부터 외벽을 훑는 드론, 1층 로비로 들어선 Hotdog1, 지나가는 사람을 기다리는 Hotdog2, 6층의 불을 끄는 Hotdog2, Hotdog1 의 Body 카메라로 본 8층의 불, 임무를 마치고 돌아온 두 대.</sub>
</p>

씨앗 1 에서는 드론이 34초 만에 6층과 8층을 짚고, Hotdog1 이 8층, Hotdog2 가 6층을 맡는다. 두 대가 불 17곳을 모두 끄고 화재 층의 사람 5명을 모두 찾아 677초 만에 돌아온다.

## 3. 시스템 구성

같은 임무를 두 가지로 돌릴 수 있다. 한 프로세스로 돌리면 파이썬 시뮬레이션이 C++ 라이브러리를 직접 부른다. ROS 2 로 돌리면 시뮬레이터, 로봇마다의 임무 노드, 정찰 · 배정 노드, HUD 가 따로 떠서 토픽으로만 주고받는다. 판단하는 코드는 두 경우에 같은 C++ 소스다.

```mermaid
flowchart LR
  subgraph SIM["hotdog_sim · Python · MuJoCo"]
    PHY["물리 500 Hz<br/>건물 · 불 · 사람 · 물 구슬"]
    POL["보행 정책 50 Hz<br/>numpy 추론"]
    PER["카메라 감지 5 Hz<br/>라이다 · 사람 추적 10 Hz"]
    FLY["드론 비행 제어"]
  end
  subgraph CORE["hotdog_core · C++17"]
    SC["hotdog_scout<br/>정찰 경로 · 화재 층 보고<br/>층 나누기"]
    M1["hotdog1/hotdog_mission<br/>임무 상태기계 · A*"]
    M2["hotdog2/hotdog_mission<br/>임무 상태기계 · A*"]
  end
  HUD["hotdog_hud<br/>rclpy + HTTP 서버"]
  WEB["브라우저<br/>127.0.0.1:8080"]
  PER -->|"odom · 감지 · 사람"| M1
  PER -->|"odom · 감지 · 사람"| M2
  PER -->|"드론 odom · 감지"| SC
  M1 -->|"cmd_vel · 물대포"| POL
  M2 -->|"cmd_vel · 물대포"| POL
  SC -->|"드론 목표"| FLY
  SC -->|"층 배정 · 출동"| M1
  SC -->|"층 배정 · 출동"| M2
  M1 <-.->|"자리 · 계단 차지 · 끈 불"| M2
  SIM --> HUD
  CORE --> HUD
  HUD <--> WEB
  HUD -->|"개시 · 일시정지"| SC
```

| 구성 요소 | 언어 | 책임 |
|---|---|---|
| `hotdog/world`, `hotdog/scene.py` | Python | 건물, 소품, 화재 시나리오, 사람을 MJCF 로 만들고 로봇과 드론을 합친다 |
| `hotdog/rl`, `hotdog/control` | Python | 보행 학습 환경(GPU)과 학습한 정책의 실행기(numpy) |
| `hotdog/perception`, `hotdog/sensors` | Python | 카메라 감지기, 드론 감지기, 사람 추적기, 라이다, IMU |
| `cpp/` (`hotdog_core`) | C++17 | 격자 지도, A*, 경로 따라가기, 임무 상태기계, 로봇끼리 길 나누기, 사람 피하기, 물 구슬, 드론의 정찰 계획과 보고 |
| `ros2/hotdog_mission` | C++ | `hotdog_core` 를 감싼 임무 노드(로봇마다 하나)와 정찰 · 배정 노드 |
| `ros2/hotdog_hud` | Python, JS | 웹 HUD 노드와 화면. 바깥 라이브러리 없음 |
| `ros2/hotdog_msgs` | msg | 감지, 물대포 명령, 임무 상태와 사건, 건물 도면, 층 배정 등 15종 |

`hotdog_core` 는 ROS 도 MuJoCo 도 모른다. 시간, 로봇 자세, 감지 목록을 받아 속도 명령과 물대포 각도를 낸다. 그래서 가짜 로봇으로 단위 시험을 돌릴 수 있고, 파이썬(ctypes)과 rclcpp 노드가 같은 소스를 쓴다. 노드, 토픽 27종, 시뮬레이터와 노드의 발맞춤은 [ROS 2 구성](docs/engineering/ros2-and-hud.md)에 있다.

## 4. 맵과 오브젝트

장면 전체를 파이썬 코드로 만든다. 내려받는 3D 자산은 MuJoCo Menagerie 의 Go2 와 Skydio X2 뿐이고 나머지는 기본 도형의 조합이다. 물체별 치수와 규칙은 [맵과 오브젝트](docs/engineering/world-and-objects.md)에 있다.

### 건물과 거리

<table>
  <tr>
    <td width="33%" align="center"><img src="docs/images/tower.png" alt="길 건너에서 본 10층 건물"><br><sub><b>건물.</b> 24 m x 14 m, 10개 층에 옥상. 남쪽 면이 유리라서 드론이 밖에서 안을 본다. 불이 난 층의 창밖으로 연기가 샌다.</sub></td>
    <td width="33%" align="center"><img src="docs/images/floors.png" alt="2층부터 10층까지 위에서 본 평면"><br><sub><b>층.</b> 층마다 방 여섯, 복도, 로비, 북동쪽 계단실. 1층 상가, 2~6층 사무실, 7~10층 주거로 가구가 다르다.</sub></td>
    <td width="33%" align="center"><img src="docs/images/rooftop.png" alt="옥상의 대피 장소와 설비"><br><sub><b>옥상.</b> H 표시가 대피 장소다. 아래 계단이 막힌 사람들이 올라와 손을 흔들고, 드론이 위에서 본다.</sub></td>
  </tr>
  <tr>
    <td align="center"><img src="docs/assets/objects/stairs_cutaway.png" alt="ㄷ자 비상계단"><br><sub><b>비상계단.</b> 외벽을 반투명하게 그린 북동쪽 계단실. 단 높이 15 cm, 디딤판 28 cm, 폭 1.3 m 의 ㄷ자 계단이고 한 구간에 로봇 한 대만 들어간다.</sub></td>
    <td align="center"><img src="docs/images/street.png" alt="출입구 앞 거리와 소방차"><br><sub><b>거리.</b> 소방차, 주차 차량, 라바콘, 소화전, 가로수. 출입구 앞이 로봇의 출발점이자 복귀점이다.</sub></td>
    <td align="center"><img src="docs/assets/objects/drone_pad_street.png" alt="드론 이착륙장"><br><sub><b>이착륙장.</b> 도로 위의 초록 원. 드론이 여기서 떠서 정찰한다. 출입구 앞에 Hotdog 두 대가 서 있다.</sub></td>
  </tr>
</table>

### 로봇과 드론

<table>
  <tr>
    <td width="50%" align="center"><img src="docs/assets/objects/hotdog_parts.png" alt="Hotdog 의 부품. 물탱크, 물대포, 라이다, Body 카메라"><br><sub><b>Hotdog.</b> Unitree Go2 에 물탱크(1 kg), 팬 · 틸트 물대포, 360도 라이다, IMU, Body 카메라를 붙였다. 모두 17.0 kg.</sub></td>
    <td width="50%" align="center"><img src="docs/assets/objects/drone_parts.png" alt="정찰 드론 Skydio X2"><br><sub><b>정찰 드론.</b> Skydio X2 (1.325 kg)에 앞 카메라(화각 70도)와 아래 카메라(80도)를 붙였다. 카메라는 모양이 없어 자리를 파란 동그라미로 표시했다.</sub></td>
  </tr>
</table>

### 불, 연기, 물

MuJoCo 는 연소와 유체를 계산하지 않는다. 불과 연기는 충돌하지 않는 도형이고, 불마다 HP 가 있어 물 구슬을 맞으면 준다.

<table>
  <tr>
    <td width="25%" align="center"><img src="docs/assets/objects/fire_normal.gif" alt="일렁이는 보통 불"><br><sub><b>보통 불.</b> HP 100. 물 구슬 300개를 맞으면 꺼진다.</sub></td>
    <td width="25%" align="center"><img src="docs/assets/objects/fire_big.png" alt="천장까지 닿는 큰불"><br><sub><b>큰불.</b> 불꽃이 천장까지 닿는다. HP 300. 층마다 두 곳.</sub></td>
    <td width="25%" align="center"><img src="docs/assets/objects/fire_stair.png" alt="계단참의 불"><br><sub><b>계단참의 불.</b> 반 층 위에 있다. 계단 앞에 서서 4 m 거리에서 쏘아 끈다.</sub></td>
    <td width="25%" align="center"><img src="docs/assets/objects/smoke_window.png" alt="창밖으로 새는 연기"><br><sub><b>창밖 연기.</b> 불이 난 6층과 8층의 창틈 일곱 곳에서 새는 연기. 드론이 밖에서 보는 단서다.</sub></td>
  </tr>
</table>

<p align="center">
  <img src="docs/assets/objects/ember.png" alt="같은 불을 세기 1.0, 0.2, 0 으로 놓은 세 장면. 온전한 불꽃, 속불꽃과 잉걸불, 그을음 자국" width="900"><br>
  <sub>HP 가 줄면 불꽃 갈래가 하나씩 사라진다. 왼쪽부터 세기 1.0, 0.2, 0 이다. 꺼진 자리에는 그을음만 남는다.</sub>
</p>

<p align="center">
  <a href="docs/assets/objects/fire_extinguish.mp4"><img src="docs/assets/objects/fire_extinguish.gif" alt="Hotdog1 이 방 문 앞에서 물 구슬을 쏘아 불을 끄는 장면" width="560"></a><br>
  <sub>8층에서 불 하나를 끄는 Hotdog1 (실제 속도, 쏘기 시작해서 꺼질 때까지 5.2초). 물은 노즐에서 1초에 90개씩 나가는 구슬이다. 포물선으로 날아가 불의 부피에 들어간 구슬만큼 HP 가 준다. 벽이나 가구에 먼저 닿으면 튀고 만다.</sub>
</p>

### 사람

<table>
  <tr>
    <td width="55%" align="center"><img src="docs/assets/objects/people_kinds.png" alt="서 있는 사람, 쓰러진 사람, 걷는 사람, 손을 흔드는 사람"><br><sub><b>사람의 모습.</b> 왼쪽부터 서 있는 사람, 쓰러진 사람, 층 안을 돌아다니는 사람, 옥상에서 손을 흔드는 사람. 씨앗 1 에는 47명이 있다 (서 있는 17, 쓰러진 1, 돌아다니는 10, 대피하는 17, 옥상 2).</sub></td>
    <td width="45%" align="center"><img src="docs/assets/objects/people_evacuate.gif" alt="대피하는 사람들"><br><sub><b>대피.</b> 3층에서 내려온 사람이 1층 출입구로 나온다 (실제 속도). 아래 계단에 불이 없으면 이렇게 1층으로 내려가 인도에 모이고, 막혔으면 옥상으로 올라간다.</sub></td>
  </tr>
</table>

화재 층에 제자리로 있는 사람을 찾아 위치를 알리는 것이 임무다. 걷는 사람은 로봇이 피해야 할 대상이다.

### 실내 소품

<p align="center">
  <img src="docs/assets/objects/props_catalog.png" alt="소품을 종류마다 하나씩 그려 늘어놓은 그림" width="900"><br>
  <sub>소품 40종 (실내 29, 거리 7, 옥상 4). 칸마다 이름과 크기가 적혀 있다. 장면에는 약 850개가 놓인다. 가구는 지도에서 길을 막고, 카메라와 물줄기를 가린다. 상자는 밀리는 물체다.</sub>
</p>

## 5. 보행 강화학습

Hotdog 의 걷기와 계단 오르기는 PPO 로 학습한 정책 하나가 맡는다. 속도 명령을 받아 다리 관절 12개의 목표 각도를 50 Hz 로 낸다. 학습 환경, 보상, 평가는 [보행 강화학습](docs/engineering/locomotion-rl.md)에 있다.

학습은 화면을 그리지 않는 GPU 환경에서 Go2 4096대로 했다. 아래 영상은 학습 도중 100회마다 저장된 체크포인트를 꺼내, 같은 학습 지형을 CPU MuJoCo 에 다시 만들어 돌려서 찍었다.

<p align="center">
  <a href="docs/assets/rl/train_stages.mp4"><img src="docs/assets/rl/train_stages.gif" alt="학습 지형 위의 Go2 14대를 학습 100회, 300회, 최종 정책으로 본 영상. 100회에서는 넘어지고 최종에서는 모두 걷는다" width="720"></a><br>
  <sub>연습 중인 정책. 위에서부터 갱신 100회, 300회, 최종(3000 + 1500회)의 정책이다. 왼쪽은 울퉁불퉁한 바닥, 오른쪽은 오르는 계단(단 13.3 cm)이고 14대 모두 "앞으로 0.6 m/s" 명령을 받는다. 8초 동안 100회 정책은 6대가 넘어지며 평균 0.8 m 를 갔고, 최종 정책은 한 대도 넘어지지 않고 4.8 m 를 갔다. 그림을 누르면 0회와 1000회까지 담은 <a href="docs/assets/rl/train_stages.mp4">40초 영상</a>이 열린다.</sub>
</p>

<p align="center">
  <a href="docs/assets/rl/stairs_stages.mp4"><img src="docs/assets/rl/stairs_stages.gif" alt="단 높이 14.9 cm 계단에서 학습 300회, 1000회, 최종 정책을 나란히 놓은 영상" width="900"></a><br>
  <sub>건물 계단과 거의 같은 단 높이 14.9 cm 의 학습 계단. 9초 동안 300회 정책은 1.3 m, 1000회 정책은 3.0 m, 최종 정책은 5.2 m 를 가서 계단을 다 오른다.</sub>
</p>

| 항목 | 내용 |
|---|---|
| 시뮬레이터 | MuJoCo Warp (GPU). Go2 4096대를 한꺼번에 돌린다 |
| 알고리즘 | rsl_rl 의 PPO. 정책과 가치 함수는 512-256-128 MLP |
| 로봇 모델 | 건물 장면과 같은 Hotdog (물탱크, 물대포, 센서 포함 17.0 kg) |
| 지형 | 평지, 울퉁불퉁한 바닥, 오르는 계단, 내려가는 계단을 10단계 난이도로 깐 높이맵. 단 높이 4~18 cm |
| 관측 (183개) | 몸통 속도, 자이로, 자세, 속도 명령, 관절 각도와 속도, 직전 출력, 몸 주변 15 x 9 점의 바닥 높이 |
| 출력 | 관절 12개의 목표 각도 (50 Hz). PD 로 토크를 낸다 |
| 무작위화 | 바닥 마찰, PD 이득, 몸통 무게, 관측 잡음, 옆에서 밀기 |
| 학습량 | 3000번 갱신(약 65분) 뒤 보상을 고쳐 1500번(약 42분) 이어 학습. RTX 5060 노트북 |
| 내보내기 | 가중치를 `policies/walk.npz` 로 내보내 건물 장면에서는 numpy 로 추론한다 |

<p align="center">
  <img src="docs/assets/rl/curves.png" alt="갱신 횟수에 따른 평균 보상, 에피소드 길이, 지형 난이도, 넘어짐 비율, 탐색 표준편차, 토크 한도 비율 곡선" width="900"><br>
  <sub>텐서보드 기록에서 뽑은 학습 곡선. 가로축은 갱신 횟수이고 점선(3000회)부터가 진행 보상을 더한 이어 학습이다. 지형 난이도 평균은 6.4 까지 올라갔다. 600회 근처의 골은 학습이 한 번 끊겨 체크포인트에서 이어 간 자리다.</sub>
</p>

<p align="center">
  <img src="docs/assets/rl/terrain.png" alt="학습 지형을 위에서 본 그림. 종류 20열, 난이도 10행" width="900"><br>
  <sub>학습 지형 200칸(168 m x 88 m). 열은 평지 1, 울퉁불퉁한 바닥 2, 오르는 계단 12, 내려가는 계단 5 이고 행이 난이도다. 명령대로라면 갔어야 할 거리의 80% 를 가면 어려운 칸으로, 절반도 못 가면 쉬운 칸으로 옮긴다.</sub>
</p>

<p align="center">
  <a href="docs/assets/rl/building_stairs.mp4"><img src="docs/assets/rl/building_stairs.gif" alt="건물의 비상계단을 1층에서 2층으로 오르는 Hotdog" width="32%"></a>
  <a href="docs/assets/rl/building_walk.mp4"><img src="docs/assets/rl/building_walk.gif" alt="로비에서 앞으로, 뒤로, 옆으로 걷고 제자리에서 도는 Hotdog" width="32%"></a>
  <img src="docs/assets/rl/height_scan.png" alt="계단을 오르는 Hotdog 와 발밑 높이 스캔 135점" width="32%"><br>
  <sub>학습한 정책을 건물에서 돌린 것이다. 왼쪽은 1층에서 2층으로 오르는 비상계단(단 15 cm, 15.7초), 가운데는 로비에서 앞, 뒤, 옆, 제자리 회전 명령을 차례로 따르는 모습, 오른쪽은 정책이 보는 발밑 높이 스캔 135점(하늘색)이다.</sub>
</p>

| 시험 | 결과 |
|---|---|
| 건물 계단 1층에서 옥상까지 | 10개 층 모두 도착, 196초 (층마다 16~20초) |
| 건물 계단 옥상에서 1층까지 | 10개 층 모두 도착, 206초 |
| 학습 지형 오르는 계단 12 · 15 · 16 · 18 cm (512대씩) | 98% · 96% · 95% · 87% |
| 학습 지형 내려가는 계단 12 · 15 · 16 · 18 cm | 100% · 99% · 97% · 95% |
| 건물 계단 반복 시험 (1층, 10층, 1층을 48번) | 계단 구간 1728개에서 넘어짐 0, 굳음 0 |
| 학습 쪽 정책과 내보낸 정책의 행동 차이 | 최대 9e-7 |

처음 정책은 3750번을 갱신하고도 15 cm 계단 오르기가 1% 였다. 그 뒤 바꾼 네 가지 가운데 정책이 몸통 속도를 보게 한 것의 효과가 가장 컸다. 속도를 못 보면 계단에 걸려 멈춘 것과 걷고 있는 것을 구별하지 못한다. 그 뒤에도 건물 계단에서 드물게 선 채로 굳는 버그가 있었고, 원인 두 가지를 찾아 고쳤다 ([10장](#10-문제-해결-사례)의 첫 행).

## 6. 객체 탐지와 거리 측정

Hotdog 와 드론은 카메라로 불, 연기, 사람을 찾고 거리를 잰다. 이 감지기는 학습한 모델이 아니다. 물체를 가려내는 일은 시뮬레이터의 세그멘테이션 렌더에 맡기고, 거리는 찍힌 픽셀을 광선으로 되쏘아 계산한다. 방법과 평가는 [객체 탐지와 거리 측정](docs/engineering/perception.md)에 있다.

| 기능 | 방식 | 학습 |
|---|---|---|
| 걷기와 계단 오르기 | PPO 정책 | 학습함 (4500번 갱신) |
| 불 · 연기 · 사람 탐지 | 세그멘테이션 그림에서 개체별 픽셀 수를 세어 문턱을 넘는 것 | 학습 없음 |
| 거리와 위치 | 개체마다 픽셀 최대 300개를 광선으로 되쏘아 얻은 점들의 중앙값 | 계산 |
| 경로와 임무 판단 | A* 와 상태기계 | 규칙 |
| 드론 비행 | 쿼드로터 기하 제어기 | 제어 |

<p align="center">
  <img src="docs/assets/perception/hotdog_pipeline.png" alt="Body 카메라 한 장면이 감지 결과가 되는 순서. 컬러 그림, 세그멘테이션, 깊이를 잰 픽셀, 상자와 거리" width="900"><br>
  <sub>Hotdog 의 Body 카메라 한 장이 감지 결과가 되는 순서. (a) 컬러 그림, (b) 세그멘테이션 (불 빨강, 연기 회색, 사람 파랑), (c) 깊이를 잰 픽셀 1500개, (d) 결과. 8층의 이 자리에서는 불 둘(6.0 m, 8.0 m), 연기 둘(5.7 m, 6.4 m), 사람 하나(4.3 m)가 나왔다.</sub>
</p>

1. 세그멘테이션 그림을 그린다. 픽셀마다 어떤 도형이 찍혔는지 나온다.
2. 불꽃, 연기, 사람 도형의 픽셀을 개체별로 센다. 불은 40픽셀, 사람은 80픽셀, 연기는 1000픽셀을 넘어야 감지로 친다.
3. 개체마다 픽셀을 최대 300개 골라, 카메라에서 그 픽셀을 지나는 광선이 도형과 만나는 점을 구한다 (`mju_rayGeom`). 깊이 카메라가 주는 값과 같다.
4. 그 점들까지 거리의 중앙값이 거리다. 점들의 세계 좌표에서 위치와 크기를 어림한다.

### Hotdog

<p align="center">
  <a href="docs/assets/perception/hotdog_detect.mp4"><img src="docs/assets/perception/hotdog_detect.gif" alt="Hotdog2 의 Body 카메라 영상. 불, 연기, 사람에 상자와 거리가 붙어 있고 로봇이 불로 다가간다" width="48%"></a>
  <img src="docs/images/detections.png" alt="여러 자리에서 본 감지 결과" width="48%"><br>
  <sub>왼쪽은 6층에서 불로 다가가는 Hotdog2 의 Body 카메라다 (실제 속도, 누르면 22초 영상). 상자 위 숫자가 거리이고 빨강은 불, 회색은 연기, 파랑은 사람이다. 8.5초 동안 가장 가까운 불까지의 거리가 5.2 m 에서 1.9 m 로 준다. 오른쪽은 여러 자리에서 본 감지 결과다.</sub>
</p>

Body 카메라는 640x360, 세로 시야각 75도이고 초당 5장을 본다. 불은 10 m, 연기는 9 m, 사람은 8 m 안의 것만 믿는다. 로봇이 있는 층의 것만 받는다. 그림 한 장을 보는 데 평균 8 ms 다.

라이다는 광선 360개를 `mj_multiRay` 로 한 번에 쏘아 둘레의 장애물까지 거리를 잰다 (15 m, 10 Hz). 걸어 다니는 사람은 사람 추적기가 맡는다. 라이다 자리에서 7 m 안에 있고 시선이 벽에 막히지 않는 사람의 자리와 속도를 10 Hz 로 낸다.

<p align="center">
  <img src="docs/assets/perception/lidar.gif" alt="8층을 위에서 본 그림. 걸어가는 Hotdog1 에서 라이다 광선 360개가 벽과 가구까지 뻗는다" width="48%">
  <img src="docs/assets/perception/people_tracker.png" alt="같은 그림의 한 순간. 반지름 7 m 원 안의 사람 세 명이 Hotdog1 과 초록 선으로 이어져 있다" width="48%"><br>
  <sub>왼쪽은 8층을 걷는 Hotdog1 의 라이다다 (실제 속도). 하늘색 선이 광선 360개이고 파란 점이 맞은 곳이다. 오른쪽은 사람 추적기의 한 순간이다. 초록 원(반지름 7 m) 안에서 가리지 않고 보인 사람 3명(3.3 m, 4.1 m, 6.9 m)이 초록 점이다.</sub>
</p>

### 드론

<p align="center">
  <img src="docs/assets/perception/drone_pipeline.png" alt="드론 앞 카메라 한 장면. 유리 너머 컬러 그림, 유리만 찍힌 세그멘테이션, 유리를 뺀 세그멘테이션, 결과" width="900"><br>
  <sub>드론 앞 카메라. 세그멘테이션은 반투명한 유리도 불투명하게 그린다. (b) 유리를 넣고 그리면 유리(초록)가 화면의 54.8% 를 덮어 창밖 연기만 보인다. (c) 유리를 빼고 그리면 안의 불, 연기, 사람이 보인다. (d) 이 한 장에서 감지 22개가 나왔다 (불 5, 연기 6, 사람 6, 창밖 연기 5).</sub>
</p>

<p align="center">
  <a href="docs/assets/perception/drone_detect.mp4"><img src="docs/assets/perception/drone_detect.gif" alt="정찰 중인 드론의 카메라 영상. 창 너머의 불, 연기, 사람과 옥상의 사람에 상자, 층, 거리가 붙어 있다" width="48%"></a>
  <img src="docs/images/drone_scan.png" alt="정찰 중인 드론 카메라의 여섯 장면" width="48%"><br>
  <sub>왼쪽은 정찰 중인 드론의 카메라다 (실제 속도, 누르면 정찰 전체 34.5초 영상). 앞 4초는 남쪽 외벽을 따라 올라가는 앞 카메라이고 뒤 3초는 옥상의 두 사람을 내려다보는 아래 카메라다. 상자에 종류, 층, 거리가 적힌다. 오른쪽은 정찰의 여섯 장면이다.</sub>
</p>

드론 카메라는 960x540 이고 30 m 안의 불과 연기, 22 m 안의 사람을 받는다. 층은 본 것의 높이로 정한다. 같은 층의 가까운 감지를 묶어 세 번 이상 보인 것만 믿고, 불이나 실내 연기가 확인된 층을 화재 층으로 보고한다.

### 평가

Hotdog 는 층마다 빈 자리 200곳(모두 2000곳)에, 드론은 외벽 앞 400곳과 옥상 위 100곳에 놓고 그림 한 장씩 본 결과를 시뮬레이터의 정답과 견줬다 (씨앗 1, 감지 5028건).

<p align="center">
  <img src="docs/assets/perception/distance_error.png" alt="감지기가 어림한 거리와 정답 거리의 산점도 여섯 칸. 윗줄 Hotdog, 아랫줄 드론, 열은 불, 연기, 사람" width="820"><br>
  <sub>가로축이 정답 거리, 세로축이 감지기가 어림한 거리다. 회색 선 위에 있으면 맞은 것이다. 윗줄이 Hotdog, 아랫줄이 드론이다.</sub>
</p>

| 기체 | 종류 | 감지 수 | 위치 오차 중앙값 | 90% | 최대 |
|---|---|---|---|---|---|
| Hotdog | 불 | 186 | 0.24 m | 0.63 m | 1.03 m |
| Hotdog | 사람 | 390 | 0.10 m | 0.18 m | 0.95 m |
| Hotdog | 연기 | 144 | 1.12 m | 2.31 m | 3.45 m |
| 드론 (앞 카메라) | 불 | 916 | 0.19 m | 0.55 m | 1.07 m |
| 드론 (앞 카메라) | 사람 | 2029 | 0.08 m | 0.14 m | 0.33 m |
| 드론 (앞 카메라) | 연기 | 1202 | 1.24 m | 2.51 m | 3.79 m |
| 드론 (아래 카메라) | 사람 | 161 | 0.09 m | 0.14 m | 0.18 m |

연기는 천장에 넓게 깔린 덩어리라 보이는 부분의 가운데가 전체의 가운데와 다르다. 연기의 위치는 알림과 지도 표시에만 쓴다.

큰불은 불꽃이 2 m 가까이 퍼져 있어 문틈으로 일부만 보이면 중심 어림이 어긋난다. 임무에서는 다가가며 여러 번 보고 다듬어서, 임무가 끝났을 때 임무 쪽이 아는 위치와 정답의 차이는 불이 평균 5~7 cm, 사람이 평균 9~14 cm 였다. 드론은 화재 시나리오 스무 가지에서 화재 층 55개를 놓치거나 잘못 짚은 적이 없다.

## 7. 핵심 기술

| 영역 | 구현 요점 | 문서 |
|---|---|---|
| **정찰 드론** | 이륙해서 남쪽 외벽을 두 열로 오르내리며 훑고 옥상 위를 지난다. 34.5초. 그 뒤 건물 앞에 떠서 지켜본다. 비행 제어는 Lee 등의 기하 제어기를 줄인 것이다 | [정찰 드론](docs/engineering/scout-drone.md) |
| **경로 계획** | 층마다 10 cm 격자. 몸통 높이의 통행 층과 카메라 높이의 시야 층을 따로 둔다. 장애물에서 30 cm 안은 못 가는 A* 뒤에 지름길로 편다 | [임무](docs/engineering/mission.md) |
| **임무 상태기계** | 수색, 둘러보기, 접근, 소화, 계단, 복귀. 불을 못 보면 자리를 바꿔 다시 보고, 물이 닿지 않으면 불이 온전히 보이는 자리로 옮긴다 | [임무](docs/engineering/mission.md) |
| **물대포** | 물 구슬의 포물선 운동과 불 맞음 판정은 C++, 벽과 가구와의 충돌은 MuJoCo 광선. 걷는 동안 몸이 흔들려도 물줄기를 세계 기준으로 붙잡는다 | [물대포와 소화](docs/engineering/water-cannon.md) |
| **Go2 두 대** | 가장 늦게 끝나는 로봇이 가장 빨리 끝나도록 층을 나눈다. 계단은 한 구간에 한 대, 마주 오면 한쪽이 층 안에서 기다린다 | [Go2 두 대](docs/engineering/multi-robot.md) |
| **사람 피하기** | 길 앞 1.6 m 안에 사람이 있으면 서고, 돌아가는 길을 찾고, 25초 넘게 막히면 다른 일부터 한다. 계단은 사람이 빠져나온 뒤에 들어선다 | [움직이는 사람](docs/engineering/moving-people.md) |
| **ROS 2 발맞춤** | 명령에 "이 명령을 만들 때 쓴 odom 의 시각" 을 적어 보낸다. 시뮬레이터는 같은 시각이 적힌 답이 올 때까지 물리를 멈춘다 | [ROS 2 구성](docs/engineering/ros2-and-hud.md) |

<table>
  <tr>
    <td width="50%" align="center"><img src="docs/images/drone.png" alt="불이 난 6층 앞을 올라가는 정찰 드론"><br><sub>불이 난 6층 앞을 올라가는 정찰 드론.</sub></td>
    <td width="50%" align="center"><a href="docs/assets/objects/team_split.mp4"><img src="docs/assets/objects/team_split.gif" alt="같은 시각에 서로 다른 층에서 불을 끄는 Hotdog1 과 Hotdog2"></a><br><sub>같은 시각에 8층의 Hotdog1 과 6층의 Hotdog2 가 각자 불을 끈다 (추적 카메라, 실제 속도).</sub></td>
  </tr>
  <tr>
    <td align="center"><img src="docs/images/people.png" alt="사람을 기다리는 Hotdog2, 계단을 내려가는 사람들, 인도와 옥상에 모인 사람들"><br><sub>사람이 지나가기를 기다리는 Hotdog2, 비상계단을 내려가는 사람들, 건물 밖과 옥상에 모인 사람들.</sub></td>
    <td align="center"><img src="docs/images/team_map.png" alt="6층과 8층에서 두 로봇이 지나간 길"><br><sub>두 대가 지나간 길. 6층은 Hotdog2, 8층은 Hotdog1 이 맡았다.</sub></td>
  </tr>
</table>

두 대가 층을 나눠 맡으면 한 대가 다 할 때보다 로봇 임무 시간이 23~30% 준다. 절반이 되지 않는 것은 층이 세 개면 한 대가 두 층을 맡아야 하고, 가장 높은 층까지 계단을 오르내리는 시간은 그대로이기 때문이다.

## 8. 관제 화면 (Web HUD)

<p align="center">
  <img src="docs/assets/hud/annotated_overview.png" alt="관제 화면에 번호를 붙인 그림" width="900"><br>
  <sub>Hotdog1 을 고른 관제 화면. 번호의 뜻은 표에 있다.</sub>
</p>

`scripts/ros_up.sh` 로 띄우고 브라우저에서 `http://127.0.0.1:8080` 을 연다. 화면이 보여 주는 것은 노드들이 안다고 믿는 것이다. 불의 세기(HP)와 맨 아래의 정답 줄만 시뮬레이터가 알려 주는 값이다.

빨간 동그라미는 누르는 것이고 파란 상자는 읽기만 하는 것이다.

| 번호 | 이름 | 누르면 일어나는 일, 보여 주는 것 |
|---|---|---|
| 1 | **보는 대상 단추** | 드론, Hotdog1, Hotdog2 가운데 하나를 고른다. 지도, 카메라, 센서, 상태 줄이 그 대상의 것으로 바뀐다. 단추마다 그 대상의 상태와 있는 층이 적혀 있다 |
| 2 | 상태 줄 | 고른 대상의 상태(수색, 접근, 소화, 계단 등), 층, 모의 시간, 걸은 거리(드론은 고도), 배속 |
| 3 | 연결 표시 | 시뮬레이터와 노드(임무 노드 둘, 정찰 노드)가 떠 있으면 켜진다 |
| 4 | **고른 대상 단추** | 고른 대상만 움직인다. 드론이면 "정찰 개시", 로봇이면 "출동" 이고, 출발한 뒤에는 "일시정지" 와 "계속" 으로 바뀐다 |
| 5 | **임무 개시 단추** | 드론 정찰, 층 나누기, 로봇 출동을 한 번에 시작한다. 시작한 뒤에는 "모두 일시정지" 와 "모두 계속" 으로 바뀐다 |
| 6 | **층 탭** | 지도를 그 층으로 바꾼다. 불을 찾은 층에는 점이 붙는다 |
| 7 | **지도 체크박스** | 따라가기(고른 대상이 있는 층을 지도가 따라간다), 라이다(라이다 점), 드론이 본 것(밖에서 본 불 · 연기 · 사람)을 켜고 끈다 |
| 8 | 지도 | 벽과 가구, 살필 곳, 로봇마다의 지나온 길과 갈 길, 카메라 시야, 물줄기, 찾은 불(타는 중, 꺼짐, 포기) · 사람 · 연기 |
| 9 | 범례 | 지도 기호의 뜻 |
| 10 | 센서 타일 | 로봇은 속도, 회전, 기울기, 라이다로 잰 가장 가까운 장애물, 물대포 각도와 물 on/off, 이 층의 살필 곳 진행. 드론은 속도, 오르내림, 고도, 본 것의 수, 화재 층, 정찰 진행 |
| 11 | **카메라 탭** | 로봇은 Body 와 추적, 드론은 앞과 아래 카메라를 고른다 |
| 12 | **감지 상자 체크박스** | 영상 위의 감지 상자와 거리를 켜고 끈다 |
| 13 | 카메라 영상 | 고른 카메라의 영상. Body 카메라와 드론 앞 카메라에는 감지 상자와 거리(m)가 겹쳐진다 |
| 14 | 본 것 표시 | 지금 카메라에 잡힌 불 · 연기 · 사람과 거리 |
| 15 | **알림 목록** | 불 발견, 소화 시작, 불 꺼짐, 사람 발견, 층 도착 같은 사건이 새 것부터 쌓인다. 한 줄을 누르면 지도가 그 층으로 가서 그 자리를 표시한다 |
| 16 | **고른 대상만** | 알림을 고른 대상의 것만 남긴다. 옆의 숫자는 알림 건수 |
| 17 | 화재 현황 숫자 | 찾은 불, 끈 불, 찾은 사람, 연기의 수 |
| 18 | 끄는 불 | 고른 로봇이 다가가거나 끄는 불의 번호, 층, 거리, 세기(HP) 막대 |
| 19 | 층 배정 | 어느 로봇이 어느 층을 맡았는지 |
| 20 | **층별 현황** | 층마다 로봇이 안에서 찾은 것(점)과 드론이 밖에서 본 것(숫자). 한 줄을 누르면 지도가 그 층으로 바뀐다 |
| 21 | 정답 줄 | 시뮬레이터가 아는 불과 사람의 수, 대피 현황 |

<p align="center">
  <a href="docs/assets/hud/hud_tour.mp4"><img src="docs/assets/hud/hud_tour.gif" alt="HUD 의 단추를 차례로 누르는 영상. 누를 자리에 빨간 테두리가 먼저 보이고 아래 띠에 설명이 뜬다" width="820"></a><br>
  <sub>단추를 차례로 누르는 둘러보기 (6배속). 임무 개시, 카메라 탭, 대상 단추, 층 탭, 따라가기, 일시정지와 계속을 누른다. 누를 자리의 빨간 테두리와 아래의 설명 띠는 영상에 덧붙인 것이다. 그림을 누르면 실제 속도 84초 영상이 열린다.</sub>
</p>

<p align="center">
  <img src="docs/assets/hud/button_states.png" alt="맨 윗줄을 세 시점에 잘라 쌓은 그림. 시작 전에는 정찰 개시와 임무 개시, 진행 중에는 일시정지와 모두 일시정지, 끝난 뒤에는 임무 끝 두 개가 보인다" width="820"><br>
  <sub>4번과 5번 단추의 글자는 상태에 따라 바뀐다. 위부터 시작 전, 진행 중, 임무가 끝난 뒤다.</sub>
</p>

<table>
  <tr>
    <td width="50%" align="center"><img src="docs/assets/hud/alert_clicked.png" alt="알림 한 줄을 누른 화면. 지도가 8층으로 바뀌고 그 자리에 흰 원이 그려져 있다"><br><sub><b>15, 16.</b> "고른 대상만" 으로 드론의 알림만 남기고 "8층 불 보임" 줄을 누른 화면. 지도가 8층으로 바뀌고 그 자리에 흰 원이 3초 동안 퍼진다. 누른 줄의 빨간 테두리는 그림에 덧그린 것이다.</sub></td>
    <td width="50%" align="center"><img src="docs/assets/hud/fight_hotdog1.png" alt="Hotdog1 이 큰불에 물을 쏘는 화면. 오른쪽에 끄는 불 칸이 나타나 있다"><br><sub><b>18.</b> Hotdog1 이 8층 로비의 큰불을 끄는 동안에는 오른쪽에 불의 번호, 거리(2.4 m), 세기 막대가 나타난다. 지도에는 겨눈 불을 두른 흰 점선 원과 물줄기 선이 보인다.</sub></td>
  </tr>
</table>

`autostart:=false` 로 띄우면 모두 기다리는 상태로 시작한다. 드론만 "정찰 개시" 로 먼저 보내 화재 층을 본 뒤 로봇을 한 대씩 "출동" 시킬 수도 있고, "임무 개시" 로 한 번에 시작할 수도 있다.

<p align="center">
  <img src="docs/assets/hud/annotated_drone.png" alt="드론을 고른 관제 화면" width="900"><br>
  <sub>드론을 고르면 상태 줄, 센서 타일, 카메라 탭이 드론의 것으로 바뀐다.</sub>
</p>

단추와 상호작용을 하나씩 짚은 그림, 단추의 글자가 상태에 따라 바뀌는 순서, 화면 녹화 방법은 [Web HUD](docs/engineering/web-hud.md)에 있다.

## 9. 주요 설계 결정

| 결정 | 버린 대안 | 근거와 대가 |
|---|---|---|
| 판단은 **C++ 라이브러리 하나**에 두고 파이썬과 ROS 2 가 같이 쓴다 | 파이썬 임무 코드와 ROS 노드를 따로 작성 | 가짜 로봇으로 단위 시험을 돌리고, 한 프로세스 실행과 ROS 2 실행의 결과를 줄 단위로 견줄 수 있다. C ABI 를 손으로 맞춰야 한다 |
| 감지기는 **세그멘테이션**으로 만든다 | 시뮬레이션 그림으로 YOLO 학습 | 헛것을 보는 일이 없어 임무와 협조 규칙을 감지 오류와 떼어 검증했다. 실제 카메라의 잡음과 오검출은 들어 있지 않다 |
| 물은 **구슬 하나하나**를 날린다 | 겨누기만 하면 HP 를 깎는 규칙 | 벽이나 문설주에 막히면 불이 안 꺼진다는 것을 물리가 판정한다. 그 덕에 문설주 뒤의 불 문제가 드러났다 |
| 정책 추론은 **numpy** 로 한다 | 건물 장면에서 PyTorch 사용 | 건물 장면의 의존성이 mujoco, numpy, pillow 셋이다. 학습 쪽과 관측이 같은지 `--check` 로 따로 확인해야 한다 |
| 학습 환경을 **직접 쓴다** | MuJoCo Playground 의 환경 사용 | Playground 에 맞는 사족보행 환경이 없었다. 지형, 난이도 조절, 보상을 건물 계단에 맞출 수 있었다 |
| 계단은 **구간을 차지하고** 들어선다 | 서로 보고 피하기 | 폭 1.3 m 계단 중간에서 마주 서면 어느 쪽도 물러날 수 없다. 뒤따르는 로봇은 1층에서 31~41초를 기다린다 |
| ROS 2 는 **시뮬레이터가 답을 기다린다** | 실시간 비동기 | 실제 속도로 돌리든 가장 빠르게 돌리든 같은 odom 에 같은 답을 받는다. 실제 로봇에는 없는 장치다 |
| Nav2 와 SLAM 을 **쓰지 않는다** | 세미나에서 배운 Nav2 스택 | 층을 오르내리는 임무와 계단 차지 규칙을 한 상태기계 안에 두려고 직접 썼다. 지도는 건물 도면에서 뽑고 위치는 시뮬레이터 값이다 |
| 사람은 **mocap body** 로 움직인다 | 물리로 걷는 사람 | 수십 명을 싸게 움직인다. 로봇에게 밀리지 않는 벽이 되므로 닿지 않게 하는 일은 규칙이 맡는다 |

## 10. 문제 해결 사례

| 증상 | 근본 원인 | 조치와 결과 | 문서 |
|---|---|---|---|
| 건물 계단에서 드물게 **선 채로 굳음** (계단 구간 1576개에서 165번) | 발밑 높이 스캔이 계단 가운데 벽을 "1 m 깊이의 도랑" 으로 읽었다. 느린 명령에서는 서 있어도 보상이 거의 같았다 | 벽에 가린 점을 채우고, 계단 경로를 선을 따라가게 바꾸고, 진행 보상을 더해 이어 학습. 1728개에서 0번 | [보행](docs/engineering/locomotion-rl.md#계단에서-굳던-버그) |
| 3750번을 갱신해도 **15 cm 계단 오르기 1%** | 정책이 몸통 속도를 못 봐서 걸려 멈춘 것과 걷는 것을 구별하지 못했다 | 관측에 몸통 속도를 넣자 1000번 갱신 만에 36% 가 됐다. 기본 자세를 높이고, 머리가 단에 닿는 것을 넘어짐에서 벌점으로 바꾸고, 난이도 조절을 고쳤다. 지금 정책은 96% | [보행](docs/engineering/locomotion-rl.md#계단을-오르게-되기까지-바꾼-것) |
| 실제 속도로 돌린 네 번 가운데 세 번, 큰불 하나를 **45초 쏘다 포기** | 복도에서 문설주 너머로 불의 한쪽 끝만 보고 서서 물이 문설주에 맞았다 | 18초 넘게 쏴도 불이 그대로면 불이 온전히 보이는 자리로 옮긴다. 옮긴 뒤 12초 만에 껐다 | [임무](docs/engineering/mission.md#상태기계) |
| 큰불 하나를 **둘로 세고** 한쪽은 포기로 남음 | 문틈으로 양쪽 끝을 번갈아 보면 중심 어림이 불 크기만큼 어긋난다 | 다가가서 두 어림이 가까워지면 하나로 합친다 | [임무](docs/engineering/mission.md#상태기계) |
| 방 안의 불 하나를 **포기** | 방에 들어가 선 사람과 문간의 로봇이 서로 길을 막았다 | 25초 뒤 그 불을 미뤄 두고 다른 곳부터 본 뒤 다시 간다. 네 시나리오 모두 성공 | [움직이는 사람](docs/engineering/moving-people.md) |
| 물탱크와 라이다의 **무게가 물리에 반영되지 않음** | Go2 몸통에 `<inertial>` 이 적혀 있어 도형에 준 질량을 MuJoCo 가 세지 않았다 | 무게를 몸통 관성에 직접 합치고 이어 학습했다 | [보행](docs/engineering/locomotion-rl.md) |
| 드론의 세그멘테이션에 **유리벽만 찍힘** | 세그멘테이션은 반투명한 것도 불투명하게 그린다 | 유리 외벽 도형을 빼고 그린다 | [인식](docs/engineering/perception.md#드론-카메라) |

계단에서 굳는 버그는 한두 번 올라 보는 것으로는 드러나지 않았다. 출발 자리, 방향, 속도를 조금씩 바꿔 가며 1층에서 10층까지를 수십 번 오르내리는 반복 시험(`scripts/stair_soak.py`)을 만들고서야 재현됐다. 문설주 뒤의 불은 가장 빠르게 돌린 시험에서는 나오지 않았고, HUD 를 띄워 실제 속도로 돌리다가 찾았다.

## 11. 검증 결과

| 항목 | 결과 | 근거 |
|---|---|---|
| 전체 임무, 카메라 감지 (씨앗 1 · 2 · 4 · 5) | 네 번 모두 성공. 불 17 · 26 · 23 · 25곳 모두 끔, 화재 층의 사람 5 · 8 · 9 · 9명 모두 발견 | [검증](docs/engineering/verification.md) |
| 로봇 임무 시간 (같은 네 시나리오) | 677 · 860 · 995 · 1011초. 사람과 닿은 횟수 0, 가장 가까웠던 거리 0.72~0.80 m | [움직이는 사람](docs/engineering/moving-people.md#결과) |
| 드론 정찰 (시나리오 스무 가지) | 화재 층 55개 가운데 놓친 층 0, 잘못 짚은 층 0. 정찰 34.5초 | [정찰 드론](docs/engineering/scout-drone.md#결과) |
| 두 대와 한 대 | 로봇 임무 시간 23~30% 단축 | [Go2 두 대](docs/engineering/multi-robot.md#결과) |
| 소화 | 쏘기 시작해서 꺼질 때까지 구슬의 94~95% 가 맞음. 계단참의 불 15곳 모두 끔 | [물대포와 소화](docs/engineering/water-cannon.md#결과) |
| 건물 계단 | 1층에서 옥상까지 196초, 반복 시험 1728구간에서 넘어짐과 굳음 0 | [보행](docs/engineering/locomotion-rl.md#결과) |
| ROS 2, 정답 감지기 | 두 번 돌린 사건 기록 217줄이 한 줄도 다르지 않음. 제어 틱 103,056번 가운데 놓친 틱 0 | [ROS 2 구성](docs/engineering/ros2-and-hud.md#결과) |
| ROS 2, HUD 명령으로 하나씩 개시 | 34개 항목 통과 | [ROS 2 구성](docs/engineering/ros2-and-hud.md#결과) |
| C++ 단위 시험 | 13묶음 모두 통과 (지도, 경로, 임무, 두 대의 계단 나누기 160번, 사람 피하기, 물 구슬, 정찰) | [검증](docs/engineering/verification.md) |
| CI | 없음. 시험은 노트북에서 손으로 돌렸다 | [15장](#15-한계와-다음-단계) |

숫자는 모두 시뮬레이션에서, 노트북 한 대에서 잰 것이다. 시나리오마다 한 번씩 돌린 결과가 많다.

## 12. 빠른 시작

Ubuntu 24.04, Python 3.12 기준이다. 옵션 전체와 키 조작은 [시작하기](docs/engineering/getting-started.md)에 있다.

```bash
# 설치
uv venv .venv --python 3.12 && uv pip install --python .venv/bin/python -r requirements.txt
./scripts/fetch_go2.sh                      # Go2 와 Skydio X2 모델 (MuJoCo Menagerie)

# 뷰어: 드론 정찰부터 임무 전체를 추적 카메라로 본다
.venv/bin/python scripts/view.py --seed 1 --mission --view chase

# 창 없이 임무를 끝까지 돌리고 결과를 정답과 견준다
.venv/bin/python scripts/mission.py --seed 1

# ROS 2 Jazzy 노드들과 Web HUD (http://127.0.0.1:8080)
scripts/ros_up.sh seed:=1 autostart:=false
```

임무에는 C++ 라이브러리가 필요하다. 처음 실행할 때 `build/cpp/` 에 저절로 빌드되며 cmake 와 g++ 이 있어야 한다. 보행 정책을 다시 학습하려면 GPU 와 별도 가상환경(약 6 GB)이 필요하다 ([보행 강화학습](docs/engineering/locomotion-rl.md#학습-방법)).

## 13. 리포지토리 구조

```
Hotdog_Mujoco/
├── hotdog/
│   ├── world/        건물, 소품, 화재 시나리오, 움직이는 사람, 재질과 텍스처
│   ├── robot/        Go2 + 물대포, Skydio X2 + 카메라와 비행 제어기
│   ├── rl/           보행 학습 환경 (MuJoCo Warp), 높이맵 지형
│   ├── control/      학습한 정책 실행기, 계단 경로
│   ├── perception/   카메라 감지기, 드론 감지기, 사람 추적기, 정답 감지기
│   ├── sensors/      라이다, IMU, 추적 카메라
│   ├── nav/          MuJoCo 모델에서 층별 격자 지도 만들기
│   ├── mission/      C++ 라이브러리 바인딩, 임무 실행기, 팀, 드론 실행기, 물대포
│   ├── ros/          시뮬레이터 노드와 ROS 2 연결부
│   ├── scene.py      장면 합치기
│   └── render.py     Filament 렌더러, 세그멘테이션 렌더러
├── cpp/              hotdog_core: 지도, 경로, 임무 상태기계, 물 구슬, 정찰. 단위 시험
├── ros2/             hotdog_msgs, hotdog_mission (C++ 노드), hotdog_hud (웹 HUD)
├── policies/         학습한 보행 정책 walk.npz
├── scripts/          뷰어, 학습과 평가, 임무, 시험, ROS 2 실행, 영상 도구
└── docs/
    ├── engineering/  주제별 기술 문서
    ├── images/       장면 그림
    └── assets/       이 README 의 영상과 그림
```

파일 단위 설명은 [저장소 구조](docs/engineering/repository-layout.md)에 있다.

## 14. 문서 지도

상세 내용은 [`docs/engineering/`](docs/engineering/README.md) 에 주제별로 나누어 두었다.

| 분류 | 문서 |
|---|---|
| 시작 | [시작하기](docs/engineering/getting-started.md) · [저장소 구조](docs/engineering/repository-layout.md) · [개발 이력과 세미나에서 가져온 것](docs/engineering/development-history.md) |
| 세계 | [맵과 오브젝트](docs/engineering/world-and-objects.md) |
| 로봇의 기능 | [보행 강화학습](docs/engineering/locomotion-rl.md) · [객체 탐지와 거리 측정](docs/engineering/perception.md) · [수색 · 진압 임무](docs/engineering/mission.md) · [물대포와 소화](docs/engineering/water-cannon.md) |
| 팀 | [정찰 드론](docs/engineering/scout-drone.md) · [Go2 두 대](docs/engineering/multi-robot.md) · [움직이는 사람](docs/engineering/moving-people.md) |
| 운영 | [ROS 2 구성](docs/engineering/ros2-and-hud.md) · [Web HUD](docs/engineering/web-hud.md) |
| 검증 | [검증](docs/engineering/verification.md) · [한계](docs/engineering/limitations.md) |

## 15. 한계와 다음 단계

| 구분 | 내용 |
|---|---|
| 불, 연기, 물 | MuJoCo 가 계산하지 않아 도형과 규칙(HP)으로 흉내 낸다. 불은 번지지 않고 물은 고이지 않는다 |
| 인식 | 세그멘테이션과 정확한 깊이를 쓴다. 그림에서 배운 감지기가 아니라서 실제 카메라의 잡음과 오검출이 없다 |
| 위치와 지도 | 로봇과 드론의 위치는 시뮬레이터 값이다. 지도는 건물 도면에서 뽑고 라이다로 만들지 않는다 |
| 보행 정책 | 몸통 속도와 발밑 높이를 시뮬레이터에서 바로 읽는다. 실제 로봇에 옮기려면 상태 추정기가 필요하다. 씨앗 하나로 학습했다 |
| 사람 | 물리로 걷지 않고, 로봇을 보고 얌전히 비킨다. 사람 추적기는 정답 자리를 내는 대역이다 |
| 드론 | 남쪽 유리 외벽으로만 안을 본다. 북쪽 방에만 불이 난 층은 놓친다. 바람과 공기 저항이 없다 |
| 협조 | 두 로봇이 서로의 자리를 지연 없이 주고받는다. 통신이 끊기는 경우는 다루지 않는다. 층은 출발할 때 한 번만 나눈다 |
| 검증 | 시뮬레이션에서만, 노트북 한 대에서 검증했다. CI 가 없다 |

전체 목록은 [한계](docs/engineering/limitations.md)에 있다. 다음에 해 볼 만한 것은 라이다로 지도를 만들고 위치를 추정하기, 그림에서 배운 감지기, 몸통 속도 추정기다.

Go2 모델(BSD-3-Clause)과 Skydio X2 모델(Apache-2.0)은 [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie) 것을 그대로 쓰며 저장소에 넣지 않는다.
