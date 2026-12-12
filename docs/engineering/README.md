# 문서 목록

[README](../../README.md)

README 에는 요약만 두고 긴 설명은 여기 문서로 나눴다. 그림과 영상은 `docs/assets/` 와 `docs/images/` 에 있고, 어떤 명령으로 만들었는지는 [docs/assets/MANIFEST.md](../assets/MANIFEST.md)에 적었다.

## 처음 읽는다면

| 문서 | 내용 |
|---|---|
| [설치와 실행](getting-started.md) | 설치, 뷰어, 임무 실행, ROS 2 로 실행, 데모 영상 만들기 |
| [맵과 오브젝트](world-and-objects.md) | 10층 건물, 비상계단, 옥상, 층별 용도, 로봇과 드론의 부품, 불과 연기, 사람, 소품 |
| [Web HUD](web-hud.md) | 관제 화면의 단추와 상호작용을 번호를 붙여 하나씩 설명 |
| [개발 이력](development-history.md) | 첫 시나리오, PinkLAB 세미나의 강의와 이 프로젝트의 대응, PR 별 이력 |

## 기술 노트

| 문서 | 내용 |
|---|---|
| [보행 강화학습](locomotion-rl.md) | 학습 환경, 관측과 보상, 지형 커리큘럼, 학습 중인 영상, 단 높이별 평가, 계단에서 굳던 버그 |
| [인식: 객체 탐지와 거리 측정](perception.md) | Body 카메라와 드론 카메라의 감지 순서, 거리 재는 법, 라이다, 사람 추적기, 평가 |
| [정찰 드론](scout-drone.md) | 비행 제어기, 외벽 정찰 경로, 화재 층 판정 |
| [수색 · 진압 임무](mission.md) | 격자 지도, 경로 탐색, 살필 곳, 임무 상태기계, 결과 |
| [Go2 두 대](multi-robot.md) | 층 나누기, 계단 양보, 찾은 것 합치기 |
| [움직이는 사람](moving-people.md) | 돌아다니기와 대피, 로봇의 사람 회피 규칙 |
| [물대포와 소화](water-cannon.md) | 물 구슬, 조준, 불의 HP |
| [ROS 2 와 웹 HUD](ros2-and-hud.md) | 노드 구성, 토픽, 시뮬레이터와 노드의 발맞춤, 결과 |

## 확인과 정리

| 문서 | 내용 |
|---|---|
| [검증](verification.md) | 마지막 단계에서 처음부터 다시 돌린 시험과 결과 |
| [저장소 구조](repository-layout.md) | 경로별 내용 |
| [한계](limitations.md) | 시뮬레이션이 줄여 놓은 것과 남은 문제 |
