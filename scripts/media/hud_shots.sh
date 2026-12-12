#!/usr/bin/env bash
# 웹 HUD 화면 그림과 요소 자리(JSON)를 docs/assets/hud/ 에 찍는다 (README 의 HUD 설명 그림 재료).
#
#   scripts/ros_up.sh seed:=1 autostart:=false      # 다른 터미널에서 먼저. 아무것도 시작하지 않은 상태여야 한다
#   scripts/media/hud_shots.sh standby              # 대기 화면 둘 (드론, Hotdog1)
#   (cd scripts/media && ../../.venv/bin/python hud_tour.py)   # 둘러보기 영상: 이때 '임무 개시'가 눌린다
#   scripts/media/hud_shots.sh scout                # (영상을 찍는 동안 다른 터미널에서) 드론이 오르는 중
#   scripts/media/hud_shots.sh mission              # 임무 중: 추적 카메라, 일시정지 둘, 알림 누르기, 소화 중 (소화를 기다린다)
#   scripts/media/hud_shots.sh done                 # 두 로봇이 모두 '완료'가 되면 찍는다 (끝까지 기다린다)
#
# 그림은 1600x900, devicePixelRatio 1. 같은 이름의 .json 에 그 순간 화면 요소들의 자리가 들어간다 (hud_capture.py --rects).
# 임무는 한 번만 흐르므로 순서를 지켜야 한다. 크롬 디버깅 포트를 나눠 써서 여러 개를 함께 기다릴 수 있다.
set -eo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
PY="$REPO/.venv/bin/python"
OUT="$REPO/docs/assets/hud"
mkdir -p "$OUT"
shot() {   # shot 이름 포트 [hud_capture.py 인자…]
  local name="$1" port="$2"
  shift 2
  "$PY" "$REPO/scripts/hud_capture.py" --debug-port "$port" --out "$OUT/$name.png" --rects "$OUT/$name.json" "$@"
}
ROBOTS="Object.values(m.units).filter(u => u.kind === 'robot')"

case "${1:-}" in
  standby)
    shot standby_drone 9333 --timeout 120
    shot standby_hotdog1 9333 --unit hotdog1 --timeout 120
    ;;
  scout)   # 드론이 '상승' 상태이고 높이가 15 m 를 넘은 순간 (앞 카메라, 감지 상자)
    shot scout_drone 9334 --timeout 300 \
      --when "m => m.units.drone.status && m.units.drone.status.state === 2 && m.units.drone.pose.z > 15"
    ;;
  mission)
    # Hotdog2 를 고르고 카메라 탭 '추적', 층 탭 '8' 을 누른 화면 ('따라가기'가 풀린다)
    shot chase_hotdog2 9336 --unit hotdog2 --wait 2 \
      --js "document.querySelector('#cams button[data-cam=\"chase\"]').click()" \
      --js "document.querySelector('#tabs button[data-floor=\"8\"]').click()"
    # Hotdog2 만 일시정지 (단추가 '계속'으로 바뀐다) → 모두 일시정지 ('모두 계속') → 모두 계속
    shot paused 9336 --unit hotdog2 --timeout 30 --js "document.getElementById('toggle').click()" \
      --when "m => m.units.hotdog2.status.paused && document.getElementById('toggle').textContent === '계속'"
    shot paused_team 9336 --unit hotdog2 --timeout 30 --js "document.getElementById('team').click()" \
      --when "m => $ROBOTS.every(u => u.status.paused) && document.getElementById('team').textContent === '모두 계속'"
    curl -s -m 3 -X POST -H 'Content-Type: application/json' -d '{"command":"resume","unit":""}' http://127.0.0.1:8080/api/command
    # 드론을 고르고 '고른 대상만'을 켠 뒤 '불 보임' 알림 한 줄을 누른 화면. 누른 줄의 빨간 테두리는 여기서 그린 것이다
    shot alert_clicked 9336 --unit drone --timeout 30 --js "document.getElementById('mine').click()" \
      --js "(() => { const li = [...document.querySelectorAll('#alerts li.ev-fire')].find((x) => !x.hidden && x.textContent.includes('불 보임')); li.style.outline = '2px solid #ff4d4f'; li.click(); })()"
    # Hotdog1 이 물을 쏘는 중이고, Body 카메라에 감지가 둘 이상, 겨눈 불의 칸이 떠 있는 순간
    shot fight_hotdog1 9335 --unit hotdog1 --timeout 900 \
      --when "m => m.units.hotdog1.status && m.units.hotdog1.status.state === 4 && m.units.hotdog1.cannon.spray && m.units.hotdog1.det && m.units.hotdog1.det.items.length >= 2 && !document.getElementById('target').hidden"
    ;;
  done)
    shot done 9337 --unit hotdog1 --wait 3 --timeout 1700 \
      --when "m => $ROBOTS.every(u => u.status && u.status.state === 7)"
    ;;
  *)
    sed -n 2,12p "${BASH_SOURCE[0]}"
    exit 1
    ;;
esac
