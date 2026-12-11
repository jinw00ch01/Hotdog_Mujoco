#!/usr/bin/env python3
"""ROS 2 로 임무를 처음부터 끝까지 돌려 보는 시험 (파이썬 표준 라이브러리만 쓴다. 어느 파이썬으로 돌려도 된다).

    python3 scripts/ros_test.py                  # 1층만, 카메라 감지, 가장 빠른 속도 (모든 층에 불이 있는 시나리오)
    python3 scripts/ros_test.py --floors 10      # 10개 층 전체
    python3 scripts/ros_test.py --seed 1         # 2~3개 층에 불이 난 시나리오: 불이 난 층만 수색하고 돌아온다
    python3 scripts/ros_test.py --detector truth --no-camera
    python3 scripts/ros_test.py --manual-start   # 임무를 HUD 의 "임무 시작" 명령으로 시작한다

scripts/ros_up.sh 로 시뮬레이터 + C++ 임무 노드 + HUD 를 띄우고, 임무가 도는 동안 HUD 의 HTTP 주소들을 확인하고
(상태, 도면, 지도, 카메라 그림, 일시정지 · 계속 명령), 임무가 끝나면 시뮬레이터가 적은 결과를 읽는다.
다른 ROS 2 프로그램과 섞이지 않게 ROS_DOMAIN_ID 를 따로 쓴다. 모두 통과하면 0, 아니면 1 로 끝난다.
"""

import argparse
import gzip
import json
import math
import os
import signal
import subprocess
import sys
import tempfile
import time
import urllib.error
import urllib.request
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]


def get(url: str, timeout: float = 3.0) -> bytes:
    with urllib.request.urlopen(url, timeout=timeout) as r:
        return r.read()


def post(url: str, body: dict, kind: str = "application/json") -> int:
    req = urllib.request.Request(url, data=json.dumps(body).encode(), headers={"Content-Type": kind})
    try:
        with urllib.request.urlopen(req, timeout=3.0) as r:
            return r.status
    except urllib.error.HTTPError as e:
        return e.code


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--floors", type=int, default=0, help="이 층까지 수색 (기본: 1층만. --seed 를 주면 꼭대기까지)")
    ap.add_argument("--seed", type=int, help="2~3개 층에 무작위로 불이 난 시나리오의 씨앗. 주지 않으면 모든 층에 불이 "
                                             "두세 곳씩 있는 시나리오 (1층만 돌려도 끌 불이 있다)")
    ap.add_argument("--detector", default="camera", choices=["camera", "truth"])
    ap.add_argument("--no-camera", action="store_true", help="카메라 그림을 내보내지 않는다")
    ap.add_argument("--rate", type=float, default=0.0, help="배속 (0 이면 가장 빠르게)")
    ap.add_argument("--manual-start", action="store_true",
                    help="autostart:=false 로 띄워서, 명령을 줄 때까지 기다리는지와 시작 명령이 듣는지도 본다")
    ap.add_argument("--port", type=int, default=8097, help="HUD 포트")
    ap.add_argument("--domain", type=int, default=97, help="ROS_DOMAIN_ID")
    ap.add_argument("--timeout", type=float, default=0.0, help="실제 시간 한도 (초). 0 이면 층마다 6분 + 2분")
    ap.add_argument("--json", type=Path, help="시뮬레이터가 적은 결과 요약을 이 파일에 남긴다")
    ap.add_argument("--log", type=Path, help="세 노드의 출력을 이 파일에 남긴다")
    args = ap.parse_args()
    if not args.floors:
        args.floors = 1 if args.seed is None else 10

    tmp = Path(tempfile.mkdtemp(prefix="hotdog_ros_test_"))
    result = args.json or tmp / "result.json"
    result.unlink(missing_ok=True)
    log_path = args.log or tmp / "launch.log"
    env = dict(os.environ, ROS_DOMAIN_ID=str(args.domain))
    cmd = [str(REPO / "scripts" / "ros_up.sh"), f"top_floor:={args.floors}", f"detector:={args.detector}",
           f"rate:={args.rate}", f"camera:={'false' if args.no_camera else 'true'}", f"hud_port:={args.port}",
           "exit_when_done:=true", f"result:={result}"]
    cmd += ["scenario:=all"] if args.seed is None else ["scenario:=random", f"seed:={args.seed}"]
    if args.manual_start:
        cmd.append("autostart:=false")
    base = f"http://127.0.0.1:{args.port}"
    limit = args.timeout or 360.0 * args.floors + 120.0
    checks: list[tuple[str, bool, str]] = []

    def check(name: str, ok: bool, detail: str = ""):
        checks.append((name, bool(ok), detail))
        print(f"  [{'통과' if ok else '실패'}] {name}{'  ' + detail if detail else ''}", flush=True)

    print(f"띄우는 중: {' '.join(cmd[1:])}  (출력: {log_path})", flush=True)
    t0 = time.time()
    with open(log_path, "w") as log:
        proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, env=env, start_new_session=True)
        try:
            # 1. 임무가 돌기 시작할 때까지
            state = None
            while proc.poll() is None and time.time() - t0 < 90:
                try:
                    state = json.loads(get(base + "/api/state"))
                    if state["sim"] and state["mission"] and state["status"] and (
                            args.manual_start or state["status"]["started"]):
                        break
                except (OSError, ValueError):
                    pass
                time.sleep(0.5)
            ready = bool(state and state.get("sim") and state.get("mission") and state.get("status"))
            check("HUD 가 시뮬레이터와 임무 노드의 상태를 받는다", ready, f"{time.time() - t0:.0f} 초 만에")
            if ready and args.manual_start:
                # 시작 명령을 줄 때까지는 서서 기다려야 한다 (그동안에도 모의 시간은 간다)
                time.sleep(1.5)
                later = json.loads(get(base + "/api/state"))
                moved = math.hypot(later["pose"]["x"] - state["pose"]["x"], later["pose"]["y"] - state["pose"]["y"])
                check("시작 명령 전에는 제자리에서 기다린다",
                      not later["status"]["started"] and moved < 0.05 and later["t"] > state["t"] + 0.5,
                      f"모의 시간 {later['t'] - state['t']:.1f} 초 동안 {moved * 100:.0f} cm 움직임")
                post(base + "/api/command", {"command": "start"})
                for _ in range(50):
                    state = json.loads(get(base + "/api/state"))
                    if state["status"]["started"]:
                        break
                    time.sleep(0.1)
                check("임무 시작 명령", state["status"]["started"])
            started = ready and state["status"]["started"]
            if started:
                # 2. HUD 의 주소들
                page = get(base + "/").decode()
                check("HUD 화면", "<title>Hotdog" in page and len(get(base + "/hud.js")) > 1000)
                building = json.loads(get(base + "/api/building"))
                floors = building.get("floors", [])
                check("건물 도면", len(floors) >= args.floors and len(floors[0]["viewpoints"]) > 0, f"{len(floors)}개 층")
                f1 = floors[0]
                req = urllib.request.Request(base + "/api/map/1.bin", headers={"Accept-Encoding": "gzip"})
                with urllib.request.urlopen(req, timeout=3.0) as r:
                    raw = r.read()
                    cells = gzip.decompress(raw) if r.headers.get("Content-Encoding") == "gzip" else raw
                check("1층 지도", len(cells) == f1["w"] * f1["h"] and 0 < sum(1 for c in cells if c) < len(cells),
                      f"{f1['w']} x {f1['h']} 칸")
                check("상태에 자세 · 라이다가 있다", state["pose"] is not None and len(state["scan"]["pts"]) > 100)
                if not args.no_camera:
                    for name in ("body", "chase"):
                        jpeg = b""
                        for _ in range(20):
                            try:
                                jpeg = get(f"{base}/snapshot/{name}.jpg")
                                break
                            except urllib.error.HTTPError:
                                time.sleep(0.5)
                        check(f"카메라 그림 ({name})", jpeg[:3] == b"\xff\xd8\xff" and len(jpeg) > 5000,
                              f"{len(jpeg) / 1024:.0f} KiB")
                # 3. 명령: 잘못된 것은 거절하고, 일시정지 · 계속은 임무 노드까지 간다
                check("모르는 명령은 거절한다", post(base + "/api/command", {"command": "explode"}) == 400)
                check("JSON 이 아닌 요청은 거절한다", post(base + "/api/command", {"command": "pause"}, "text/plain") == 400)

                def wait_paused(want: bool) -> bool:
                    for _ in range(40):
                        if json.loads(get(base + "/api/state"))["status"]["paused"] == want:
                            return True
                        time.sleep(0.1)
                    return False

                post(base + "/api/command", {"command": "pause"})
                check("일시정지", wait_paused(True))
                post(base + "/api/command", {"command": "resume"})
                check("계속", wait_paused(False))
            # 4. 임무가 끝날 때까지
            while proc.poll() is None and time.time() - t0 < limit:
                time.sleep(1.0)
            check("임무가 시간 안에 끝난다", proc.poll() is not None, f"{time.time() - t0:.0f} 초")
        finally:
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)        # 우리가 띄운 것만 내린다 (같은 프로세스 그룹)
                try:
                    proc.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)

    if result.exists():
        s = json.loads(result.read_text())
        check("임무 완료", s["state"] == "완료", f"모의 시간 {s['time']:.0f} 초")
        check("불을 모두 껐다", s["fires_out"] == s["fires_total"], f"{s['fires_out']} / {s['fires_total']}")
        check("사람을 모두 찾았다", s["people_found"] == s["people_total"], f"{s['people_found']} / {s['people_total']}")
        check("잘못 안 것이 없다", s["fires_wrongly_believed_out"] == 0 and s["fires_extra"] == 0 and s["people_extra"] == 0)
        check("제어 틱마다 임무 노드의 답을 받았다", s["ros_missed"] <= s["ros_ticks"] // 1000,
              f"{s['ros_ticks']}번 가운데 {s['ros_missed']}번 놓침, 기다린 시간 평균 {s['ros_wait_ms']:.2f} ms")
    else:
        check("시뮬레이터가 결과를 적었다", False, f"{result} 가 없습니다. 출력: {log_path}")
    failed = [name for name, ok, _ in checks if not ok]
    print(f"\n{len(checks) - len(failed)} / {len(checks)} 통과 (실제 {time.time() - t0:.0f} 초)" +
          (f". 실패: {', '.join(failed)}. 출력: {log_path}" if failed else ""))
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
