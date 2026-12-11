#!/usr/bin/env python3
"""ROS 2 로 임무를 처음부터 끝까지 돌려 보는 시험 (파이썬 표준 라이브러리만 쓴다. 어느 파이썬으로 돌려도 된다).

    python3 scripts/ros_test.py                  # Go2 두 대가 1 · 2층을 나눠 맡는다 (모든 층에 불이 있는 시나리오, 정찰 없음)
    python3 scripts/ros_test.py --seed 1         # 2~3개 층에 불이 난 시나리오: 드론이 정찰하고, 두 대가 화재 층을 나눠 맡는다
    python3 scripts/ros_test.py --floors 10      # 모든 층에 불이 있는 건물의 10개 층 전체
    python3 scripts/ros_test.py --detector truth --no-camera
    python3 scripts/ros_test.py --manual-start   # HUD 의 명령으로 시작한다: 대상 하나씩 출발시킨 뒤 "임무 개시"

scripts/ros_up.sh 로 시뮬레이터 + 로봇마다 C++ 임무 노드 + 정찰 · 배정 노드 + HUD 를 띄우고, 임무가 도는 동안 HUD 의
HTTP 주소들을 확인하고 (상태, 도면, 지도, 대상마다의 카메라 그림, 대상마다의 일시정지 · 계속 명령), 임무가 끝나면
시뮬레이터가 적은 결과를 읽는다.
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


def get(url: str, timeout: float = 5.0) -> bytes:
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
    ap.add_argument("--floors", type=int, default=0, help="이 층까지 수색 (기본: 2층까지. --seed 를 주면 꼭대기까지)")
    ap.add_argument("--seed", type=int, help="2~3개 층에 무작위로 불이 난 시나리오의 씨앗 (드론이 정찰한다). 주지 않으면 "
                                             "모든 층에 불이 두세 곳씩 있는 시나리오 (정찰 없이 아래층부터 나눠 맡는다)")
    ap.add_argument("--robots", type=int, default=2, choices=[1, 2], help="Go2 의 수")
    ap.add_argument("--detector", default="camera", choices=["camera", "truth"])
    ap.add_argument("--no-camera", action="store_true", help="카메라 그림을 내보내지 않는다")
    ap.add_argument("--rate", type=float, default=0.0, help="배속 (0 이면 가장 빠르게)")
    ap.add_argument("--manual-start", action="store_true",
                    help="autostart:=false 로 띄워서, 명령을 줄 때까지 기다리는지와 대상마다의 시작 명령이 듣는지도 본다")
    ap.add_argument("--port", type=int, default=8097, help="HUD 포트")
    ap.add_argument("--domain", type=int, default=97, help="ROS_DOMAIN_ID")
    ap.add_argument("--timeout", type=float, default=0.0, help="실제 시간 한도 (초). 0 이면 층마다 6분 + 4분")
    ap.add_argument("--json", type=Path, help="시뮬레이터가 적은 결과 요약을 이 파일에 남긴다")
    ap.add_argument("--log", type=Path, help="노드들의 출력을 이 파일에 남긴다")
    args = ap.parse_args()
    if not args.floors:
        args.floors = 2 if args.seed is None else 10
    scouting = args.seed is not None
    robots = [f"hotdog{i + 1}" for i in range(args.robots)]

    tmp = Path(tempfile.mkdtemp(prefix="hotdog_ros_test_"))
    result = args.json or tmp / "result.json"
    result.unlink(missing_ok=True)
    log_path = args.log or tmp / "launch.log"
    env = dict(os.environ, ROS_DOMAIN_ID=str(args.domain))
    cmd = [str(REPO / "scripts" / "ros_up.sh"), f"top_floor:={args.floors}", f"detector:={args.detector}",
           f"rate:={args.rate}", f"camera:={'false' if args.no_camera else 'true'}", f"hud_port:={args.port}",
           f"robots:={args.robots}", "exit_when_done:=true", f"result:={result}"]
    cmd += ["scenario:=all"] if args.seed is None else ["scenario:=random", f"seed:={args.seed}"]
    if args.manual_start:
        cmd.append("autostart:=false")
    base = f"http://127.0.0.1:{args.port}"
    limit = args.timeout or 360.0 * args.floors + 240.0
    checks: list[tuple[str, bool, str]] = []

    def check(name: str, ok: bool, detail: str = ""):
        checks.append((name, bool(ok), detail))
        print(f"  [{'통과' if ok else '실패'}] {name}{'  ' + detail if detail else ''}", flush=True)

    def read() -> dict:
        return json.loads(get(base + "/api/state"))

    def command(verb: str, unit: str = "") -> int:
        return post(base + "/api/command", {"command": verb, "unit": unit} if unit else {"command": verb})

    def wait(done, seconds: float = 8.0) -> dict:
        """HUD 의 상태가 done 을 만족할 때까지 기다린다. 마지막으로 읽은 상태를 돌려준다."""
        t = time.time()
        state = read()
        while not done(state) and time.time() - t < seconds and proc.poll() is None:
            time.sleep(0.1)
            state = read()
        return state

    def started(state: dict, unit: str) -> bool:
        return bool(state["units"][unit]["status"] and state["units"][unit]["status"]["started"])

    def paused(state: dict, unit: str) -> bool:
        return bool(state["units"][unit]["status"]["paused"])

    print(f"띄우는 중: {' '.join(cmd[1:])}  (출력: {log_path})", flush=True)
    t0 = time.time()
    with open(log_path, "w") as log:
        proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, env=env, start_new_session=True)
        try:
            # 1. 노드들이 모두 보일 때까지
            state = None
            while proc.poll() is None and time.time() - t0 < 90:
                try:
                    state = read()
                    if state["sim"] and all(u["node"] and u["status"] and u["pose"] for u in state["units"].values()):
                        break
                except (OSError, ValueError, KeyError):
                    pass
                time.sleep(0.5)
            ready = bool(state and state.get("sim") and set(state["units"]) == {"drone", *robots}
                         and all(u["node"] and u["status"] and u["pose"] for u in state["units"].values()))
            check("HUD 가 드론과 로봇들, 그 노드들의 상태를 받는다", ready, f"{time.time() - t0:.0f} 초 만에")
            if ready and args.manual_start:
                # 시작 명령을 줄 때까지는 모두 제자리에서 기다려야 한다 (그동안에도 모의 시간은 간다)
                time.sleep(1.5)
                later = read()
                moved = max(math.dist([later["units"][k]["pose"][a] for a in "xyz"],
                                      [state["units"][k]["pose"][a] for a in "xyz"]) for k in state["units"])
                check("시작 명령 전에는 모두 제자리에서 기다린다",
                      not any(started(later, k) for k in later["units"]) and moved < 0.05
                      and later["plan"] is None and later["t"] > state["t"] + 0.5,
                      f"모의 시간 {later['t'] - state['t']:.1f} 초 동안 {moved * 100:.0f} cm 움직임")
                last = robots[-1]
                if scouting:
                    # 드론만 먼저: 정찰이 끝나도 로봇은 출동하지 않는다
                    command("start", "drone")
                    state = wait(lambda m: started(m, "drone"))
                    check("정찰 개시 명령 (드론만)", started(state, "drone") and not any(started(state, k) for k in robots))
                    state = wait(lambda m: m["units"]["drone"]["status"]["scan_done"], 180.0)
                    time.sleep(1.0)
                    state = read()
                    check("정찰이 끝나도 출동 명령 전에는 로봇이 기다린다",
                          state["units"]["drone"]["status"]["scan_done"] and state["plan"] is None
                          and not any(started(state, k) for k in robots),
                          "드론이 찾은 화재 층: " + ", ".join(f"{f}층" for f in state["units"]["drone"]["status"]["fire_floors"]))
                # 로봇 하나만 출동시킨다: 그때 층을 나누고, 다른 로봇은 기다린다
                command("start", last)
                state = wait(lambda m: started(m, last))
                check(f"출동 명령 ({last} 만)", started(state, last) and state["plan"] is not None
                      and not any(started(state, k) for k in robots[:-1]))
                # 나머지는 "임무 개시" 로
                command("start")
                state = wait(lambda m: all(started(m, k) for k in robots))
                check("임무 개시 명령 (나머지 모두)", all(started(state, k) for k in robots))
            elif ready:
                state = wait(lambda m: any(started(m, k) for k in robots), 180.0)
            going = ready and any(started(state, k) for k in robots)
            if going:
                # 2. HUD 의 주소들
                page = get(base + "/").decode()
                check("HUD 화면", "<title>Hotdog" in page and len(get(base + "/hud.js")) > 1000)
                building = json.loads(get(base + "/api/building"))
                floors = building.get("floors", [])
                check("건물 도면", len(floors) >= args.floors and len(floors[0]["viewpoints"]) > 0
                      and [u["key"] for u in building["units"]] == ["drone", *robots], f"{len(floors)}개 층")
                f1 = floors[0]
                req = urllib.request.Request(base + "/api/map/1.bin", headers={"Accept-Encoding": "gzip"})
                with urllib.request.urlopen(req, timeout=3.0) as r:
                    raw = r.read()
                    cells = gzip.decompress(raw) if r.headers.get("Content-Encoding") == "gzip" else raw
                check("1층 지도", len(cells) == f1["w"] * f1["h"] and 0 < sum(1 for c in cells if c) < len(cells),
                      f"{f1['w']} x {f1['h']} 칸")
                state = wait(lambda m: all(len(m["units"][k]["scan"]["pts"]) > 100 for k in robots))
                check("로봇마다 자세 · 라이다가 있다",
                      all(state["units"][k]["pose"] and len(state["units"][k]["scan"]["pts"]) > 100 for k in robots))
                plan = state["plan"] or {"floors": [], "owner": [], "scouted": False}
                # 맡은 층이 있는 로봇들은 몇 초 간격으로 차례로 출발한다: 모두 떠날 때까지 기다린다
                busy = [k for i, k in enumerate(robots) if i in plan["owner"]]
                state = wait(lambda m: all(started(m, k) for k in busy), 60.0)
                check("맡은 층이 있는 로봇이 모두 출발했다", bool(busy) and all(started(state, k) for k in busy),
                      ", ".join(busy))
                truth = state.get("truth") or {}
                want = sorted(truth.get("fire_floors", [])) if scouting else list(range(1, args.floors + 1))
                check("층을 나눠 맡았다", sorted(plan["floors"]) == want and plan["scouted"] == scouting
                      and set(plan["owner"]) <= set(range(args.robots)),
                      ", ".join(f"{f}층 → Hotdog{o + 1}" for f, o in zip(plan["floors"], plan["owner"])))
                if not args.no_camera:
                    check("보는 화면이 없는 카메라는 그리지 않는다", state["frames"] == {})
                    for name in [f"{k}/{c}" for k in robots for c in ("body", "chase")] + ["drone/front", "drone/down"]:
                        jpeg = b""
                        for _ in range(10):
                            try:
                                jpeg = get(f"{base}/snapshot/{name}.jpg")
                                break
                            except urllib.error.HTTPError:
                                time.sleep(0.5)
                        check(f"카메라 그림 ({name})", jpeg[:3] == b"\xff\xd8\xff" and len(jpeg) > 5000,
                              f"{len(jpeg) / 1024:.0f} KiB")
                # 3. 명령: 잘못된 것은 거절하고, 일시정지 · 계속은 노드까지 간다 (모두에게, 그리고 하나에게만)
                check("모르는 명령은 거절한다", command("explode") == 400)
                check("모르는 대상은 거절한다", command("pause", "hotdog9") == 400)
                check("JSON 이 아닌 요청은 거절한다", post(base + "/api/command", {"command": "pause"}, "text/plain") == 400)
                live = [k for k in robots if started(state, k)]
                command("pause")
                state = wait(lambda m: all(paused(m, k) for k in live) and paused(m, "drone"))
                check("모두 일시정지", all(paused(state, k) for k in live) and paused(state, "drone"))
                command("resume")
                state = wait(lambda m: not any(paused(m, k) for k in live) and not paused(m, "drone"))
                check("모두 계속", not any(paused(state, k) for k in live) and not paused(state, "drone"))
                if len(live) > 1:
                    command("pause", live[0])
                    state = wait(lambda m: paused(m, live[0]))
                    check(f"하나만 일시정지 ({live[0]})", paused(state, live[0]) and not paused(state, live[1])
                          and not paused(state, "drone"))
                    command("resume", live[0])
                    state = wait(lambda m: not paused(m, live[0]))
                    check(f"하나만 계속 ({live[0]})", not paused(state, live[0]))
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
        busy = [r for r in s.get("robots", []) if r["targets"]]
        check("맡은 층이 있는 로봇이 모두 마쳤다", bool(busy) and all(r["state"] == "완료" for r in busy),
              ", ".join(f"{r['name']} {'·'.join(str(f) for f in r['targets'])}층 {r['state']}" for r in busy))
        if scouting:
            scout = s.get("scout") or {}
            check("드론이 화재 층을 모두 찾았다", scout.get("scan_time") is not None and not scout.get("fire_floors_missed")
                  and not scout.get("fire_floors_false"),
                  f"정찰 {scout.get('scan_time') or 0:.0f} 초, " + ", ".join(f"{f}층" for f in scout.get("fire_floors", [])))
        check("불을 모두 껐다", s["fires_out"] == s["fires_total"], f"{s['fires_out']} / {s['fires_total']}")
        check("사람을 모두 찾았다", s["people_found"] == s["people_total"], f"{s['people_found']} / {s['people_total']}")
        check("잘못 안 것이 없다", s["fires_wrongly_believed_out"] == 0 and s["fires_extra"] == 0 and s["people_extra"] == 0)
        check("제어 틱마다 노드의 답을 받았다", s["ros_missed"] <= s["ros_ticks"] // 1000,
              f"{s['ros_ticks']}번 가운데 {s['ros_missed']}번 놓침, 기다린 시간 평균 {s['ros_wait_ms']:.2f} ms")
    else:
        check("시뮬레이터가 결과를 적었다", False, f"{result} 가 없습니다. 출력: {log_path}")
    failed = [name for name, ok, _ in checks if not ok]
    print(f"\n{len(checks) - len(failed)} / {len(checks)} 통과 (실제 {time.time() - t0:.0f} 초)" +
          (f". 실패: {', '.join(failed)}. 출력: {log_path}" if failed else ""))
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
