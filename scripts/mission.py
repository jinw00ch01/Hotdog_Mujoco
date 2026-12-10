#!/usr/bin/env python3
"""화재 수색 · 진압 임무를 창 없이 처음부터 끝까지 돌린다 (.venv 로 실행).

    python scripts/mission.py                    # 1층부터 10층까지 수색하고 출입구로 돌아온다
    python scripts/mission.py --floors 2         # 2층까지만
    python scripts/mission.py --no-return        # 꼭대기 층에서 끝낸다
    python scripts/mission.py --map out.png      # 층마다 지도 위에 지나간 길을 그린 그림
    python scripts/mission.py --video out.mp4    # 추적 카메라 영상, 실제 속도 (ffmpeg 필요, --video-speed 4 는 4배속)
    python scripts/mission.py --detector truth   # 카메라 그림 대신 정답 위치로 감지 (그림을 그리지 않는다)

로봇은 출입구 앞에서 시작한다. 층마다 방과 로비를 돌며 둘러보고, 불을 보면 다가가서 물대포로 끄고,
사람을 보면 위치를 알리고, 다 본 층은 계단으로 올라간다. 임무 상태기계와 경로 계획은 C++ (cpp/) 이다.
불 · 연기 · 사람은 Body 카메라 그림에서 찾는다 (hotdog/perception/camera.py).
끝나면 결과를 견줘 보고, 모든 불을 끄고 모든 사람을 찾았으면 0, 아니면 1 로 끝난다.
"""

import argparse
import json
import os
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from hotdog.mission import core
from hotdog.mission.runner import MissionRunner
from hotdog.mission.water import DROPS
from hotdog.scene import make_scene


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--floors", type=int, default=0, help="이 층까지 수색 (0 이면 꼭대기까지)")
    ap.add_argument("--no-return", action="store_true", help="다 끝난 뒤 출입구로 돌아오지 않는다")
    ap.add_argument("--speed", type=float, default=0.0, help="걷는 속도 m/s (0 이면 기본값)")
    ap.add_argument("--timeout", type=float, default=0.0, help="모의 시간 한도 (초). 0 이면 층마다 15분")
    ap.add_argument("--map", type=Path, help="지나간 길을 그린 그림 파일")
    ap.add_argument("--map-floors", type=int, nargs="*", help="그림에 넣을 층 (기본: 수색한 모든 층)")
    ap.add_argument("--map-scale", type=int, default=4, help="격자 한 칸(10 cm)을 그림의 몇 픽셀로")
    ap.add_argument("--video", type=Path, help="추적 카메라 영상 파일")
    ap.add_argument("--video-speed", type=float, default=1.0,
                    help="영상 빨리 감기 배수 (1 이면 실제 속도, 4 면 4배속이고 화면에 x4 라고 적힌다)")
    ap.add_argument("--json", type=Path, help="결과 요약을 JSON 으로 저장")
    ap.add_argument("--detector", default="camera", choices=["camera", "truth"],
                    help="camera: Body 카메라 그림에서 찾는다 (기본). truth: 정답 위치에서 가림만 따진다")
    ap.add_argument("--quiet", action="store_true")
    args = ap.parse_args()

    filament = args.video is not None or args.detector == "camera"
    scene = make_scene(classic=not filament, lamp_shadows=False, spawn="entrance", water_drops=DROPS)
    runner = MissionRunner(scene, top_floor=args.floors or None, return_home=not args.no_return,
                           walk_speed=args.speed or None, verbose=not args.quiet, detector=args.detector)
    video = None
    if args.video:
        from hotdog.render import ChaseVideo
        video = ChaseVideo(scene, args.video, speed=args.video_speed)
    d = scene.data
    limit = args.timeout or 900.0 * int(runner.core.config.top_floor)
    t0 = time.time()
    runner.start()
    while not runner.finished and d.time < limit:
        runner.step()
        if video:
            runner.animator.update(d.time)
            video.maybe_frame(d)
    wall = time.time() - t0
    if video:
        video.close()
        print(f"영상: {args.video}")
    s = runner.summary()
    runner.close()
    print(f"\n결과: {s['state']}  (모의 시간 {s['time']:.0f} 초 = {s['time'] / 60:.1f} 분, 실제 {wall:.0f} 초, "
          f"걸은 거리 {s['distance']:.0f} m)")
    print(f"  불: {s['fires_total']}곳 가운데 {s['fires_found']}곳 발견, {s['fires_out']}곳 꺼짐"
          f" (포기 {s['fires_gave_up']}, 꺼졌다고 잘못 판단 {s['fires_wrongly_believed_out']},"
          f" 헛것이나 두 번 센 것 {s['fires_extra']}, 위치 오차 평균 {s['fire_position_error']:.2f} m)")
    print(f"  사람: {s['people_total']}명 가운데 {s['people_found']}명 발견"
          f" (헛것이나 두 번 센 것 {s['people_extra']}, 위치 오차 평균 {s['person_position_error']:.2f} m)")
    print(f"  연기: {s['smokes_total']}곳 가운데 {s['smokes_found']}곳 발견 (두 번 센 것 {s['smokes_extra']})")
    print(f"  수색을 마친 층 {s['floors_done']}, 건너뛴 살필 곳 {s['viewpoints_skipped']}, 묶여서 물러난 횟수 {s['stuck']}")
    hit = 100.0 * s["drops_on_fire"] / max(s["drops_fired"], 1)
    print(f"  물을 쏜 시간 {s['spray_time']:.0f} 초, 물 구슬 {s['drops_fired']}개 가운데 불에 맞은 것 "
          f"{s['drops_on_fire']}개 ({hit:.0f}%)")
    print(f"  소화를 시작해서 꺼질 때까지 중앙값 {s['douse_time_median']:.1f} 초 (최대 {s['douse_time_max']:.1f} 초), "
          f"그동안 쏜 구슬의 {100 * s['douse_hit_ratio']:.0f}% 가 맞음 (가장 낮은 불 {100 * s['douse_hit_ratio_min']:.0f}%)")
    if args.map:
        from hotdog.mission.report import draw_map
        draw_map(runner, args.map_floors or None, scale=args.map_scale).save(args.map)
        print(f"지도: {args.map}")
    if args.json:
        args.json.write_text(json.dumps(s, ensure_ascii=False, indent=2))
    ok = (s["state"] == core.STATES[core.DONE] and s["fires_out"] == s["fires_total"]
          and s["people_found"] == s["people_total"] and s["fires_wrongly_believed_out"] == 0
          and s["fires_extra"] == 0 and s["people_extra"] == 0)
    print("성공" if ok else "실패", flush=True)
    sys.stdout.flush()
    os._exit(0 if ok else 1)


if __name__ == "__main__":
    main()
