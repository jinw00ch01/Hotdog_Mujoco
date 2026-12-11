"""임무 결과: 요약을 글로 적고, 층마다 지도 위에 지나간 길, 살필 곳, 불, 사람을 그린다."""

from __future__ import annotations

import numpy as np
from PIL import Image, ImageDraw

from . import core

SCALE = 4                # 격자 한 칸을 그림의 몇 픽셀로 (기본값)
SOUTH = 2.6              # 건물 남쪽으로 이만큼까지만 그린다 (m)
STATE_COLOR = {core.SEARCH: (40, 110, 220), core.SCAN: (40, 110, 220), core.APPROACH: (235, 140, 20),
               core.EXTINGUISH: (220, 40, 40), core.STAIRS: (120, 60, 180), core.RETURN: (110, 110, 110),
               core.RECOVER: (0, 0, 0)}


TRACK_WIDTH = (2, 4)     # 지나간 길의 굵기: 첫 로봇은 가늘게, 둘째 로봇은 굵게


def draw_floor(runner, floor: int, scale: int = SCALE) -> Image.Image:
    """runner: MissionRunner 하나, 또는 Team (로봇마다의 길을 굵기를 달리해 같이 그린다)."""
    runners = list(getattr(runner, "runners", [runner]))
    plan = getattr(runner, "plan", None)
    # 살필 곳은 그 층을 맡은 로봇의 것을 그린다
    owner = next((r for r, mine in zip(runners, plan or []) if floor in mine), runners[0])
    runner = runners[0]
    g = runner.grids[floor]
    ny, nx = g.occ.shape
    img = np.full((ny, nx, 3), 245, dtype=np.uint8)
    img[g.occ > 0] = (150, 150, 150)
    img[(g.occ > 0) & (g.high > 0)] = (60, 60, 60)
    im = Image.fromarray(img[::-1]).resize((nx * scale, ny * scale), Image.NEAREST)
    k = scale / SCALE
    dr = ImageDraw.Draw(im)

    def px(x, y):
        return (x - g.x0) / g.res * scale, (ny - (y - g.y0) / g.res) * scale

    def dot(x, y, r, **kw):
        cx, cy = px(x, y)
        r *= k
        dr.ellipse([cx - r, cy - r, cx + r, cy + r], **kw)

    # 지나간 길 (상태마다 색)
    for k, r in enumerate(runners):
        tr = r.track
        for i in range(1, len(tr.xy)):
            if tr.floor[i] != floor or tr.floor[i - 1] != floor:
                continue
            dr.line([px(*tr.xy[i - 1]), px(*tr.xy[i])], fill=STATE_COLOR.get(tr.state[i], (40, 110, 220)),
                    width=TRACK_WIDTH[min(k, len(TRACK_WIDTH) - 1)])
    for x, y, scan, state in owner.core.viewpoints(floor):
        color = {0: (160, 160, 160), 1: (30, 160, 70), 2: (200, 0, 200)}[state]
        dot(x, y, 6, outline=color, width=2)
    sc = runner.scene.scenario
    for f in sc.fires:
        if f.floor == floor:
            burning = runner.fires.burning(f.name)
            dot(f.x, f.y, 7, fill=(230, 60, 20) if burning else None, outline=(230, 60, 20), width=2)
    for p in sc.people:
        if p.floor == floor:
            found = any(p.name in r.detector.seen for r in runners)
            dot(p.x, p.y, 6, fill=(20, 140, 230) if found else None, outline=(20, 140, 230), width=2)
    label = f"{floor}F" + (f"  {owner.scene.name}" if plan and len(runners) > 1 and floor in owner.targets else "")
    dr.text((6, 4), label, fill=(0, 0, 0))
    bottom = int(px(0.0, -SOUTH)[1])
    return im.crop((0, 0, im.width, min(bottom, im.height)))


def draw_map(runner, floors: list[int] | None = None, columns: int = 2, scale: int = SCALE) -> Image.Image:
    """층마다 지도 위에 지나간 길을 그린다.

    빨강 원: 불 (속이 빈 것은 꺼진 불), 파랑 원: 사람 (속이 찬 것은 찾은 사람), 초록 고리: 둘러본 곳.
    길의 색: 파랑 수색, 주황 불로 접근, 빨강 소화, 보라 계단으로 가는 길과 계단, 회색 복귀.
    runner 가 Team 이면 첫 로봇(Hotdog1)의 길은 가늘게, 둘째(Hotdog2)의 길은 굵게 그린다.
    """
    floors = floors or list(getattr(runner, "targets", None) or range(1, int(runner.top) + 1))
    tiles = [draw_floor(runner, f, scale) for f in floors]
    w, h = tiles[0].size
    columns = min(columns, len(tiles))
    rows = (len(tiles) + columns - 1) // columns
    out = Image.new("RGB", (columns * w + (columns - 1) * 8, rows * h + (rows - 1) * 8), (255, 255, 255))
    for i, t in enumerate(tiles):
        out.paste(t, ((i % columns) * (w + 8), (i // columns) * (h + 8)))
    return out


def print_summary(s: dict, wall: float) -> None:
    """MissionRunner.summary() 의 결과를 사람이 읽게 적는다. wall: 실제로 걸린 시간 (초)."""
    print(f"\n결과: {s['state']}  (모의 시간 {s['time']:.0f} 초 = {s['time'] / 60:.1f} 분, 실제 {wall:.0f} 초, "
          f"걸은 거리 {s['distance']:.0f} m)")
    if s.get("scout") and s["scout"].get("scan_time") is not None:
        print(f"  드론 정찰 {s['scout']['scan_time']:.0f} 초 + 로봇 임무 {s['mission_time']:.0f} 초")
    if len(s.get("robots", [])) > 1:
        for r in s["robots"]:
            if not r["targets"]:
                print(f"  {r['name']}: 맡은 층 없음")
                continue
            took = f"{r['mission_time']:.0f} 초" if r.get("mission_time") is not None else "끝내지 못함"
            print(f"  {r['name']}: {', '.join(f'{f}층' for f in r['targets'])}  {r['state']}  {took}, "
                  f"걸은 거리 {r['distance']:.0f} m, 다른 로봇을 기다린 시간 {r['waited']:.0f} 초 ({r['yields']}번)")
    print(f"  불: {s['fires_total']}곳 가운데 {s['fires_found']}곳 발견, {s['fires_out']}곳 꺼짐"
          f" (포기 {s['fires_gave_up']}, 꺼졌다고 잘못 판단 {s['fires_wrongly_believed_out']},"
          f" 헛것이나 두 번 센 것 {s['fires_extra']}, 위치 오차 평균 {s['fire_position_error']:.2f} m)")
    print(f"  사람: {s['people_total']}명 가운데 {s['people_found']}명 발견"
          f" (헛것이나 두 번 센 것 {s['people_extra']}, 위치 오차 평균 {s['person_position_error']:.2f} m)"
          + (f", 지나가는 층에서 더 본 사람 {s['people_passing']}명" if s.get("people_passing") else ""))
    print(f"  연기: {s['smokes_total']}곳 가운데 {s['smokes_found']}곳 발견 (두 번 센 것 {s['smokes_extra']})")
    c = s.get("crowd")
    if c:
        print(f"  걸어 다니는 사람 {c['movers']}명 가운데 로봇이 본 사람 {s.get('movers_seen', 0)}명. 대피하는 {c['evacuees']}명 가운데 "
              f"건물 밖 {c['outside']}명, 옥상 {c['on_roof']}명 (불이 꺼지기를 기다리는 사람 {c['waiting']}명)")
        near = ""
        if c["closest_at"] is not None:
            t, robot, person = c["closest_at"]
            near = f", 가장 가까웠던 거리 {c['closest']:.2f} m ({t:.0f} 초, {robot} 와 {person})"
        print(f"  로봇이 사람과 닿은 횟수 {c['contacts']}{near}, 사람을 기다린 시간 {s.get('waited_people', 0):.0f} 초 "
              f"({s.get('person_waits', 0)}번), 사람이 길을 막아 미뤘다가 다시 간 불 {s.get('fires_deferred', 0)}곳")
        for t, robot, person in c["contact_log"][:5]:
            print(f"    닿음: {t:.1f} 초, {robot} 와 {person}")
    print(f"  수색을 마친 층 {s['floors_done']}, 건너뛴 살필 곳 {s['viewpoints_skipped']}, 묶여서 물러난 횟수 {s['stuck']},"
          f" 계단에서 굳어 잠깐 선 횟수 {s.get('stairs_stalls', 0)}")
    hit = 100.0 * s["drops_on_fire"] / max(s["drops_fired"], 1)
    print(f"  물을 쏜 시간 {s['spray_time']:.0f} 초, 물 구슬 {s['drops_fired']}개 가운데 불에 맞은 것 "
          f"{s['drops_on_fire']}개 ({hit:.0f}%)")
    print(f"  소화를 시작해서 꺼질 때까지 중앙값 {s['douse_time_median']:.1f} 초 (최대 {s['douse_time_max']:.1f} 초), "
          f"그동안 쏜 구슬의 {100 * s['douse_hit_ratio']:.0f}% 가 맞음 (가장 낮은 불 {100 * s['douse_hit_ratio_min']:.0f}%)",
          flush=True)
    if s.get("physics_warnings"):
        print(f"  물리 경고: {s['physics_warnings']}" + ("  (물리가 튀었다: 결과를 믿을 수 없다)" if s["physics_diverged"] else ""),
              flush=True)


def succeeded(s: dict) -> bool:
    """임무를 끝까지 마쳤고, 불을 모두 껐고, 사람을 모두 찾았고, 잘못 안 것이 없고, 물리가 튀지 않았고, 사람과 닿지 않았는가."""
    return (s["state"] == core.STATES[core.DONE] and s["fires_out"] == s["fires_total"]
            and s["people_found"] == s["people_total"] and s["fires_wrongly_believed_out"] == 0
            and s["fires_extra"] == 0 and s["people_extra"] == 0 and not s.get("physics_diverged", False)
            and not (s.get("crowd") or {}).get("contacts", 0))
