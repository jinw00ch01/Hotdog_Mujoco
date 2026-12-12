#!/usr/bin/env python3
"""씨앗 1 임무를 한 번 돌리며 드론 · Hotdog 카메라 그림에 감지 상자와 거리를 그려 영상으로 남긴다 (.venv 로 실행, 20분쯤).

    MUJOCO_GL=egl ../../.venv/bin/python perception_record.py | tee ../../build/readme_media/perception/record.log

임무는 scripts/mission.py --seed 1 과 같다 (드론 정찰 → 층 나누기 → Go2 두 대, 카메라 감지). 그림은 읽기만 한다.
build/readme_media/perception/ 에 남는 것:
    drone_front.mp4, drone_down.mp4   드론 앞 · 아래 카메라 (960x540, 30 fps, 감지 상자)
    hotdog1.mp4, hotdog2.mp4          Body 카메라 (800x450, 20 fps, 감지 상자)
    frames.jsonl                      영상 한 장마다의 시각, 자세, 임무 상태, 물 쏘는 중인지, 감지 목록
    lidar.npz                         Hotdog1 의 라이다 (0.1초마다 자리 · 방향 · 거리 360개) 와 보이는 사람
잘라서 README 용으로 만드는 것은 perception_cut.py 가 한다.
"""

import json
import math
import os
import sys
import time

import numpy as np
from PIL import Image

from common import WORK, Mp4, draw_seen, label

from hotdog.mission import core
from hotdog.mission.report import print_summary
from hotdog.mission.scout import ScoutRunner, print_scout_summary
from hotdog.mission.team import Team
from hotdog.mission.water import DROPS
from hotdog.perception import aerial, camera
from hotdog.render import FilamentRenderer
from hotdog.scene import make_scene

OUT = WORK / "perception"
OUT.mkdir(parents=True, exist_ok=True)
SEED, DRONE_SIZE, BODY_SIZE, DRONE_FPS, BODY_FPS = 1, (960, 540), (800, 450), 30, 20


def row(s) -> dict:
    return dict(kind=int(s.kind), name=s.name, distance=round(float(s.distance), 3), box=[int(v) for v in s.box],
                x=round(float(s.x), 3), y=round(float(s.y), 3), z=round(float(s.z), 3), size=round(float(s.size), 3),
                floor=int(s.floor), pixels=int(s.pixels), camera=s.camera, outside=bool(s.outside), upright=bool(s.upright))


scene = make_scene(classic=False, lamp_shadows=False, spawn="entrance", water_drops=DROPS, seed=SEED, robots=2)
team = Team(scene, verbose=True, detector="camera")
m, d, sc = scene.model, scene.data, scene.scenario
print(f"화재 층: {', '.join(f'{f}층' for f in sc.fire_floors)} (seed {sc.seed})  불 {len(sc.fires)}곳, 사람 {len(sc.people)}명",
      flush=True)
drone = scene.drone
views = [scene.view(i) for i in range(2)]
ren_drone = FilamentRenderer(m, *DRONE_SIZE)
ren_body = FilamentRenderer(m, *BODY_SIZE)
v_front, v_down = Mp4(OUT / "drone_front.mp4", *DRONE_SIZE, DRONE_FPS, crf=18), Mp4(OUT / "drone_down.mp4", *DRONE_SIZE, DRONE_FPS, crf=18)
v_body = [Mp4(OUT / f"hotdog{i + 1}.mp4", *BODY_SIZE, BODY_FPS, crf=18) for i in range(2)]
log = open(OUT / "frames.jsonl", "w")
body_scale, body_shift = camera.fit(*BODY_SIZE)
drone_scale = DRONE_SIZE[1] / aerial.HEIGHT
lidar = dict(t=[], pose=[], ranges=[], people=[])
state = dict(next_drone=0.0, next_body=math.inf, next_lidar=math.inf, drone_until=math.inf)
scout = ScoutRunner(scene, animator=team.animator, verbose=True)


def drone_frame():
    seen = scout.detector.last
    for cam, video, text in ((drone.front_cam, v_front, "드론 앞 카메라"), (drone.down_cam, v_down, "드론 아래 카메라")):
        im = Image.fromarray(ren_drone.render(d, cam, update=cam == drone.front_cam))
        mine = [s for s in seen if s.camera == cam]
        draw_seen(im, mine, drone_scale, 0.0, size=16, floors=True)
        label(im, f"{text} · {core.SCOUT_STATES[scout.state]} · 높이 {float(drone.pos(d)[2]):.0f} m", (12, DRONE_SIZE[1] - 12),
              size=17, anchor="ld")
        video.write(im)
    log.write(json.dumps(dict(stream="drone", t=round(d.time, 3), pos=[round(float(v), 3) for v in drone.pos(d)],
                              yaw=round(float(drone.yaw(d)), 3), state=int(scout.state),
                              seen=[row(s) for s in seen]), ensure_ascii=False) + "\n")


def body_frame():
    first = True
    for i, (v, r) in enumerate(zip(views, team.runners)):
        im = Image.fromarray(ren_body.render(d, v.robot.body_cam, update=first))
        first = False
        seen = r.detector.last if r.started and not r.finished else []
        draw_seen(im, seen, body_scale, body_shift, size=15)
        label(im, f"{v.name} Body 카메라", (12, BODY_SIZE[1] - 12), size=16, anchor="ld")
        v_body[i].write(im)
        x, y, z, yaw = r.pose()
        log.write(json.dumps(dict(stream=f"hotdog{i + 1}", t=round(d.time, 3), pose=[round(float(a), 3) for a in (x, y, z, yaw)],
                                  floor=int(r.true_floor()), state=int(r.state), spray=int(r.out.spray),
                                  waiting_person=int(r.out.waiting_person), seen=[row(s) for s in seen]),
                             ensure_ascii=False) + "\n")


def lidar_sample():
    r = team.runners[0]
    rob = views[0].robot
    ranges = rob.lidar.scan(d)[0].astype(np.float32)
    x, y, z, yaw = r.pose()
    rot = d.site_xmat[rob.lidar.site_id].reshape(3, 3)
    lidar["t"].append(d.time)
    lidar["pose"].append((*rob.lidar.origin, math.atan2(rot[1, 0], rot[0, 0]), r.true_floor()))
    lidar["ranges"].append(ranges)
    people = [(p.id, p.x, p.y) for p in (r.people.visible if r.people is not None else [])]
    lidar["people"].append(json.dumps(people))


def step():
    scout.control()
    team.control()
    scene.step()
    t = d.time
    if t + 1e-9 >= state["next_drone"] and t <= state["drone_until"]:
        state["next_drone"] += 1.0 / DRONE_FPS
        team.animator.update(t)
        drone_frame()
    if t + 1e-9 >= state["next_body"]:
        state["next_body"] += 1.0 / BODY_FPS
        team.animator.update(t)
        body_frame()
    if t + 1e-9 >= state["next_lidar"]:
        state["next_lidar"] += 0.1
        lidar_sample()


t0 = time.time()
scout.start()
while not scout.scan_done and d.time < 120.0:
    step()
state["drone_until"] = d.time + 8.0
found = scout.fire_floors()
team.set_targets(found)
print(f"수색할 층: {', '.join(f'{f}층' for f in team.targets)}", flush=True)
t_mission = d.time
state["next_body"] = state["next_lidar"] = d.time
team.start()
limit = t_mission + 900.0 * len(team.targets) + 60.0 * team.targets[-1]
while not team.finished and d.time < limit:
    step()
t_end = d.time
for v in (v_front, v_down, *v_body):
    v.close()
log.close()
np.savez_compressed(OUT / "lidar.npz", t=np.array(lidar["t"]), pose=np.array(lidar["pose"]),
                    ranges=np.array(lidar["ranges"]), people=np.array(lidar["people"]))
s = team.summary()
s["mission_time"] = float(t_end - t_mission)
s["scout"] = scout.summary()
print_scout_summary(s["scout"], scene.cfg.floors)
print_summary(s, time.time() - t0)
(OUT / "result.json").write_text(json.dumps(s, ensure_ascii=False, indent=2, default=str))
print("끝", flush=True)
sys.stdout.flush()
os._exit(0)
