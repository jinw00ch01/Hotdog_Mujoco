"""정찰 드론을 시뮬레이션에서 돌린다: 드론 카메라 감지 → C++ 정찰 판단부(Scout) → 비행 제어기.

MissionRunner 가 Go2 에 하는 일을 드론에 한다. 드론과 Go2 가 한 장면에서 같이 움직이므로 물리 스텝은 한 번만 밟아야
한다. 그래서 control() 은 로터 추력만 정하고, mj_step 은 부르는 쪽이 한다 (드론만 돌릴 때는 step() 을 쓴다).

    scout = ScoutRunner(scene)
    scout.start()
    while not scout.scan_done:
        scout.control()
        mission.control()           # Go2 는 그동안 서서 기다린다
        scene.step()                # mj_step 과, 움직이는 사람이 있으면 그 사람들
    floors = scout.fire_floors()    # Go2 가 갈 층
"""

from __future__ import annotations

import mujoco

from ..robot.x2 import DroneController
from ..scene import Scene
from ..world.hazards import HazardAnimator
from . import core

TICK = 0.02            # 정찰 판단부를 부르는 주기 (s)
SCAN_DT = 0.2          # 훑는 동안 그림을 보는 주기: 초당 5장
WATCH_DT = 1.0         # 정찰을 마치고 지켜보는 동안: 초당 1장


class ScoutRunner:
    def __init__(self, scene: Scene, animator: HazardAnimator | None = None, verbose: bool = True, detector=None,
                 brain=None):
        """animator: 불꽃을 움직이는 것. 임무 실행기(MissionRunner)와 같이 돌릴 때는 그쪽 것을 넘겨 같이 쓴다.

        detector: observe(data) 가 Seen 목록을 돌려주는 것. 없으면 드론 카메라 감지기(AerialDetector)다.
        brain: 정찰 판단부를 만드는 함수 (ScoutConfig 를 받는다). 없으면 같은 프로세스 안의 C++ 라이브러리(ScoutCore)다.
        ROS 2 로 돌릴 때는 hotdog/ros/bridge.py 의 RosScoutBrain 이 들어가, 같은 일을 토픽 너머의 정찰 노드에 맡긴다.
        그때는 정찰을 언제 시작할지도 정찰 노드가 정한다: start() 뒤에도 "대기" 인 동안은 이착륙장에 앉아 있는다.
        """
        if scene.drone is None:
            raise ValueError("드론이 없는 장면입니다 (make_scene(drone=True))")
        self.scene, self.verbose = scene, verbose
        cfg = scene.cfg
        self.ctl = DroneController(scene.drone)
        self.animator = animator or HazardAnimator(scene.model, scene.scenario)
        if detector is None:
            from ..perception.aerial import AerialDetector       # Filament 를 쓰므로 필요할 때만 불러온다
            detector = AerialDetector(scene)
        self.detector = detector
        config = core.default_scout_config()
        config.floors = cfg.floors
        config.floor_height = cfg.floor_height
        config.size_x, config.size_y = cfg.size_x, cfg.size_y
        self.core = (brain or core.ScoutCore)(config)
        self.out = core.ScoutOutput()
        self.events: list[core.Event] = []
        self.started = False
        self.flying = False                                      # 정찰 판단부가 날라고 했다 (그 전에는 로터를 돌리지 않는다)
        self.next_tick = self.next_detect = 0.0
        self.t_start = 0.0
        self.scan_time: float | None = None                      # 이륙해서 정찰을 마칠 때까지 걸린 모의 시간 (s)
        self.frames = 0

    # --- 상태 ---------------------------------------------------------------
    @property
    def state(self) -> int:
        return int(self.out.state)

    @property
    def scan_done(self) -> bool:
        return self.started and self.state == core.SCOUT_WATCH

    @property
    def progress(self) -> float:
        return float(self.out.progress)

    def fire_floors(self) -> list[int]:
        """불이나 실내 연기가 확인된 층들. 정찰이 끝난 뒤에는 바뀌지 않는다."""
        return self.core.fire_floors()

    # --- 진행 ---------------------------------------------------------------
    def start(self):
        d = self.scene.data
        x, y, _ = self.scene.drone.pos(d)
        self.ctl.reset(d)
        self.core.start(float(x), float(y), d.time)
        self.started = True
        self.t_start = d.time
        self.next_tick = self.next_detect = d.time
        self._drain_events()

    def _drain_events(self):
        for e in self.core.events():
            self.events.append(e)
            if e.type == core.SEV_START:
                self.t_start = e.time
            if e.type == core.SEV_SCAN_DONE and self.scan_time is None:
                self.scan_time = e.time - self.t_start
            if not self.verbose:
                continue
            if e.type == core.SEV_STATE:
                text = core.SCOUT_STATES[e.id]
            elif e.type == core.SEV_SCAN_DONE:
                floors = self.core.fire_floors()
                text = "정찰 끝: " + (", ".join(f"{f}층" for f in floors) + " 에 불" if floors else "불이 난 층을 찾지 못함")
            elif e.type == core.SEV_START:
                text = f"정찰 시작  ({e.x:5.1f}, {e.y:5.1f})"
            else:
                where = "옥상" if e.floor > self.scene.cfg.floors else f"{e.floor}층" if e.floor > 0 else "층 모름"
                text = f"{where}  {core.SCOUT_EVENTS[e.type]} #{e.id}  ({e.x:5.1f}, {e.y:5.1f})"
            print(f"[{e.time:7.1f} s] 드론  {text}", flush=True)

    def tick(self):
        """제어 틱 하나: (때가 되면) 인식 → 정찰 판단부 → 비행 제어기의 목표."""
        d = self.scene.data
        dets = None
        if d.time >= self.next_detect - 1e-9:
            self.next_detect = d.time + (WATCH_DT if self.scan_done else SCAN_DT)
            self.animator.update(d.time)
            dets = [(s.kind, s.x, s.y, s.z, s.size, s.floor, s.outside, s.track) for s in self.detector.observe(d, self.cameras())]
            self.frames += 1
        x, y, z = self.scene.drone.pos(d)
        self.out = o = self.core.step(d.time, float(x), float(y), float(z), dets)
        if o.state != core.SCOUT_IDLE:
            self.flying = True
            self.ctl.goto((o.x, o.y, o.z), o.yaw, o.speed)
        self._drain_events()

    def cameras(self):
        """지금 볼 카메라들: 앞 카메라는 늘, 아래 카메라는 옥상보다 높이 떴을 때만 (그 아래에서는 길바닥만 찍힌다)."""
        drone, cfg = self.scene.drone, self.scene.cfg
        if float(drone.pos(self.scene.data)[2]) > cfg.floors * cfg.floor_height:
            return (drone.front_cam, drone.down_cam)
        return (drone.front_cam,)

    def control(self):
        """물리 스텝 하나에 앞서 부른다 (필요하면 제어 틱도). 시작 전에는 드론이 이착륙장에 앉아 있다."""
        if not self.started:
            return
        d = self.scene.data
        if d.time >= self.next_tick - 1e-9:
            self.next_tick += TICK
            if d.time > self.next_tick:
                self.next_tick = d.time + TICK
            self.tick()
        if self.flying:
            self.ctl.step(d)

    def step(self):
        """드론만 돌릴 때: 제어하고 물리 스텝 하나."""
        self.control()
        self.scene.step()

    def close(self):
        if hasattr(self.detector, "close"):
            self.detector.close()

    # --- 결과 ---------------------------------------------------------------
    def summary(self) -> dict:
        """정찰이 보고한 것과 시나리오의 정답을 견준 결과."""
        from .runner import match

        sc, cfg = self.scene.scenario, self.scene.cfg
        sights = [s for s in self.core.sightings() if s.confirmed]
        found = self.core.fire_floors()
        truth = sorted(sc.fire_floors) if sc.fire_floors else sorted({f.floor for f in sc.fires if not f.stairs})
        inside = [s for s in sights if not s.outside]
        fires = [s for s in inside if s.kind == core.FIRE]
        smokes = [s for s in inside if s.kind == core.SMOKE]
        people = [s for s in inside if s.kind == core.PERSON]
        plumes = [s for s in sights if s.outside]
        fires_ok, fires_extra, _ = match([f for f in sc.fires if not f.stairs], fires, 2.0)
        # 추적 번호가 붙은 사람은 번호로 누구인지 안다 (걸어 다니는 사람은 본 자리가 처음 자리와 다르다)
        known = {int(s.track) for s in people if 0 < s.track <= len(sc.people)}
        loose = [s for s in people if not 0 < s.track <= len(sc.people)]
        people_ok, people_extra, _ = match([p for i, p in enumerate(sc.people) if i + 1 not in known], loose, 1.5)
        people_ok += len(known)
        plume_floors = sorted({int(s.floor) for s in plumes if s.floor > 0})
        return {
            "state": core.SCOUT_STATES[self.state], "scan_time": self.scan_time, "frames": self.frames,
            "fire_floors": [int(f) for f in found], "fire_floors_true": truth,
            "fire_floors_missed": sorted(set(truth) - set(found)),
            "fire_floors_false": sorted(set(found) - set(truth)),
            "fires_seen": len(fires), "fires_matched": fires_ok, "fires_extra": fires_extra,
            "fires_total": sum(1 for f in sc.fires if not f.stairs),
            "smokes_seen": len(smokes),
            "people_seen": len(people), "people_matched": people_ok, "people_extra": people_extra,
            "people_total": len(sc.people),
            "movers_seen": sum(1 for t in known if sc.people[t - 1].moving),
            "people_on_roof": sum(1 for s in people if s.floor > cfg.floors),
            "plumes_seen": len(plumes), "plumes_total": len(sc.plumes), "plume_floors": plume_floors,
            "floors": [{"floor": int(f.floor), "fires": int(f.fires), "smokes": int(f.smokes),
                        "people": int(f.people), "plumes": int(f.plumes)} for f in self.core.summary()],
        }


def print_scout_summary(s: dict, floors: int):
    name = lambda f: "옥상" if f > floors else f"{f}층"
    listing = lambda fs: ", ".join(name(f) for f in fs) if fs else "없음"
    took = f"{s['scan_time']:.1f} 초" if s["scan_time"] is not None else "끝나지 않음"
    print(f"\n정찰: {s['state']}  (이륙해서 정찰을 마칠 때까지 {took}, 본 그림 {s['frames']}장)")
    print(f"  화재 층: {listing(s['fire_floors'])}  (정답 {listing(s['fire_floors_true'])}, "
          f"놓친 층 {listing(s['fire_floors_missed'])}, 잘못 짚은 층 {listing(s['fire_floors_false'])})")
    print(f"  불: 밖에서 {s['fires_seen']}곳 봄 (정답 {s['fires_total']}곳 가운데 {s['fires_matched']}곳과 맞음, "
          f"헛것이나 두 번 센 것 {s['fires_extra']}), 실내 연기 {s['smokes_seen']}곳")
    print(f"  사람: 밖에서 {s['people_seen']}명 봄 (정답 {s['people_total']}명 가운데 {s['people_matched']}명과 맞음, "
          f"헛것이나 층을 잘못 안 것 {s['people_extra']}, 옥상 {s['people_on_roof']}명)")
    print(f"  창밖 연기: {s['plumes_seen']}줄기 (정답 {s['plumes_total']}줄기), 새어 나오는 층 {listing(s['plume_floors'])}")
    for f in s["floors"]:
        print(f"    {name(f['floor']):>4}  불 {f['fires']}  연기 {f['smokes']}  사람 {f['people']}  창밖 연기 {f['plumes']}")
