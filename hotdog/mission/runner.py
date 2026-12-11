"""임무 실행기: 시뮬레이션(MuJoCo, 파이썬)과 임무 상태기계(C++)를 잇는다.

매 제어 틱(50 Hz)마다 로봇의 자세와 인식 결과를 C++ Mission 에 넣고, 나온 속도 명령을 보행 정책에,
물대포 명령을 포신 관절에 준다. 물을 쏘라고 하면 물 구슬 시뮬레이션(water.py)이 노즐에서 구슬을 낸다.
창 없는 실행(scripts/mission.py)과 뷰어(scripts/view.py)가 같이 쓴다.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import mujoco
import numpy as np

from ..control.route import stair_points
from ..control.walk import WalkController
from ..nav.gridmap import FloorGrid, build_grids
from ..perception.people import PeopleTracker
from ..perception.truth import TruthDetector
from ..scene import ROBOT_NAMES, Scene, home_spawn
from ..world.firefield import FireField
from ..world.hazards import HazardAnimator
from . import core
from .viewpoints import floor_viewpoints
from .water import WATER_SPEED, WaterJet

TICK = 0.02              # 임무 상태기계와 보행 정책의 주기 (s)
DETECT_DT = 0.2          # 인식 주기 (s)
TRACK_DT = 0.25          # 지나간 길을 적어 두는 주기 (s)
PEOPLE_DT = 0.1          # 둘레의 사람을 보는 주기 (s)
# 계단 한 구간은 사람과 같이 쓰지 않는다 (좁아서 비켜 갈 수 없다). 로봇이 계단 앞에 오면 사람은 그 계단에 새로 들어서지
# 않으므로 (world/crowd.py), 이미 들어선 사람이 다 빠져나올 시간만큼 계단 앞 어귀에서 머문다. 사람이 한 구간을
# 내려오는 데 7.7초 (7.7 m, 1.0 m/s), 올라오는 데 13.6초 (11.6 m, 0.85 m/s) 걸린다.
STAIR_HOLD_UP = 9.5      # 올라가려는 로봇이 머무는 시간 (s): 그 구간을 내려오는 사람을 기다린다
STAIR_HOLD_DOWN = 15.5   # 내려가려는 로봇이 머무는 시간 (s): 그 구간을 올라오는 사람을 기다린다


def yaw_of(quat) -> float:
    w, x, y, z = quat
    return float(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


@dataclass
class Track:
    """지나간 길 (그림과 통계용)."""
    t: list = field(default_factory=list)
    xy: list = field(default_factory=list)
    floor: list = field(default_factory=list)
    state: list = field(default_factory=list)


class MissionRunner:
    def __init__(self, scene: Scene, controller: WalkController | None = None,
                 animator: HazardAnimator | None = None, top_floor: int | None = None, return_home: bool = True,
                 walk_speed: float | None = None, verbose: bool = True, detector: str = "camera",
                 fires: FireField | None = None, water: WaterJet | None = None, brain=None,
                 targets: list[int] | None = None):
        """detector: "camera" 는 Body 카메라 그림으로 찾고, "truth" 는 그림 없이 정답 위치에서 가림만 따진다.

        targets: 수색할 층들. None 이면 시나리오의 화재 층(드론이 알려 줄 층), 시나리오에 화재 층이 따로 없으면
        top_floor 까지의 모든 층. 나머지 층은 계단만 지나간다.

        로봇이 여러 대인 장면에서는 scene.view(i) 를 넘기면 그 로봇의 임무가 된다 (보통은 team.py 의 Team 이 만든다).
        그 로봇의 번호(scene.index)가 임무의 번호가 되고, 출입구 앞 제자리(home_spawn)로 돌아온다.

        fires, water: 불의 상태와 물대포를 밖에서 만들어 넘길 수 있다 (뷰어가 임무 밖에서도 물을 쏘므로 같이 쓴다).
        brain: 임무 상태기계를 만드는 함수 (Config 를 받는다). 없으면 같은 프로세스 안의 C++ 라이브러리(MissionCore)다.
        ROS 2 로 돌릴 때는 hotdog/ros/bridge.py 의 RosBrain 이 들어가, 같은 일을 토픽 너머의 임무 노드에 맡긴다.
        """
        self.scene, self.verbose = scene, verbose
        m, d, cfg = scene.model, scene.data, scene.cfg
        self.ctl = controller or WalkController(scene.robot)
        self.animator = animator or HazardAnimator(m, scene.scenario)
        self.fires = fires or FireField(scene.scenario, self.animator)
        if scene.crowd is not None:      # 대피하는 사람은 계단참의 불이 꺼졌는지 보고 길을 정한다
            scene.crowd.burning = self.fires.burning
        if detector == "camera":
            from ..perception.camera import CameraDetector      # Filament 를 쓰므로 필요할 때만 불러온다
            self.detector = CameraDetector(scene)
        elif detector == "truth":
            self.detector = TruthDetector(scene, self.fires)
        else:
            raise ValueError(f"모르는 감지기: {detector}")
        self.water = water or WaterJet(scene, self.fires, WATER_SPEED, seed=1 + scene.index)
        self.base = m.body(scene.robot.base_body).id
        self.team = None                 # Team 이 넣어 준다: 다른 로봇의 자리를 받고, 끈 불을 알린다
        self.tag = ""                    # 로그 줄 앞에 붙는 로봇 이름 (팀일 때만)

        config = core.default_config()
        config.floors = cfg.floors
        config.top_floor = min(top_floor or cfg.floors, cfg.floors)
        config.return_home = int(return_home)
        config.id = scene.index
        config.water_speed = WATER_SPEED
        if walk_speed:
            config.walk_speed = walk_speed
        # 걸어 다니는 사람이 있으면 둘레의 사람을 따라가며 보고, 계단에 들어서기 전에 계단 앞 어귀에서 머문다
        self.people = PeopleTracker(scene) if scene.crowd is not None else None
        if self.people is not None:
            config.stair_hold_up, config.stair_hold_down = STAIR_HOLD_UP, STAIR_HOLD_DOWN
        self.core = (brain or core.MissionCore)(config)
        mujoco.mj_forward(m, d)
        self.grids: dict[int, FloorGrid] = build_grids(m, d, cfg)
        for floor, g in self.grids.items():
            self.core.set_floor_map(floor, g.occ, g.high, g.res, g.x0, g.y0)
            self.core.set_viewpoints(floor, floor_viewpoints(cfg, floor))
        p = stair_points(cfg)
        self.core.set_stairs(p["a_foot"], p["a_top"], p["b_top"], p["b_foot"])
        self.core.set_stair_zone(cfg.stair_x0, cfg.stair_y0, cfg.size_x, cfg.stair_y0 + cfg.stair_w)
        self.top = int(config.top_floor)
        self.started = False
        self.targets: list[int] = []
        self.set_targets(scene.scenario.fire_floors if targets is None else targets)
        home = home_spawn(cfg, scene.index)
        self.core.set_home(home.x, home.y)

        self.out = core.Output()
        self.events: list[core.Event] = []
        self.track = Track()
        self.next_tick = self.next_detect = self.next_track = self.next_people = 0.0
        self.pan = self.tilt = 0.0
        self.waited = 0.0                                    # 다른 로봇을 기다린 시간 (s)
        self.waited_people = 0.0                             # 사람이 지나가기를 기다린 시간 (s)
        self.end_time: float | None = None                   # 임무를 마친 때
        self.douse_log: list[tuple[float, int, int]] = []    # 끈 불마다 (걸린 시간, 그동안 쏜 구슬, 맞은 구슬)
        self._douse0 = None                                  # 소화를 시작한 때의 (시각, 쏜 구슬, 맞은 구슬)

    # --- 상태 ---------------------------------------------------------------
    @property
    def state(self) -> int:
        return int(self.out.state)

    @property
    def floor(self) -> int:
        return int(self.out.floor)

    @property
    def finished(self) -> bool:
        return self.started and self.state in (core.DONE, core.FAILED)

    def pose(self):
        r, d = self.scene.robot, self.scene.data
        pos = d.qpos[r.base_qadr:r.base_qadr + 3]
        return float(pos[0]), float(pos[1]), float(pos[2]), yaw_of(d.qpos[r.base_qadr + 3:r.base_qadr + 7])

    def true_floor(self) -> int:
        cfg = self.scene.cfg
        z = self.scene.robot.base_pos(self.scene.data)[2]
        return int(np.clip(round((z - 0.3) / cfg.floor_height) + 1, 1, cfg.floors))

    # --- 진행 ---------------------------------------------------------------
    def set_targets(self, floors):
        """수색할 층을 정한다 (임무를 시작하기 전에만). 드론이 정찰해서 알려 준 화재 층을 넘길 때 쓴다.

        top_floor 위의 층은 빼고, 남는 것이 없으면 top_floor 까지의 모든 층을 수색한다.
        """
        if self.started:
            raise RuntimeError("임무를 시작한 뒤에는 수색할 층을 바꿀 수 없습니다")
        self.targets = (sorted({int(f) for f in floors if 1 <= int(f) <= self.top})
                        or list(range(1, self.top + 1)))
        self.core.set_targets(self.targets)

    def start(self):
        d = self.scene.data
        x, y, _, _ = self.pose()
        self.core.start(self.true_floor(), x, y, d.time)
        self.started = True
        self.next_tick = self.next_detect = self.next_track = self.next_people = d.time
        if self.people is not None:
            self.people.reset()
        self._drain_events()

    def set_paused(self, paused: bool):
        self.core.set_paused(paused)

    def _drain_events(self):
        for e in self.core.events():
            self.events.append(e)
            if e.type == core.EV_EXT_START:
                st = self.water.stats
                self._douse0 = (e.time, st.fired, st.hit_fire)
            if e.type == core.EV_FIRE_OUT and self.team is not None:
                self.team.fire_out(self, e)
            if self.verbose:
                where = f"({e.x:5.1f}, {e.y:5.1f})"
                extra = f" #{e.id}" if e.type in (core.EV_FIRE, core.EV_SMOKE, core.EV_PERSON, core.EV_EXT_START,
                                                   core.EV_FIRE_OUT, core.EV_GIVE_UP, core.EV_REIGNITE,
                                                   core.EV_MERGED, core.EV_OUT_BY_PEER, core.EV_FIRE_DEFERRED) else ""
                if e.type == core.EV_YIELD and self.team is not None:
                    extra = f" ({self.team.runners[e.id].tag.strip()})"
                if e.type == core.EV_PERSON_WAIT:
                    people = self.scene.scenario.people
                    extra = f" ({people[e.id - 1].name})" if 0 < e.id <= len(people) else " (계단 앞)"
                print(f"[{e.time:7.1f} s] {self.tag}{e.floor:2d}층  {e.text}{extra}  {where}", flush=True)

    def tick(self):
        """제어 틱 하나: 인식 → 임무 상태기계 → 보행 · 물대포 명령."""
        d = self.scene.data
        x, y, z, yaw = self.pose()
        dets = None
        if d.time >= self.next_detect - 1e-9:
            self.next_detect += DETECT_DT
            if d.time > self.next_detect:
                self.next_detect = d.time + DETECT_DT
            self.animator.update(d.time)        # 줄어든 불꽃이 카메라 그림에 반영되게 한다
            dets = self.detector.detect(d)
        if self.team is not None:
            self.core.set_peers(self.team.peers_of(self))
            self.waited += TICK if self.out.waiting else 0.0
        if self.people is not None:
            if d.time >= self.next_people - 1e-9:
                self.next_people = d.time + PEOPLE_DT
                self.core.set_people(self.people.update(d))
            self.waited_people += TICK if self.out.waiting_person else 0.0
        self.out = self.core.step(d.time, x, y, z, yaw, float(d.xmat[self.base][8]), dets)
        o = self.out
        self.ctl.command[:] = (o.vx, o.vy, o.wz)
        self.pan, self.tilt = self._level_aim(o.pan, o.tilt, yaw)
        self._drain_events()
        if self.water.step(d, TICK, bool(o.spray)) and self._douse0 is not None:
            t0, fired0, hit0 = self._douse0
            st = self.water.stats
            self.douse_log.append((d.time - t0, st.fired - fired0, st.hit_fire - hit0))
        if d.time >= self.next_track - 1e-9:
            self.next_track += TRACK_DT
            self.track.t.append(d.time)
            self.track.xy.append((x, y))
            self.track.floor.append(self.true_floor())
            self.track.state.append(self.state)

    def _level_aim(self, pan: float, tilt: float, yaw: float) -> tuple[float, float]:
        """임무가 준 포신 각도(몸이 수평이라고 보고 계산한 것)를 지금 몸의 기울기에 맞춰 고친다.

        걷거나 제자리에서 돌 때 몸이 앞뒤 · 좌우로 몇 도씩 흔들리는데, 그대로 두면 2 m 앞에서 물줄기가 10 cm 넘게
        흔들린다. 자세(IMU)를 아니까 세계에서 향해야 할 방향을 몸 기준으로 옮겨 관절 각도를 다시 구한다.
        """
        if pan == 0.0 and tilt == 0.0:
            return 0.0, 0.0
        a = yaw + pan
        world = np.array([math.cos(tilt) * math.cos(a), math.cos(tilt) * math.sin(a), -math.sin(tilt)])
        body = self.scene.data.xmat[self.base].reshape(3, 3).T @ world
        return (float(np.clip(math.atan2(body[1], body[0]), -2.6, 2.6)),
                float(np.clip(-math.atan2(body[2], math.hypot(body[0], body[1])), -1.0, 0.5)))

    def control(self):
        """물리 스텝 하나에 앞서 부른다 (필요하면 제어 틱도). 시작 전과 끝난 뒤에는 제자리에 서 있는다.

        드론과 같이 돌릴 때는 이것과 ScoutRunner.control() 을 부른 뒤 mj_step 을 한 번만 밟는다.
        """
        d = self.scene.data
        if self.started and not self.finished and d.time >= self.next_tick - 1e-9:
            self.next_tick += TICK
            if d.time > self.next_tick:
                self.next_tick = d.time + TICK
            self.tick()
            if self.finished:
                self.end_time = float(d.time)
        elif self.finished:
            self.ctl.command[:] = 0.0
        self.ctl.step(d, self.pan, self.tilt)

    def step(self):
        """물리 스텝 하나 (필요하면 그 전에 제어 틱)."""
        self.control()
        self.scene.step()

    def close(self):
        """감지기의 렌더러를 놓아 주고, 날고 있던 물을 치운다."""
        if hasattr(self.detector, "close"):
            self.detector.close()
        self.water.clear()

    # --- 결과 ---------------------------------------------------------------
    def stats(self) -> dict:
        """이 로봇 한 대의 통계 (참값과 견주지 않는 것들)."""
        count = lambda t: sum(1 for e in self.events if e.type == t)
        water = self.water.stats
        return {
            "state": core.STATES[self.state], "floor": self.floor, "targets": list(self.targets),
            "end_time": self.end_time, "waited": float(self.waited), "yields": count(core.EV_YIELD),
            "waited_people": float(self.waited_people), "person_waits": count(core.EV_PERSON_WAIT),
            "fires_deferred": count(core.EV_FIRE_DEFERRED),
            "detector": type(self.detector).__name__, "detector_frames": int(getattr(self.detector, "frames", 0)),
            "viewpoints_skipped": count(core.EV_SKIP), "stuck": count(core.EV_STUCK),
            "stairs_stalls": count(core.EV_STAIRS_STALL),
            "floors_done": count(core.EV_FLOOR_DONE),
            "distance": float(sum(math.hypot(b[0] - a[0], b[1] - a[1])
                                  for a, b in zip(self.track.xy, self.track.xy[1:]))),
            "spray_time": float(water.spray_time), "spray_on_target": float(water.on_target_time),
            "drops_fired": int(water.fired), "drops_on_fire": int(water.hit_fire),
            "drops_on_world": int(water.hit_world),
        }

    def summary(self) -> dict:
        """임무가 안다고 믿는 것과 시뮬레이션의 참값을 견준 결과."""
        out = evaluate(self.scene, self.fires, self.targets, self.targets[-1], self.core.objects())
        out.update(self.stats())
        out.update(douse_stats(self.douse_log))
        out["crowd"] = crowd_stats(self.scene)
        return out


def match(truth, objs, radius: float) -> tuple[int, int, list[float]]:
    """정답마다 같은 층에서 radius 안의 가장 가까운 물체 하나를 짝짓는다.

    (짝이 생긴 정답 수, 짝 없이 남은 물체 수, 짝끼리의 거리들)을 돌려준다. 남은 물체는 같은 것을 두 번 센 것이거나
    헛것이다.
    """
    pairs = sorted((math.hypot(t.x - o.x, t.y - o.y), i, j) for i, t in enumerate(truth)
                   for j, o in enumerate(objs) if t.floor == o.floor)
    used_t, used_o, errors = set(), set(), []
    for dist, i, j in pairs:
        if dist > radius:
            break
        if i in used_t or j in used_o:
            continue
        used_t.add(i)
        used_o.add(j)
        errors.append(dist)
    return len(used_t), len(objs) - len(used_o), errors


def evaluate(scene: Scene, field_: FireField, targets, last: int, objs) -> dict:
    """임무가 적어 둔 물체들(objs)을 시뮬레이션의 참값과 견준다.

    targets: 수색한 층들. last: 계단 앞에서 위쪽 계단참을 올려다본 가장 높은 층. 로봇이 여러 대면 모두의 것을 합쳐 넘긴다.
    """
    sc = scene.scenario
    # 정답과 견줄 범위: 수색한 층의 것, 그리고 지나간 계단(1층 ~ 마지막으로 간 층의 계단 앞에서 올려다본 계단참)의 것
    stair_fires = {f.name for f in sc.fires if f.stairs}
    seen = lambda floor, stairs: (floor <= last) if stairs else (floor in targets)
    fires = [o for o in objs if o.kind == core.FIRE]
    smokes = [o for o in objs if o.kind == core.SMOKE]
    # 사람: 추적 번호가 붙은 것은 번호로 누구인지 안다 (걸어 다니는 사람은 본 자리가 처음 자리와 다르다).
    # 찾아야 하는 사람은 수색한 층에서 제자리에 있는 사람이다 (쓰러졌거나 서 있는 사람). 걸어 다니는 사람은 스스로
    # 대피하므로 찾아야 할 사람으로 세지 않고, 본 사람 수만 따로 적는다.
    tracked = {o.track for o in objs if o.kind == core.PERSON and 0 < o.track <= len(sc.people)}
    people = [o for o in objs if o.kind == core.PERSON and not 0 < o.track <= len(sc.people)]
    still = [p for i, p in enumerate(sc.people) if not p.moving and i + 1 not in tracked]
    still_tracked = [sc.people[t - 1] for t in tracked if not sc.people[t - 1].moving]
    movers = [p for p in sc.people if p.moving]
    true_fires = [f for f in sc.fires if seen(f.floor, f.stairs)]
    true_people = [p for p in still if seen(p.floor, False)]
    # 계단참의 연기는 그 불과 함께 사라지는 것이라 따로 세지 않는다 (불을 먼저 보고 바로 끄면 볼 틈이 없다)
    true_smokes = [s for s in sc.smokes if s.fire not in stair_fires and seen(s.floor, False)]
    fires_found, _, fire_err = match(true_fires, fires, 1.5)
    people_found, _, person_err = match(true_people, people, 1.5)
    smokes_found, _, _ = match(true_smokes, smokes, 3.0)
    # 헛것이나 두 번 센 것은 건물 전체의 참값과 견준다: 지나가는 층에서 본 진짜 사람은 헛것이 아니다
    _, fires_extra, _ = match(sc.fires, fires, 1.5)
    people_real, people_extra, _ = match(still, people, 1.5)
    found_tracked = sum(1 for p in still_tracked if seen(p.floor, False))
    for o in objs:                         # 제자리에 있는 사람의 위치 오차 (번호로 짝지은 것)
        if o.kind == core.PERSON and o.track in tracked and not sc.people[o.track - 1].moving:
            p = sc.people[o.track - 1]
            if seen(p.floor, False):
                person_err.append(math.hypot(p.x - o.x, p.y - o.y))
    _, smokes_extra, _ = match(sc.smokes, smokes, 3.0)
    out_true = [f for f in true_fires if not field_.burning(f.name)]
    believed_out = [o for o in fires if o.status == core.EXTINGUISHED]
    # 꺼졌다고 믿는데 실제로는 타고 있는 불
    wrong = 0
    for o in believed_out:
        near = min(true_fires, key=lambda f: (f.floor != o.floor, math.hypot(f.x - o.x, f.y - o.y)), default=None)
        if near is not None and field_.burning(near.name):
            wrong += 1
    d = scene.data
    warnings = {mujoco.mjtWarning(i).name.removeprefix("mjWARN_"): int(w.number)
                for i, w in enumerate(d.warning) if w.number}
    return {
        # 물리가 튀면 MuJoCo 는 경고만 세고 상태를 조용히 처음으로 되돌린다 (autoreset). 그래서 여기서 확인한다
        "physics_warnings": warnings,
        "physics_diverged": bool(any(k.startswith("BAD") for k in warnings)
                                 or not (np.isfinite(d.qpos).all() and np.isfinite(d.qvel).all())),
        "time": float(d.time),
        "fires_total": len(true_fires), "fires_found": fires_found, "fires_extra": fires_extra,
        "fires_out": len(out_true),
        "fires_believed_out": len(believed_out), "fires_wrongly_believed_out": wrong,
        "fires_gave_up": sum(1 for o in fires if o.status == core.GAVE_UP),
        "people_total": len(true_people) + found_tracked, "people_found": people_found + found_tracked,
        "people_extra": people_extra,
        # 수색하지 않은 층을 지나가다 본, 제자리에 있는 사람
        "people_passing": people_real - people_found + len(still_tracked) - found_tracked,
        # 걸어 다니는 사람 (돌아다니는 사람, 대피하는 사람, 옥상의 사람) 가운데 로봇이 본 사람
        "movers_total": len(movers), "movers_seen": sum(1 for t in tracked if sc.people[t - 1].moving),
        "smokes_total": len(true_smokes), "smokes_found": smokes_found, "smokes_extra": smokes_extra,
        "fire_position_error": float(np.mean(fire_err)) if fire_err else 0.0,
        "person_position_error": float(np.mean(person_err)) if person_err else 0.0,
    }


def crowd_stats(scene: Scene) -> dict | None:
    """걸어 다니는 사람들의 결과: 대피한 사람 수, 로봇과 닿은 횟수, 가장 가까웠던 거리. 그런 사람이 없는 장면이면 None."""
    if scene.crowd is None:
        return None
    out = scene.crowd.summary()
    if out["closest_at"] is not None:              # (때, 로봇 번호, 사람 이름) → 로봇 이름으로
        t, robot, person = out["closest_at"]
        out["closest_at"] = (t, ROBOT_NAMES[robot], person)
    out["contact_log"] = [(t, ROBOT_NAMES[r], p) for t, r, p in out["contact_log"]]
    return out


def douse_stats(log) -> dict:
    """소화를 시작해서 불이 꺼질 때까지: 걸린 시간과, 그동안 쏜 구슬 가운데 불에 맞은 비율."""
    return {
        "douse_time_median": float(np.median([t for t, _, _ in log])) if log else 0.0,
        "douse_time_max": max((t for t, _, _ in log), default=0.0),
        "douse_hit_ratio": (sum(h for _, _, h in log) / max(sum(f for _, f, _ in log), 1)),
        "douse_hit_ratio_min": min((h / max(f, 1) for _, f, h in log), default=0.0),
    }
