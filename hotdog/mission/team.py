"""로봇 여러 대의 임무: 드론이 찾은 화재 층을 나눠 맡고, 서로의 자리와 계단 차지를 주고받는다.

로봇마다 MissionRunner(와 C++ Mission)를 하나씩 갖는다. 불의 상태(FireField)와 불꽃 모습(HazardAnimator)은 하나를
같이 쓴다: 누가 껐든 같은 불이다. 여기서 하는 일은 세 가지다.

- 층 나누기: 가장 늦게 끝나는 로봇이 가장 빨리 끝나도록 나눈다 (C++ 의 assign_floors). 가장 높은 층은 Hotdog1 이 맡고
  먼저 출발한다. 뒤따르는 로봇이 앞 로봇의 길을 막지 않게 하려는 것이다.
- 소식 전하기: 제어 틱마다 다른 로봇의 자리와 계단 차지를 넘긴다 (C++ 의 Peer). 계단은 한 구간에 한 대씩 쓰고, 마주
  오면 한쪽이 층 안에서 기다리고, 같은 층에서는 서로 돌아간다. 그 규칙은 C++ Mission 안에 있다.
- 끈 불 알리기: 한 로봇이 불을 끄면 다른 로봇에게 알린다. 그 불을 끄러 가던 로봇은 그만두고 하던 수색을 잇는다.

로봇이 한 대뿐이면 다른 로봇의 소식이 없으므로 MissionRunner 하나를 그대로 돌리는 것과 같다.
"""

from __future__ import annotations

import math

import mujoco

from ..control.walk import WalkController, WalkPolicy
from ..scene import ROBOT_NAMES, Scene
from ..world.firefield import FireField
from ..world.hazards import HazardAnimator
from . import core
from .runner import MissionRunner, crowd_stats, douse_stats, evaluate
from .water import WATER_SPEED, WaterJet

START_GAP = 3.0          # 뒤따르는 로봇은 앞 로봇보다 이만큼 늦게 출발한다 (s)
MERGE_RADIUS = {core.FIRE: 1.5, core.PERSON: 1.5, core.SMOKE: 3.0}      # 두 로봇이 본 것을 같은 것으로 칠 거리 (m)


def merge_radius(kind: int, size_a: float, size_b: float) -> float:
    """큰불은 일부만 보이면 중심 어림이 불 크기만큼 어긋난다 (C++ Mission 이 제 기록 안에서 불을 합칠 때와 같은 기준)."""
    return max(MERGE_RADIUS[kind], 1.2 * max(size_a, size_b)) if kind == core.FIRE else MERGE_RADIUS[kind]


class Seen:
    """로봇들이 적어 둔 것을 합친 물체 하나 (참값과 견줄 때 쓴다)."""

    def __init__(self, o, robot: int):
        self.kind, self.floor, self.status = int(o.kind), int(o.floor), int(o.status)
        self.x, self.y, self.z, self.size = float(o.x), float(o.y), float(o.z), float(o.size)
        self.track, self.moving, self.last_seen = int(o.track), int(o.moving), float(o.last_seen)
        self.robots = [robot]


class Team:
    def __init__(self, scene: Scene, policy=None, top_floor: int | None = None, return_home: bool = True,
                 walk_speed: float | None = None, verbose: bool = True, detector: str = "camera",
                 animator: HazardAnimator | None = None, fires: FireField | None = None, waters=None,
                 controllers=None, start_gap: float = START_GAP, brain=None):
        """scene: make_scene(robots=N) 으로 만든 장면. 로봇마다 보행 제어기, 감지기, 물대포, 임무를 만든다.

        brain: 로봇마다의 임무 상태기계를 만드는 함수 (로봇을 가리키는 장면과 Config 를 받는다). ROS 2 로 돌릴 때 쓴다.

        policy: 보행 정책 (WalkPolicy). 로봇들이 같은 것을 함께 쓴다 (없으면 제어기마다 기본 정책을 읽는다).
        controllers, waters: 로봇마다의 보행 제어기와 물대포를 밖에서 만들어 넘길 수 있다 (뷰어가 수동 조종에도 쓴다).
        """
        self.scene, self.verbose, self.start_gap = scene, verbose, start_gap
        m = scene.model
        self.animator = animator or HazardAnimator(m, scene.scenario)
        self.fires = fires or FireField(scene.scenario, self.animator)
        if scene.crowd is not None:          # 대피하는 사람은 계단참의 불이 꺼졌는지 보고 길을 정한다
            scene.crowd.burning = self.fires.burning
        n = len(scene.robots)
        if not controllers:
            policy = policy or WalkPolicy()
        self.runners: list[MissionRunner] = []
        for i in range(n):
            view = scene.view(i)
            ctl = controllers[i] if controllers else WalkController(view.robot, policy)
            water = waters[i] if waters else WaterJet(view, self.fires, WATER_SPEED, seed=1 + i)
            water.shared = n > 1
            r = MissionRunner(view, ctl, self.animator, top_floor, return_home, walk_speed, verbose, detector,
                              self.fires, water, targets=[],
                              brain=(lambda config, view=view: brain(view, config)) if brain else None)
            if n > 1:
                r.team = self
                r.tag = f"{ROBOT_NAMES[i]} "
            self.runners.append(r)
        self.top = self.runners[0].top
        self.targets: list[int] = []
        self.plan: list[list[int]] = [[] for _ in range(n)]
        self.started = False
        self.t0 = 0.0
        self.set_targets(scene.scenario.fire_floors)

    # --- 상태 ---------------------------------------------------------------
    @property
    def active(self) -> list[MissionRunner]:
        """맡은 층이 있는 로봇들. 나머지는 출입구 앞에서 기다린다."""
        return [r for r, floors in zip(self.runners, self.plan) if floors]

    @property
    def finished(self) -> bool:
        return self.started and all(r.finished for r in self.active)

    # --- 진행 ---------------------------------------------------------------
    def set_targets(self, floors, plan=None):
        """수색할 층들을 정하고 로봇들에게 나눈다 (임무를 시작하기 전에만). plan 을 주면 그대로 나눈다.

        남는 층이 없으면 MissionRunner 와 같이 top_floor 까지의 모든 층을 수색한다.
        """
        if self.started:
            raise RuntimeError("임무를 시작한 뒤에는 수색할 층을 바꿀 수 없습니다")
        self.targets = (sorted({int(f) for f in floors if 1 <= int(f) <= self.top})
                        or list(range(1, self.top + 1)))
        self.plan = [sorted(p) for p in plan] if plan else core.assign_floors(self.targets, len(self.runners))
        for i, (r, mine) in enumerate(zip(self.runners, self.plan)):
            if not mine:
                continue
            r.set_targets(mine)
            if len(self.runners) > 1:
                r.core.set_peer_floors([f for j, p in enumerate(self.plan) if j != i for f in p])

    def start(self):
        """앞장설 로봇(가장 높은 층을 맡은 Hotdog1)을 출발시킨다. 나머지는 start_gap 씩 뒤에 control 이 출발시킨다."""
        self.started = True
        self.t0 = float(self.scene.data.time)
        if self.verbose and len(self.runners) > 1:
            for r, mine in zip(self.runners, self.plan):
                what = ", ".join(f"{f}층" for f in mine) if mine else "맡은 층 없음 (출입구 앞에서 기다린다)"
                print(f"  {r.tag}{what}", flush=True)
        self._launch()

    def _launch(self):
        t = float(self.scene.data.time)
        for k, r in enumerate(self.active):
            if not r.started and t >= self.t0 + k * self.start_gap - 1e-9:
                r.start()

    def peers_of(self, runner: MissionRunner) -> list[core.CPeer]:
        """runner 가 아닌 로봇들의 자리와 계단 차지. 출발하지 않았거나 다 마친 로봇도 길 위의 장애물이라 넣는다."""
        out = []
        for j, r in enumerate(self.runners):
            if r is runner:
                continue
            x, y, z, _ = r.pose()
            o = r.out
            out.append(core.CPeer(j, o.claim_lo, o.claim_hi, o.claim_dir, o.claim_stop, 0, x, y, z))
        return out

    def fire_out(self, runner: MissionRunner, event):
        """runner 가 불을 껐다: 다른 로봇들에게 알린다."""
        size = next((o.size for o in runner.core.objects() if o.kind == core.FIRE and o.id == event.id), 0.5)
        for r in self.runners:
            if r is not runner and r.started and not r.finished:
                r.core.note_fire_out(event.floor, event.x, event.y, size)

    def control(self):
        """물리 스텝 하나에 앞서 부른다. 로봇을 차례로 돌리므로 뒤 로봇은 앞 로봇이 이번 틱에 정한 것을 본다."""
        if self.started:
            self._launch()
        for r in self.runners:
            r.control()

    def step(self):
        self.control()
        self.scene.step()

    def set_paused(self, paused: bool):
        for r in self.runners:
            r.set_paused(paused)

    def close(self):
        for r in self.runners:
            r.close()

    # --- 결과 ---------------------------------------------------------------
    def objects(self) -> list[Seen]:
        """로봇들이 적어 둔 물체를 합친다. 같은 층에서 가까이 있는 같은 종류는 한 물체다 (둘이 같이 본 것).

        다른 로봇이 맡은 층을 지나가다 흘끗 본 것은 넣지 않는다: 멀리서 일부만 본 것이라 위치가 어긋나고, 그 층은
        맡은 로봇이 빠짐없이 수색하기 때문이다. 계단의 것과 지나가다 직접 끈 불은 넣는다.
        상태는 좋은 쪽을 따른다: 한 로봇이 포기한 불이라도 다른 로봇이 껐으면 꺼진 불이다.
        """
        cfg = self.scene.cfg
        owner = {f: i for i, p in enumerate(self.plan) for f in p}
        in_stairs = lambda o: (cfg.stair_x0 <= o.x <= cfg.size_x and cfg.stair_y0 <= o.y <= cfg.stair_y0 + cfg.stair_w)
        merged: list[Seen] = []
        for i, r in enumerate(self.runners):
            mine: list[Seen] = []
            for o in r.core.objects():
                if o.kind == core.PERSON and o.track > 0:        # 추적 번호가 붙은 사람은 번호로 합친다
                    same = next((s for s in merged + mine if s.kind == core.PERSON and s.track == o.track), None)
                    if same is None:
                        mine.append(Seen(o, i))
                        continue
                    same.robots.append(i)
                    same.moving |= int(o.moving)
                    if o.last_seen > same.last_seen:             # 더 늦게 본 쪽의 자리
                        same.floor, same.last_seen = int(o.floor), float(o.last_seen)
                        same.x, same.y, same.z = float(o.x), float(o.y), float(o.z)
                    continue
                if owner.get(int(o.floor), i) != i and not in_stairs(o) and int(o.status) != core.EXTINGUISHED:
                    continue
                near = [s for s in merged if s.kind == o.kind and s.floor == o.floor and i not in s.robots
                        and math.hypot(s.x - o.x, s.y - o.y) < merge_radius(int(o.kind), s.size, float(o.size))]
                if not near:
                    mine.append(Seen(o, i))
                    continue
                s = min(near, key=lambda s: math.hypot(s.x - o.x, s.y - o.y))
                s.robots.append(i)
                if o.size > s.size:              # 더 온전히 본 쪽의 위치와 크기
                    s.x, s.y, s.z, s.size = float(o.x), float(o.y), float(o.z), float(o.size)
                if core.EXTINGUISHED in (s.status, int(o.status)):
                    s.status = core.EXTINGUISHED
                elif core.ACTIVE in (s.status, int(o.status)):
                    s.status = core.ACTIVE
            merged += mine
        return merged

    def summary(self) -> dict:
        """팀 전체의 결과 (MissionRunner.summary 와 같은 모양)에 로봇마다의 통계("robots")를 더한 것."""
        active = self.active
        last = max((r.targets[-1] for r in active), default=1)
        out = evaluate(self.scene, self.fires, self.targets, last, self.objects())
        stats = [r.stats() for r in self.runners]
        for s, r, mine in zip(stats, self.runners, self.plan):
            s["name"] = r.scene.name
            s["targets"] = list(mine)
            s["mission_time"] = None if r.end_time is None else r.end_time - self.t0
        done = [s for s, mine in zip(stats, self.plan) if mine]
        states = {s["state"] for s in done}
        failed = core.STATES[core.FAILED]
        out["state"] = failed if failed in states else (states.pop() if len(states) == 1 else "진행 중")
        out["floor"] = max((s["floor"] for s in done), default=1)
        out["targets"] = list(self.targets)
        for key in ("yields", "detector_frames", "viewpoints_skipped", "stuck", "stairs_stalls", "floors_done", "distance",
                    "spray_time", "spray_on_target", "drops_fired", "drops_on_fire", "drops_on_world", "waited",
                    "waited_people", "person_waits", "fires_deferred"):
            out[key] = sum(s[key] for s in stats)
        out["detector"] = stats[0]["detector"]
        out.update(douse_stats([entry for r in self.runners for entry in r.douse_log]))
        out["crowd"] = crowd_stats(self.scene)
        out["robots"] = stats
        return out
