"""움직이는 사람들: 층 안을 돌아다니는 사람, 비상계단으로 대피하는 사람, 옥상에 대피해 있는 사람.

사람은 물리로 걷지 않는다. 몸통과 팔다리가 mocap body 여서 (hazards.py 의 _walker) 여기서 매 틱 자세를 정해 준다.
로봇에게는 움직이는 벽이다: 닿으면 로봇만 밀린다. 그래서 사람도 로봇을 보고 비킨다.

사람이 하는 일
    돌아다니는 사람 (wander)   자기 층의 방 · 복도 · 로비 몇 곳을 차례로 오가며, 닿으면 몇 초 서 있는다.
    대피하는 사람 (evacuate)   정해진 때에 출발한다. 아래로 가는 계단에 불이 없으면 1층으로 내려가 건물 밖에 모이고,
                               아래가 막혔으면 옥상으로 올라가 대피 장소에 모인다. 위아래가 다 막혔으면 제자리에서
                               기다리다가, 불이 꺼지면 출발한다. 층 안에서도 불을 멀리 돌아서 걷는다.
    옥상의 사람 (roof)         처음부터 옥상 대피 장소에 서서 손을 흔든다. 올라온 사람도 도착하면 그렇게 한다.

로봇과 길 나누기 (사람 쪽 규칙. 로봇 쪽 규칙은 cpp/src/mission.cpp 의 "사람 피하기")
    층 안     가는 길 바로 앞에 로봇이 있으면 선다. 잠깐 기다려도 그대로면 로봇을 돌아가는 길을 다시 찾고,
              길이 없으면 (문간에서 마주쳤을 때) 몇 걸음 물러나 자리를 내준다.
    계단      계단은 폭이 1.3 m 라 로봇과 사람이 비켜 갈 수 없다. 그래서 한 구간(한 층 사이의 계단)을 같이 쓰지 않는다.
              사람은 로봇이 그 구간이나 바로 위아래 구간의 계단 안에 있거나, 그 구간 위아래 층의 계단 앞에 있으면
              구간에 들어서지 않고 계단 앞 한쪽(대기 자리)에 비켜서서 기다린다. 이미 들어선 사람은 그대로 지나간다:
              그 사람이 다 빠져나올 시간만큼은 로봇이 계단 앞 어귀에서 기다렸다가 들어온다.
    사람끼리  계단에서는 우측통행을 해서 오르는 줄과 내려가는 줄이 엇갈리지 않고, 같은 방향이면 앞사람과 거리를 둔다.

Crowd.update(data) 를 물리 스텝마다 부르면 된다 (50 Hz 로만 일한다). Scene.step() 이 그렇게 한다.
"""

from __future__ import annotations

import math
import zlib

import mujoco
import numpy as np

from .building import BuildingConfig
from .hazards import LIMBS, Person, Scenario, limb_body
from .interior import ROOF_ASSEMBLY

TICK = 0.02
BODY_RADIUS = 0.28           # 길을 찾을 때의 사람 반지름 (m)
STAIR_DOWN, STAIR_UP = 1.0, 0.85       # 계단에서 걷는 속도 (m/s). 서둘러 대피하는 걸음이다. 로봇이 계단 앞에서 기다리는
                                       # 시간(임무 설정의 stair_hold_up · stair_hold_down)이 이 값에 맞춰져 있다
LANE_OFFSET = 0.30           # 계단에서 구간 가운데로부터 오른쪽으로 붙는 거리 (m)
MOUTH_RADIUS = 2.3           # 계단 앞: 두 계단 입구의 가운데에서 이 거리 안 (m). 로봇 쪽 front_radius(2.0)보다 넓다
FREE_TIME = 1.0              # 구간이 이만큼 비어 있어야 들어선다 (s)
ROBOT_AHEAD, ROBOT_SIDE = 1.15, 0.6     # 걷고 있는 로봇이 가는 방향으로 이만큼 앞, 옆으로 이만큼 안에 있으면 선다 (m)
LOOK_AHEAD = 1.6             # 갈 길의 이만큼 앞까지 로봇이나 사람이 있는지 본다 (m)
ROBOT_GAP = (0.70, 0.90)     # 갈 길에서 이 거리 안에 로봇이 있으면 선다: (서 있는 로봇, 걷고 있는 로봇) (m)
ROBOT_DISC = (0.50, 0.70)    # 길을 다시 찾을 때 로봇을 이 반지름의 원으로 피한다: (서 있는 로봇, 걷고 있는 로봇) (m)
ROBOT_MOVING = 0.15          # 로봇이 이보다 빠르면 걷고 있는 것으로 본다 (m/s)
PERSON_GAP = 0.6             # 갈 길 바로 앞 이 거리 안에 사람이 있으면 선다 (m)
STAIR_ROBOT_GAP = 2.0        # 같은 계단 구간에서 로봇이 이 거리 안에 있으면 선다 (m). 규칙대로면 생기지 않는 일이다
FOLLOW_GAP = 0.7             # 계단에서 앞사람과 두는 거리 (m)
STRIDE = 1.35                # 두 걸음의 길이 (m): 이만큼 걸으면 팔다리가 한 번 오간다
# 건물 밖에 모이는 곳: 출입구 서쪽 인도에 두 줄. 먼저 나온 사람이 먼 쪽(서쪽)부터 채워서 뒤에 오는 사람의 길을 막지 않는다
OUTSIDE_SPOTS = [(9.7 + 0.9 * k, -2.2 - 0.8 * row) for row in range(2) for k in range(8)]


def _rng(name: str):
    return np.random.default_rng(zlib.crc32(name.encode()))


class StairGeometry:
    """비상계단에서 사람이 걷는 길과, 어떤 점이 어느 구간(아래층 번호)에 있는지."""

    def __init__(self, cfg: BuildingConfig):
        self.cfg = cfg
        self.xa = cfg.stair_x0
        self.x_land = cfg.stair_x0 + cfg.flight_run
        self.ca, self.cb = sum(cfg.lane_a) / 2, sum(cfg.lane_b) / 2
        self.mid_y = (self.ca + self.cb) / 2
        self.rise = cfg.riser * cfg.risers_per_flight          # 계단참의 높이 (아래층 바닥에서)
        # 디딤판 가운데를 잇는 비탈: 첫 단 반 칸 앞에서 시작해 계단참 반 칸 안에서 끝난다
        self.x_foot = self.xa - cfg.tread / 2
        self.x_head = self.x_land + cfg.tread / 2
        self.x_down = self.xa - 0.6          # 내려가는 사람이 층에서 계단에 들어서고 나오는 곳의 x
        self.x_up = self.xa - 1.3            # 올라가는 사람은 더 바깥으로 돌아서 내려가는 줄과 엇갈리지 않는다
        self.front = (self.xa - 0.9, self.mid_y)

    def gate(self, up: bool) -> tuple[float, float]:
        """층에서 계단에 들어서는 곳."""
        return (self.x_up, self.ca - LANE_OFFSET) if up else (self.x_down, self.cb - LANE_OFFSET)

    def leg(self, section: int, up: bool) -> np.ndarray:
        """section 층과 그 위층 사이의 계단을 지나는 길 (k, 3). 우측통행."""
        zf = self.cfg.floor_z(section)
        zl, zt = zf + self.rise, self.cfg.floor_z(section + 1)
        if up:
            ya, yb = self.ca - LANE_OFFSET, self.cb + LANE_OFFSET
            return np.array([(self.x_up, ya, zf), (self.x_foot, ya, zf), (self.x_head, ya, zl),
                             (self.x_land + 1.0, ya + 0.15, zl), (self.x_land + 1.05, yb - 0.15, zl),
                             (self.x_head, yb, zl), (self.x_foot, yb, zt), (self.x_up, self.cb, zt)])
        ya, yb = self.ca + LANE_OFFSET, self.cb - LANE_OFFSET
        return np.array([(self.x_down, yb, zt), (self.x_foot, yb, zt), (self.x_head, yb, zl),
                         (self.x_land + 0.5, self.mid_y, zl), (self.x_head, ya, zl), (self.x_foot, ya, zf),
                         (self.x_down, ya, zf)])

    def section_of(self, x: float, y: float, z: float) -> int:
        """발 높이가 z 인 점이 계단실 안이면 그 구간의 아래층 번호, 아니면 0."""
        cfg = self.cfg
        if x < self.xa - 0.05 or y < cfg.stair_y0 - 0.05:
            return 0
        H = cfg.floor_height
        if x >= self.x_land or y < self.mid_y:        # 계단참과 A 구간: 아래층 바닥 ~ 반 층
            s = int((z + 0.3) // H) + 1
        else:                                         # B 구간: 반 층 ~ 위층 바닥
            s = int((z - 0.3) // H) + 1
        return int(np.clip(s, 1, cfg.roof_level - 1))

    def mouth_of(self, x: float, y: float, z: float) -> int:
        """발 높이가 z 인 점이 어느 층의 계단 앞에 있으면 그 층 번호, 아니면 0."""
        cfg = self.cfg
        if x >= self.xa or math.hypot(x - self.front[0], y - self.front[1]) > MOUTH_RADIUS:
            return 0
        f = int(round(z / cfg.floor_height)) + 1
        return f if 1 <= f <= cfg.roof_level and abs(z - cfg.floor_z(f)) < 0.5 else 0


class Walker:
    """움직이는 사람 한 명의 상태."""

    def __init__(self, index: int, person: Person, z: float):
        self.index, self.p = index, person
        self.reset(z)

    def reset(self, z: float):
        p = self.p
        self.rng = _rng(p.name)
        self.x, self.y, self.z, self.yaw = float(p.x), float(p.y), float(z), float(p.yaw)
        self.level = p.floor               # 서 있는 층 (계단 위에서는 떠나온 층)
        self.mode = "done" if p.role == "roof" else "pause" if p.role == "wander" else "idle"
        self.path = np.zeros((0, 3))
        self.seg = 0
        self.v = 0.0                       # 지금 걷는 속도
        self.amp = 0.0                     # 팔다리를 흔드는 크기 (0 서 있음 ~ 1 걷는 중)
        self.phase = float(self.rng.uniform(0, 6.28))
        self.until = float(self.rng.uniform(1.0, 5.0)) if p.role == "wander" else 0.0
        self.stop = 0                      # wander: 지금 향하는 곳의 번호
        self.dir = 0                       # evacuate: +1 옥상으로, -1 아래로
        self.section = 0                   # 계단 위에 있을 때 그 구간, 아니면 0
        self.progress = 0.0                # 계단 길을 따라 온 거리
        self.blocked = 0.0                 # 로봇 때문에 서 있은 시간
        self.fails = 0                     # 돌아갈 길을 못 찾은 횟수
        self.queue = -1                    # 차지한 대기 자리
        self.wave = p.role == "roof"
        self.after = ""                    # 지금 길을 다 걸으면 넘어갈 상태
        self.retry = 0.0                   # 이때 다시 길을 찾아 본다
        self.out_spot = -1                 # 다 대피해서 설 자리의 번호
        self.goal = (self.x, self.y)       # 지금 걷는 길의 끝
        self.moved = False                 # 바로 앞 틱에 걸었는가
        self.squeeze = 0.0                 # 이때까지는 앞에 사람이 있어도 비집고 지나간다
        self.back = None                   # 물러났다가 돌아갈 (곳, 그 뒤의 상태)

    @property
    def walking(self) -> bool:
        return len(self.path) > 0


class Crowd:
    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData, cfg: BuildingConfig, scenario: Scenario, robots):
        """robots: 로봇들 (Go2). 사람은 로봇의 자리를 보고 비킨다."""
        from ..mission import core                      # 길 찾기 (C++). 장면 모듈과 서로 불러오므로 여기서 가져온다
        from ..nav.gridmap import build_grids
        self._plan = core.plan_path
        self.model, self.cfg, self.scenario = model, cfg, scenario
        self.stairs = StairGeometry(cfg)
        self.robot_bodies = [model.body(r.base_body).id for r in robots]
        self.walkers = [Walker(i, p, cfg.floor_z(p.floor)) for i, p in enumerate(scenario.people) if p.moving]
        self.burning = lambda name: True                # 불이 타고 있는가 (임무가 FireField.burning 으로 바꿔 끼운다)
        self.stair_fires: dict[int, list[str]] = {}     # 구간 → 그 계단참의 불 이름들
        for f in scenario.fires:
            if f.stairs:
                self.stair_fires.setdefault(f.floor, []).append(f.name)
        # mocap 번호: 사람마다 (몸통, 팔다리 넷)
        mid = lambda name: int(model.body_mocapid[model.body(name).id])
        self._torso = np.array([mid(w.p.name) for w in self.walkers], dtype=int)
        self._limb = {k: np.array([mid(limb_body(w.p.name, k)) for w in self.walkers], dtype=int) for k in LIMBS}
        # 사람이 걷는 지도: 로봇의 지도와 같은 것에 옥상을 더하고, 제자리에 있는 사람을 장애물로 칠한다
        mujoco.mj_forward(model, data)
        self.grids = build_grids(model, data, cfg, roof=True)
        for p in scenario.people:
            if not p.moving and p.floor in self.grids:
                self._paint(self.grids[p.floor].occ, p.x, p.y, 0.9 if p.lying else 0.3)
        self.queue_spots = {f: self._queue_spots(f) for f in self.grids}
        self.queue_taken: dict[tuple[int, int], int] = {}
        self.roof_spots = [(ROOF_ASSEMBLY[0] + 1.7 * math.cos(a), ROOF_ASSEMBLY[1] + 1.7 * math.sin(a))
                           for a in np.arange(8) * 0.9 + 0.4]
        self.spots_used = {"out": 0, "roof": 0}
        # 통계: 사람 몸과 로봇이 닿은 일, 가장 가까웠던 거리
        self.is_person = np.zeros(model.nbody, dtype=bool)
        self.person_of = np.full(model.nbody, -1, dtype=int)
        for i, p in enumerate(scenario.people):
            for b in range(model.nbody):
                name = model.body(b).name
                if name == p.name or name.startswith(p.name + ":"):
                    self.is_person[b] = True
                    self.person_of[b] = i
        self.robot_of = np.full(model.nbody, -1, dtype=int)
        for k, base in enumerate(self.robot_bodies):
            for b in range(model.nbody):
                if model.body_rootid[b] == model.body_rootid[base]:
                    self.robot_of[b] = k
        self._upright = np.array([i for i, p in enumerate(scenario.people) if not p.lying], dtype=int)
        self._upright_body = np.array([model.body(scenario.people[i].name).id for i in self._upright], dtype=int)
        self.reset(data)

    # --- 상태 --------------------------------------------------------------------
    def reset(self, data: mujoco.MjData):
        for w in self.walkers:
            w.reset(self.cfg.floor_z(w.p.floor))
        self.next = 0.0
        self.blocked_t: dict[int, float] = {}           # 구간 → 마지막으로 로봇이 막고 있던 때
        self.queue_taken.clear()
        self.spots_used = {"out": 0, "roof": 0}
        self.robots = []                                # 이번 틱의 로봇들 (x, y, 발 높이, 속력, 계단 구간)
        self.contacts: list[tuple[float, int, int]] = []    # (때, 로봇 번호, 사람 번호): 닿기 시작한 순간들
        self._touching: dict[tuple[int, int], float] = {}
        self.closest = (float("inf"), 0.0, -1, -1)      # (거리, 때, 로봇 번호, 사람 번호)
        self._write(data)

    def count(self, mode: str | None = None, role: str | None = None) -> int:
        return sum(1 for w in self.walkers if (mode is None or w.mode == mode) and (role is None or w.p.role == role))

    def summary(self) -> dict:
        people = self.scenario.people
        dist, when, robot, person = self.closest
        return {
            "movers": len(self.walkers),
            "evacuees": self.count(role="evacuate"),
            "outside": sum(1 for w in self.walkers if w.mode == "done" and w.dir < 0),
            "on_roof": sum(1 for w in self.walkers if w.mode == "done" and w.dir > 0),
            "waiting": sum(1 for w in self.walkers if w.p.role == "evacuate" and w.mode == "idle"),
            "contacts": len(self.contacts),
            "contact_log": [(round(t, 1), r, people[p].name) for t, r, p in self.contacts],
            "closest": None if person < 0 else round(dist, 2),
            "closest_at": None if person < 0 else (round(when, 1), robot, people[person].name),
        }

    # --- 지도 --------------------------------------------------------------------
    def _paint(self, occ: np.ndarray, x: float, y: float, radius: float):
        g = self.grids[1]
        r = int(math.ceil(radius / g.res))
        ix, iy = g.cell(x, y)
        ny, nx = occ.shape
        for j in range(max(iy - r, 0), min(iy + r + 1, ny)):
            for i in range(max(ix - r, 0), min(ix + r + 1, nx)):
                if (i - ix) ** 2 + (j - iy) ** 2 <= r * r:
                    occ[j, i] = 1

    def _queue_spots(self, floor: int) -> list[tuple[float, float]]:
        """계단 앞 서쪽의 대기 자리: 로봇이 계단을 오가는 길에서 비켜난 곳."""
        g = self.grids[floor]
        out = []
        for x in (self.stairs.xa - 2.85, self.stairs.xa - 2.05):
            for y in (self.stairs.cb + 0.2, self.stairs.mid_y + 0.1, self.stairs.ca + 0.05):
                ix, iy = g.cell(x, y)
                if not g.occ[iy - 3:iy + 4, ix - 3:ix + 4].any():
                    out.append((x, y))
        return out

    def _route(self, w: Walker, goal, avoid_robots: bool = False) -> np.ndarray | None:
        """w 가 지금 층에서 goal 까지 걸을 길 (k, 3). 타는 불은 멀리 돌아간다. 못 찾으면 None."""
        g = self.grids[w.level]
        occ = g.occ.copy()
        for f in self.scenario.fires:
            if f.floor == w.level and not f.stairs and self.burning(f.name):
                self._paint(occ, f.x, f.y, 0.62 * f.scale + 0.7)
        if avoid_robots:
            for x, y, z, speed, _ in self.robots:
                if abs(z - w.z) < 0.8:
                    self._paint(occ, x, y, ROBOT_DISC[speed > ROBOT_MOVING])
            for o in self.walkers:                       # 서 있는 사람도 돌아간다 (바로 붙어 선 사람은 돌아갈 수 없다)
                if o is not w and not o.moved and abs(o.z - w.z) < 0.8 and math.dist((o.x, o.y), goal) > 0.6 and \
                        math.dist((o.x, o.y), (w.x, w.y)) > 0.65:
                    self._paint(occ, o.x, o.y, 0.3)
        xy = self._plan(occ, g.res, g.x0, g.y0, (w.x, w.y), goal, BODY_RADIUS)
        if len(xy) < 2:
            return None
        return np.column_stack([xy, np.full(len(xy), w.z)])

    def _go(self, w: Walker, goal, after: str, avoid_robots: bool = False) -> bool:
        path = self._route(w, goal, avoid_robots)
        if path is None:
            return False
        w.path, w.seg, w.after = path, 0, after
        w.goal = (float(goal[0]), float(goal[1]))
        w.blocked = 0.0
        return True

    # --- 계단 규칙 ----------------------------------------------------------------
    def passable(self, section: int) -> bool:
        """그 구간의 계단참에 타는 불이 없는가."""
        return not any(self.burning(n) for n in self.stair_fires.get(section, ()))

    def can_descend(self, floor: int) -> bool:
        return all(self.passable(s) for s in range(1, floor))

    def can_ascend(self, floor: int) -> bool:
        return all(self.passable(s) for s in range(floor, self.cfg.roof_level))

    def stairs_free(self, section: int, time: float) -> bool:
        """로봇이 그 구간과 위아래 계단 앞을 FREE_TIME 넘게 비워 두었는가."""
        return time - self.blocked_t.get(section, -1e9) > FREE_TIME

    def _watch_robots(self, data: mujoco.MjData):
        st = self.stairs
        self.robots = []
        for b in self.robot_bodies:
            x, y, zb = data.xpos[b]
            z = float(zb) - 0.3                          # 발 높이
            speed = float(np.hypot(*data.cvel[b, 3:5]))
            s = st.section_of(x, y, z)
            self.robots.append((float(x), float(y), z, speed, s))
            if s:                                        # 로봇이 탄 구간과 그 위아래 구간
                self.blocked_t[s - 1] = self.blocked_t[s] = self.blocked_t[s + 1] = data.time
            f = st.mouth_of(x, y, z)
            if f:
                self.blocked_t[f] = self.blocked_t[f - 1] = data.time

    def _ahead(self, w: Walker) -> np.ndarray:
        """지금 자리에서 갈 길의 LOOK_AHEAD 앞까지를 잇는 점들 (k, 2)."""
        pts = [np.array([w.x, w.y])]
        left = LOOK_AHEAD
        for target in w.path[w.seg:]:
            d = target[:2] - pts[-1]
            n = float(np.hypot(*d))
            if n >= left:
                pts.append(pts[-1] + d * (left / max(n, 1e-9)))
                break
            pts.append(target[:2].copy())
            left -= n
        return np.array(pts)

    def _blocked(self, w: Walker, time: float) -> int:
        """갈 길 바로 앞을 막고 있는 것: 0 없음, 1 로봇, 2 사람."""
        line = self._ahead(w)
        hx, hy = self._heading(w)
        for x, y, z, speed, _ in self.robots:
            if abs(z - w.z) > 0.8:
                continue
            moving = speed > ROBOT_MOVING
            if _gap(line, x, y) < ROBOT_GAP[moving]:
                return 1
            dx, dy = x - w.x, y - w.y
            ahead, side = dx * hx + dy * hy, -dx * hy + dy * hx
            if moving and -0.15 < ahead < ROBOT_AHEAD and abs(side) < ROBOT_SIDE:
                return 1
        if time < w.squeeze:
            return 0
        # 사람: 서 있는 사람 앞에서는 서고 (곧 돌아갈 길을 찾는다), 걷는 사람끼리는 번호가 큰 쪽이 선다
        for o in self.walkers:
            if o is w or abs(o.z - w.z) > 0.8 or (o.moved and o.index > w.index):
                continue
            dx, dy = o.x - w.x, o.y - w.y
            ahead, side = dx * hx + dy * hy, -dx * hy + dy * hx
            if 0.0 < ahead < PERSON_GAP and abs(side) < 0.4 and math.dist((o.x, o.y), w.goal) > 0.6:
                return 2
        return 0

    def _robot_on_stairs(self, w: Walker, radius: float) -> bool:
        """w 가 걷는 계단 구간 안, radius 안에 로봇이 있는가."""
        return any(s == w.section and math.dist((x, y, z), (w.x, w.y, w.z)) < radius for x, y, z, _, s in self.robots)

    # --- 한 사람의 한 틱 -----------------------------------------------------------
    def _advance(self, w: Walker, speed: float, dt: float) -> bool:
        """길을 따라 speed 로 걷는다. 끝에 닿으면 True."""
        left = speed * dt
        pos = np.array([w.x, w.y, w.z])
        while w.seg < len(w.path):
            target = w.path[w.seg]
            d = target - pos
            flat = float(np.hypot(d[0], d[1]))
            if flat <= left:
                pos = target.copy()
                left -= flat
                w.seg += 1
                continue
            pos = pos + d * (left / flat)
            w.yaw = _turn(w.yaw, math.atan2(d[1], d[0]), 5.0 * dt)
            break
        w.x, w.y, w.z = float(pos[0]), float(pos[1]), float(pos[2])
        w.v = speed
        if w.seg >= len(w.path):
            w.path = np.zeros((0, 3))
            return True
        return False

    def _heading(self, w: Walker) -> tuple[float, float]:
        d = w.path[min(w.seg, len(w.path) - 1)][:2] - (w.x, w.y)
        n = float(np.hypot(*d))
        return (math.cos(w.yaw), math.sin(w.yaw)) if n < 1e-6 else (float(d[0] / n), float(d[1] / n))

    def _walk_floor(self, w: Walker, time: float, dt: float) -> bool:
        """층 안에서 걷는다 (로봇을 보고 서거나 돌아간다). 길 끝에 닿으면 True."""
        what = self._blocked(w, time)
        if not what:
            w.blocked = 0.0
            return self._advance(w, w.p.speed, dt)
        w.blocked += dt
        if w.blocked > 0.6 and time >= w.retry:
            w.retry = time + 1.0
            if w.p.role == "wander":                     # 다른 곳으로 발길을 돌린다
                w.path = np.zeros((0, 3))
                w.mode, w.until = "pause", time + 0.3
                w.stop += 1
                return False
            w.fails += 1
            if self._go(w, w.goal, w.after, avoid_robots=True) and w.fails < 3:
                return False
            w.fails = 0
            if what == 1:                                # 로봇을 돌아갈 길이 없다 (문간): 물러나 자리를 내준다
                self._back_off(w)
            else:                                        # 사람들 틈: 어깨를 틀어 비집고 지나간다
                w.squeeze = time + 4.0
        return False

    def _back_off(self, w: Walker):
        """로봇에서 멀어지는 쪽으로 몇 걸음 물러난 뒤 다시 가던 곳으로 간다."""
        g = self.grids[w.level]
        near = min(self.robots, key=lambda r: math.dist(r[:2], (w.x, w.y)), default=(w.x, w.y))
        best, best_score = None, 0.0
        for a in np.arange(16) * (math.pi / 8):
            for r in (1.0, 1.6, 2.2):
                x, y = w.x + r * math.cos(a), w.y + r * math.sin(a)
                ix, iy = g.cell(x, y)
                if g.occ[iy - 3:iy + 4, ix - 3:ix + 4].any():
                    continue
                score = math.dist((x, y), near[:2])
                if score > best_score:
                    best, best_score = (x, y), score
        if best is not None:
            goal, after = w.goal, w.after
            if self._go(w, best, "return"):
                w.back = (goal, after)

    def _enter_stairs(self, w: Walker):
        up = w.dir > 0
        w.section = w.level if up else w.level - 1
        w.path, w.seg = self.stairs.leg(w.section, up), 0
        w.progress = 0.0
        w.mode, w.after = "stairs", ""
        w.blocked = 0.0

    def _to_queue(self, w: Walker):
        """계단 앞 대기 자리로 간다 (자리가 없으면 그 자리에 선다)."""
        spots = self.queue_spots[w.level]
        free = [k for k in range(len(spots)) if self.queue_taken.get((w.level, k), w.index) == w.index]
        w.path = np.zeros((0, 3))
        w.mode = "queue"
        if not free:
            return
        k = min(free, key=lambda k: math.dist(spots[k], (w.x, w.y)))
        self.queue_taken[(w.level, k)] = w.index
        w.queue = k
        if not self._go(w, spots[k], "queue", avoid_robots=True):
            self._go(w, spots[k], "queue")
        if w.walking:
            w.mode = "to_queue"

    def _leave_queue(self, w: Walker):
        if w.queue >= 0:
            self.queue_taken.pop((w.level, w.queue), None)
            w.queue = -1

    def _start_evacuation(self, w: Walker, time: float) -> bool:
        """갈 길이 열렸으면 출발한다."""
        if w.level == 1:
            w.dir = -1
            return self._finish(w)
        if self.can_descend(w.level):
            w.dir = -1
        elif self.can_ascend(w.level):
            w.dir = +1
        else:
            return False
        if self._go(w, self.stairs.gate(w.dir > 0), "gate"):
            w.mode = "to_gate"
            return True
        return False

    def _finish(self, w: Walker) -> bool:
        """계단을 다 탔다: 건물 밖(또는 옥상)의 모이는 곳으로 간다."""
        kind = "out" if w.dir < 0 else "roof"
        if w.out_spot < 0:
            w.out_spot = self.spots_used[kind]
            self.spots_used[kind] += 1
        spots = OUTSIDE_SPOTS if w.dir < 0 else self.roof_spots
        if self._go(w, spots[w.out_spot % len(spots)], "done"):
            w.mode = "leave"
            return True
        return False

    def _step(self, w: Walker, time: float, dt: float):
        w.v = 0.0
        st = self.stairs
        if w.mode == "done":
            return
        if w.mode == "pause":                            # 돌아다니는 사람: 서 있다가 다음 곳으로
            if time < w.until:
                return
            goal = w.p.stops[w.stop % len(w.p.stops)]
            if math.dist(goal, (w.x, w.y)) > 0.5 and self._go(w, goal, "pause", avoid_robots=True):
                w.mode = "walk"
            else:
                w.stop += 1
                w.until = time + 1.0
            return
        if w.mode == "idle":                             # 대피할 사람: 출발할 때를, 또는 길이 열리기를 기다린다
            if time >= max(w.p.start, w.retry):
                w.retry = time + 1.0
                self._start_evacuation(w, time)
            return
        if w.mode == "queue":                            # 계단 앞에서 로봇이 지나가기를 기다린다
            section = w.level if w.dir > 0 else w.level - 1
            if self.stairs_free(section, time) and time >= w.retry:
                w.retry = time + 1.0
                if self._go(w, st.gate(w.dir > 0), "gate", avoid_robots=True) or self._go(w, st.gate(w.dir > 0), "gate"):
                    self._leave_queue(w)
                    w.mode = "to_gate"
            return
        if w.mode == "stairs":
            self._walk_stairs(w, time, dt)
            return
        if not w.walking:                                # 길을 못 찾고 서 있었다: 다시 찾아 본다
            if time >= w.retry:
                w.retry = time + 2.0
                if w.mode == "leave":
                    self._finish(w)
                elif w.mode == "to_gate" and self._go(w, st.gate(w.dir > 0), "gate"):
                    pass
                elif w.mode == "to_queue":
                    w.mode = "queue"
            return
        if w.mode == "to_gate":
            section = w.level if w.dir > 0 else w.level - 1
            near = math.dist(st.gate(w.dir > 0), (w.x, w.y)) < 3.0
            if near and not self.stairs_free(section, time):
                self._to_queue(w)
                return
        if self._walk_floor(w, time, dt):
            after = w.after
            if after == "pause":
                w.mode, w.until = "pause", time + float(w.rng.uniform(2.0, 6.0))
                w.stop += 1
            elif after == "gate":
                section = w.level if w.dir > 0 else w.level - 1
                if self.stairs_free(section, time):
                    self._enter_stairs(w)
                else:
                    self._to_queue(w)
            elif after == "queue":
                w.mode = "queue"
            elif after == "return":                      # 물러났다가 다시 가던 곳으로
                goal, mode_after = w.back
                w.retry = time + 1.5
                if not self._go(w, goal, mode_after, avoid_robots=True):
                    self._go(w, goal, mode_after)
            elif after == "done":
                w.mode = "done"
                w.wave = w.dir > 0
                w.yaw = math.atan2(-1.0, 0.3) if w.dir > 0 else math.pi / 2     # 옥상에서는 남쪽 하늘을 본다

    def _walk_stairs(self, w: Walker, time: float, dt: float):
        st = self.stairs
        up = w.dir > 0
        # 규칙대로면 계단 구간에 로봇과 같이 있을 일이 없다. 그래도 가까이 있으면 서고, 오래 그러면 들어온 곳으로 물러난다
        if self._robot_on_stairs(w, STAIR_ROBOT_GAP):
            w.blocked += dt
            if w.blocked > 3.0 and w.after != "retreat":
                done = w.path[:w.seg][::-1]
                w.path = np.vstack([done, done[-1:]]) if len(done) else np.array([[w.x, w.y, w.z]])
                w.seg, w.after = 0, "retreat"
                w.dir = -w.dir                           # 잠깐 거꾸로 걷는다 (앞사람 판정이 방향을 본다)
            if w.after != "retreat":
                return
        else:
            w.blocked = 0.0
        # 같은 방향으로 가는 앞사람과 거리를 둔다
        for o in self.walkers:
            if o is not w and o.mode == "stairs" and o.section == w.section and o.dir == w.dir and \
                    0.0 < o.progress - w.progress < FOLLOW_GAP:
                return
        speed = STAIR_UP if w.dir > 0 else STAIR_DOWN
        if self._advance(w, speed, dt):
            w.section = 0
            if w.after == "retreat":                     # 들어온 층으로 되돌아왔다
                w.dir = -w.dir
                w.after = ""
                self._to_queue(w)
                return
            w.level += 1 if up else -1
            last = w.level == (self.cfg.roof_level if up else 1)
            if last:
                w.mode = "leave"
                self._finish(w)
            elif self._go(w, st.gate(up), "gate"):
                w.mode = "to_gate"
            else:
                w.mode = "to_gate"                       # 길을 못 찾으면 다음 틱들에 다시 찾는다
        else:
            w.progress += speed * dt

    # --- 모두의 한 틱 --------------------------------------------------------------
    def update(self, data: mujoco.MjData):
        """물리 스텝마다 부른다. 50 Hz 로 사람을 움직이고 mocap 자세를 쓴다."""
        if data.time < self.next - 1e-9:
            return
        dt = TICK
        self.next += TICK
        if data.time > self.next:
            self.next = data.time + TICK
        self._watch_robots(data)
        for w in self.walkers:
            self._step(w, float(data.time), dt)
            w.moved = w.v > 0.05
            target = 1.0 if w.moved else 0.0
            w.amp += float(np.clip(target - w.amp, -4.0 * dt, 4.0 * dt))
            w.phase += (max(w.v, 0.5 * w.amp) / STRIDE) * 2.0 * math.pi * dt
        self._write(data)
        self._measure(data)

    def _write(self, data: mujoco.MjData):
        """사람들의 자세를 mocap body 에 쓴다: 몸통은 그대로, 팔다리는 관절 자리에서 앞뒤로 흔든다."""
        if not self.walkers:
            return
        ws = self.walkers
        pos = np.array([(w.x, w.y, w.z) for w in ws])
        yaw = np.array([w.yaw for w in ws])
        amp = np.array([w.amp for w in ws])
        phase = np.array([w.phase for w in ws])
        wave = np.array([w.wave for w in ws])
        c, s = np.cos(yaw), np.sin(yaw)
        cz, sz = np.cos(yaw / 2), np.sin(yaw / 2)
        zero = np.zeros(len(ws))
        swing = np.sin(phase)
        bob = 0.015 * amp * np.abs(np.cos(phase))
        data.mocap_pos[self._torso] = pos + np.column_stack([zero, zero, bob])
        data.mocap_quat[self._torso] = np.column_stack([cz, zero, zero, sz])
        t = float(data.time)
        for limb, sign, size in (("leg_l", 1.0, 0.5), ("leg_r", -1.0, 0.5), ("arm_l", -1.0, 0.4), ("arm_r", 1.0, 0.4)):
            ox, oy, oz = LIMBS[limb]
            pivot = pos + np.column_stack([c * ox - s * oy, s * ox + c * oy, np.full(len(ws), oz) + bob])
            pitch = sign * size * amp * swing
            if limb == "arm_r":                          # 옥상에서 손을 흔든다
                pitch = np.where(wave, -2.5 + 0.35 * np.sin(4.0 * t + phase), pitch)
            cy, sy = np.cos(pitch / 2), np.sin(pitch / 2)
            data.mocap_pos[self._limb[limb]] = pivot
            data.mocap_quat[self._limb[limb]] = np.column_stack([cz * cy, -sz * sy, cz * sy, sz * cy])

    def _measure(self, data: mujoco.MjData):
        """로봇과 사람이 닿았는지, 얼마나 가까웠는지 적어 둔다."""
        m, t = self.model, float(data.time)
        if data.ncon:
            pair = data.contact.geom[:data.ncon]
            b1, b2 = m.geom_bodyid[pair[:, 0]], m.geom_bodyid[pair[:, 1]]
            for a, b in ((b1, b2), (b2, b1)):
                for k in np.nonzero(self.is_person[a] & (self.robot_of[b] >= 0))[0]:
                    key = (int(self.robot_of[b[k]]), int(self.person_of[a[k]]))
                    if t - self._touching.get(key, -1e9) > 2.0:
                        self.contacts.append((t, *key))
                    self._touching[key] = t
        if len(self._upright_body):
            p = data.xpos[self._upright_body]
            for k, b in enumerate(self.robot_bodies):
                r = data.xpos[b]
                same = np.abs(p[:, 2] - (r[2] - 0.3)) < 0.8
                if same.any():
                    d = np.hypot(p[:, 0] - r[0], p[:, 1] - r[1])
                    d[~same] = np.inf
                    i = int(np.argmin(d))
                    if d[i] < self.closest[0]:
                        self.closest = (float(d[i]), t, k, int(self._upright[i]))


def _gap(line: np.ndarray, x: float, y: float) -> float:
    """점 (x, y) 에서 꺾은선 line (k, 2) 까지의 거리."""
    p = np.array([x, y])
    if len(line) < 2:
        return float(np.hypot(*(line[0] - p)))
    a, b = line[:-1], line[1:]
    ab = b - a
    t = np.clip(((p - a) * ab).sum(1) / np.maximum((ab * ab).sum(1), 1e-12), 0.0, 1.0)
    return float(np.hypot(*(a + ab * t[:, None] - p).T).min())


def _turn(yaw: float, target: float, step: float) -> float:
    err = (target - yaw + math.pi) % (2 * math.pi) - math.pi
    return yaw + float(np.clip(err, -step, step))
