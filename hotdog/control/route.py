"""계단 오르내리기용 경로와 경로 따라가기 (보행 정책에 속도 명령을 준다).

건물 계단은 U자형이다. 한 층을 오르려면 A 구간(+x 로 오름) → 계단참에서 왼쪽으로 돌아 B 구간 줄로 옮김
→ B 구간(-x 로 오름) 으로 윗층에 닿는다. 윗층에서 다시 A 구간 입구로 가려면 가운데 벽 서쪽 끝을 돌아간다.
"""

from __future__ import annotations

import math

import numpy as np

from ..world.building import BuildingConfig


def stair_points(cfg: BuildingConfig) -> dict[str, tuple[float, float]]:
    xa = cfg.stair_x0
    x_land = xa + cfg.flight_run
    mid_a, mid_b = sum(cfg.lane_a) / 2, sum(cfg.lane_b) / 2
    xl = (x_land + cfg.size_x) / 2               # 계단참 가운데
    return {"a_foot": (xa - 0.9, mid_a), "a_top": (xl, mid_a), "b_top": (xl, mid_b), "b_foot": (xa - 0.9, mid_b)}


def stair_route(cfg: BuildingConfig, start_floor: int, end_floor: int) -> list[tuple[float, float]]:
    """start_floor 계단 앞에서 end_floor 계단 앞까지 지나갈 점들 (오르기/내리기 모두)."""
    p = stair_points(cfg)
    pts: list[tuple[float, float]] = []
    if end_floor > start_floor:
        for _ in range(start_floor, end_floor):
            pts += [p["a_foot"], p["a_top"], p["b_top"], p["b_foot"]]
    else:
        for _ in range(end_floor, start_floor):
            pts += [p["b_foot"], p["b_top"], p["a_top"], p["a_foot"]]
    return pts


class RouteFollower:
    """점들을 차례로 따라가는 속도 명령 (C++ 의 PathFollower::update_waypoints 와 같다).

    점을 곧장 바라보지 않고 앞 점과 잇는 선 위에서 lookahead 앞을 바라본다. 그래야 계단참에서 돈 뒤 계단 구간의
    가운데로 돌아온다. 방향이 많이 틀어져 있으면 제자리에서 먼저 돌고, 걸을 때는 늘 제 속도다.
    """

    def __init__(self, points, speed: float = 0.7, reach: float = 0.25, turn: float = 0.35, lookahead: float = 0.6):
        self.points = [np.asarray(p, dtype=float) for p in points]
        self.speed, self.reach, self.turn, self.lookahead = speed, reach, turn, lookahead
        self.index = 0
        self.start: np.ndarray | None = None

    @property
    def done(self) -> bool:
        return self.index >= len(self.points)

    def _segment(self, i: int):
        a = self.points[i - 1] if i > 0 else self.start
        seg = self.points[i] - a
        return a, seg, float(np.linalg.norm(seg))

    def _passed(self, i: int, p: np.ndarray) -> bool:
        if np.linalg.norm(self.points[i] - p) < self.reach:
            return True
        a, seg, length = self._segment(i)
        return length > 1e-6 and float((p - a) @ seg) / length >= length

    def command(self, pos: np.ndarray, yaw: float) -> np.ndarray:
        p = np.asarray(pos[:2], dtype=float)
        if self.start is None:
            self.start = p.copy()
        while not self.done and self._passed(self.index, p):
            self.index += 1
        if self.done:
            return np.zeros(3)
        a, seg, length = self._segment(self.index)
        target = self.points[self.index]
        if length > 1e-6:
            u = seg / length
            t = float(np.clip((p - a) @ u, 0.0, length))
            target = a + u * min(length, t + self.lookahead)
        d = target - p
        err = math.remainder(math.atan2(d[1], d[0]) - yaw, math.tau)
        wz = float(np.clip(2.0 * err, -1.0, 1.0))
        # 서 있거나 제 속도로 가거나 둘 중 하나. 방향 오차만큼 속도를 줄이면 느린 명령에서 서 버리던 예전 보행 정책이
        # 계단 첫 단에서 멈췄다
        vx = 0.0 if abs(err) > self.turn else self.speed
        return np.array([vx, 0.0, wz])
