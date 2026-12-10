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
    """점들을 차례로 따라가는 속도 명령. 방향이 많이 틀어져 있으면 제자리에서 먼저 돈다."""

    def __init__(self, points, speed: float = 0.6, reach: float = 0.35):
        self.points = [np.asarray(p, dtype=float) for p in points]
        self.speed, self.reach = speed, reach
        self.index = 0

    @property
    def done(self) -> bool:
        return self.index >= len(self.points)

    def command(self, pos: np.ndarray, yaw: float) -> np.ndarray:
        while not self.done and np.linalg.norm(self.points[self.index] - pos[:2]) < self.reach:
            self.index += 1
        if self.done:
            return np.zeros(3)
        d = self.points[self.index] - pos[:2]
        err = math.remainder(math.atan2(d[1], d[0]) - yaw, math.tau)
        wz = float(np.clip(2.0 * err, -1.0, 1.0))
        vx = 0.0 if abs(err) > 0.5 else self.speed * math.cos(err)
        return np.array([vx, 0.0, wz])
