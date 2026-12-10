"""층마다 로봇이 들러서 둘러볼 곳.

방은 문 안쪽으로 조금 들어간 자리, 로비는 두 군데다. 순서는 C++ 쪽(visit_order)이 정한다.
가구나 사람 때문에 그 자리에 설 수 없으면 C++ 쪽이 가까운 빈 자리로 옮기거나 건너뛴다.
"""

from __future__ import annotations

from ..world.building import BuildingConfig

DOOR_INSIDE = 1.3        # 문에서 방 안쪽으로 들어가는 거리 (m)


def floor_viewpoints(cfg: BuildingConfig, floor: int) -> list[tuple[float, float, bool]]:
    """(x, y, 제자리에서 둘러볼지) 들."""
    del floor                      # 모든 층이 같은 방 배치를 쓴다
    rooms = cfg.rooms()
    pts = []
    for name, (x0, x1, y0, y1) in rooms.items():
        if name[0] == "S" and name[1:].isdigit():       # 남쪽 방: 문이 북쪽 벽에 있다
            pts.append(((x0 + x1) / 2, y1 - DOOR_INSIDE, True))
        elif name[0] == "N" and name[1:].isdigit():
            pts.append(((x0 + x1) / 2, y0 + DOOR_INSIDE, True))
    x0, x1, y0, y1 = rooms["lobby"]
    xc = (x0 + x1) / 2
    pts.append((xc, y0 + 0.27 * (y1 - y0), True))
    pts.append((xc, y0 + 0.72 * (y1 - y0), True))
    return pts
