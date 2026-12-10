"""3층 건물 MJCF 생성기.

좌표계 (m): 건물 내부는 x 0~size_x, y 0~size_y, n층 바닥 윗면은 z = (n-1) * floor_height.
계단실은 북동쪽 모서리에 있는 ㄷ자(U자) 계단이다.

    y
    ^   +--------+--------+--------+---------+------------------+
    |   |   N1   |   N2   |   N3   |  계단   | B: 내려오는 쪽 ← |
    |   |        |        |        |  앞     | A: 올라가는 쪽 → |
    |   +--  ----+--  ----+--  ----+         +------------------+
    |   |           복도                          로비           |
    |   +--  ----+--  ----+--  ----+                             |
    |   |   S1   |   S2   |   S3                                 |
    |   +--------+--------+--------+--------[ 출입구 ]-----------+--> x

한 층을 올라가려면 A 구간(+x 방향)으로 반 층, 계단참에서 돌아서 B 구간(-x 방향)으로 반 층을 오른다.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field


@dataclass
class BuildingConfig:
    floors: int = 3
    size_x: float = 24.0
    size_y: float = 14.0
    floor_height: float = 2.7      # 층고 (바닥 윗면 ~ 윗층 바닥 윗면)
    slab: float = 0.2              # 바닥 슬래브 두께
    wall: float = 0.15             # 외벽 두께
    partition: float = 0.1         # 내벽 두께
    door_width: float = 1.1
    door_height: float = 2.1

    # 계단: 층고 = 2 * risers_per_flight * (단 높이)
    risers_per_flight: int = 9
    tread: float = 0.28            # 디딤판 깊이
    flight_width: float = 1.3      # 계단 폭
    stair_gap: float = 0.1         # 두 구간 사이 가운데 벽 두께
    landing_depth: float = 1.5     # 계단참 깊이
    step_thickness: float = 0.3

    # 방 배치
    rooms_per_side: int = 3        # 복도 남/북쪽에 나란히 있는 방 수
    room_depth: float = 5.5        # 남/북 방의 y 방향 깊이
    room_width: float = 5.6        # 방 하나의 x 방향 폭
    entrance: tuple[float, float] = (19.6, 21.2)   # 1층 남쪽 벽 출입구 x 범위

    @property
    def riser(self) -> float:
        return self.floor_height / (2 * self.risers_per_flight)

    @property
    def stair_w(self) -> float:
        return 2 * self.flight_width + self.stair_gap

    @property
    def flight_run(self) -> float:
        return (self.risers_per_flight - 1) * self.tread

    @property
    def stair_x0(self) -> float:
        """계단 첫 단이 시작하는 x (계단실 구멍의 서쪽 끝)."""
        return self.size_x - self.landing_depth - self.flight_run

    @property
    def stair_y0(self) -> float:
        return self.size_y - self.stair_w

    @property
    def lane_a(self) -> tuple[float, float]:
        """올라가는 구간(A)의 y 범위."""
        return (self.stair_y0, self.stair_y0 + self.flight_width)

    @property
    def lane_b(self) -> tuple[float, float]:
        """윗층에 도착하는 구간(B)의 y 범위."""
        return (self.size_y - self.flight_width, self.size_y)

    def floor_z(self, floor: int) -> float:
        """floor 층(1부터) 바닥 윗면 높이."""
        return (floor - 1) * self.floor_height

    @property
    def rooms_x1(self) -> float:
        """방들이 끝나고 로비가 시작하는 x."""
        return self.rooms_per_side * self.room_width

    def rooms(self) -> dict[str, tuple[float, float, float, float]]:
        """방 이름 -> (x0, x1, y0, y1). 모든 층이 같은 배치."""
        rw, rd, n = self.room_width, self.room_depth, self.rooms_per_side
        out = {}
        for k in range(n):
            out[f"S{k + 1}"] = (k * rw, (k + 1) * rw, 0.0, rd)
            out[f"N{k + 1}"] = (k * rw, (k + 1) * rw, self.size_y - rd, self.size_y)
        out["corridor"] = (0.0, n * rw, rd, self.size_y - rd)
        out["lobby"] = (n * rw, self.size_x, 0.0, self.stair_y0 - self.partition)
        out["stair_front"] = (n * rw, self.stair_x0, self.stair_y0, self.size_y)
        return out


@dataclass
class _Xml:
    lines: list[str] = field(default_factory=list)
    count: int = 0

    def box(self, name, x0, x1, y0, y1, z0, z1, material, cls="structure"):
        if x1 - x0 <= 1e-6 or y1 - y0 <= 1e-6 or z1 - z0 <= 1e-6:
            return
        self.count += 1
        pos = ((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2)
        size = ((x1 - x0) / 2, (y1 - y0) / 2, (z1 - z0) / 2)
        self.lines.append(
            f'<geom name="{name}" class="{cls}" type="box" material="{material}" '
            f'pos="{pos[0]:.4f} {pos[1]:.4f} {pos[2]:.4f}" '
            f'size="{size[0]:.4f} {size[1]:.4f} {size[2]:.4f}"/>'
        )

    def wall_along_x(self, name, y0, y1, x0, x1, z0, z1, material, gaps=(), door_h=2.1):
        """x 방향으로 뻗은 벽. gaps = [(xa, xb), ...] 는 문 구멍(위에 인방을 둔다)."""
        cur, k = x0, 0
        for a, b in sorted(gaps):
            self.box(f"{name}_{k}", cur, a, y0, y1, z0, z1, material)
            self.box(f"{name}_lintel{k}", a, b, y0, y1, z0 + door_h, z1, material)
            cur, k = b, k + 1
        self.box(f"{name}_{k}", cur, x1, y0, y1, z0, z1, material)

    def wall_along_y(self, name, x0, x1, y0, y1, z0, z1, material, gaps=(), door_h=2.1):
        cur, k = y0, 0
        for a, b in sorted(gaps):
            self.box(f"{name}_{k}", x0, x1, cur, a, z0, z1, material)
            self.box(f"{name}_lintel{k}", x0, x1, a, b, z0 + door_h, z1, material)
            cur, k = b, k + 1
        self.box(f"{name}_{k}", x0, x1, cur, y1, z0, z1, material)


def building_geoms(cfg: BuildingConfig) -> str:
    """worldbody 안에 들어갈 건물 geom 들."""
    x = _Xml()
    BX, BY, H = cfg.size_x, cfg.size_y, cfg.floor_height
    tw, tp = cfg.wall, cfg.partition
    top = cfg.floors * H
    xa, sy0 = cfg.stair_x0, cfg.stair_y0
    a0, a1 = cfg.lane_a
    b0, b1 = cfg.lane_b
    x_land = xa + cfg.flight_run          # 계단참이 시작하는 x
    rw, rd = cfg.room_width, cfg.room_depth
    dw = cfg.door_width

    # --- 바닥 ---------------------------------------------------------------
    # 1층은 지면(plane)을 그대로 밟고, 보이는 타일만 얹는다.
    x.box("floor1_tile", 0, BX, 0, BY, 0.0, 0.004, "floor", cls="visual")
    for f in range(2, cfg.floors + 1):
        z = cfg.floor_z(f)
        x.box(f"floor{f}_west", 0, xa, 0, BY, z - cfg.slab, z, "floor")
        x.box(f"floor{f}_east", xa, BX, 0, sy0, z - cfg.slab, z, "floor")
    # 지붕: 위에서 들여다볼 수 있게 반투명
    x.box("roof", -tw, BX + tw, -tw, BY + tw, top - 0.05, top + 0.1, "glass")

    # --- 외벽 ---------------------------------------------------------------
    x.box("wall_west", -tw, 0, -tw, BY + tw, 0, top, "wall")
    x.box("wall_east", BX, BX + tw, -tw, BY + tw, 0, top, "wall")
    x.box("wall_north", 0, BX, BY, BY + tw, 0, top, "wall")
    # 남쪽 벽은 안이 보이도록 유리. 1층에만 출입구.
    x.wall_along_x("wall_south_1f", -tw, 0, 0, BX, 0, H, "glass",
                   gaps=[cfg.entrance], door_h=cfg.door_height)
    x.box("wall_south_upper", 0, BX, -tw, 0, H, top, "glass")

    # --- 계단실 -------------------------------------------------------------
    # 계단실과 로비 사이 벽 (건물 전체 높이)
    x.box("stairwell_wall", xa, BX, sy0 - tp, sy0, 0, top, "wall")
    # A/B 구간 사이 가운데 벽: 꼭대기 층에서는 난간 높이까지
    x.box("stair_divider", xa, x_land, a1, b0, 0, cfg.floor_z(cfg.floors) + 1.0, "wall")
    # 꼭대기 층은 더 올라갈 계단이 없으므로 A 구간 입구를 난간으로 막는다
    zt = cfg.floor_z(cfg.floors)
    x.box("top_railing", xa, xa + 0.08, a0, a1, zt, zt + 1.0, "rail")

    r, t, n = cfg.riser, cfg.tread, cfg.risers_per_flight
    th = cfg.step_thickness
    for f in range(1, cfg.floors):
        z0 = cfg.floor_z(f)
        for i in range(1, n):            # A 구간: +x 로 올라간다
            ztop = z0 + i * r
            x.box(f"stair{f}_a{i}", xa + (i - 1) * t, xa + i * t, a0, a1,
                  ztop - th, ztop, "stair")
        zl = z0 + n * r                  # 계단참
        x.box(f"stair{f}_landing", x_land, BX, sy0, BY, zl - cfg.slab, zl, "stair")
        for j in range(1, n):            # B 구간: -x 로 올라간다
            ztop = zl + j * r
            x.box(f"stair{f}_b{j}", x_land - j * t, x_land - (j - 1) * t, b0, b1,
                  ztop - th, ztop, "stair")

    # --- 내벽 (층마다 같은 배치) ---------------------------------------------
    nr, xr = cfg.rooms_per_side, cfg.rooms_x1
    doors = [((k + 0.5) * rw - dw / 2, (k + 0.5) * rw + dw / 2) for k in range(nr)]
    for f in range(1, cfg.floors + 1):
        z0 = cfg.floor_z(f)
        z1 = z0 + H - cfg.slab
        p = f"f{f}_"
        # 복도 양쪽 벽 (방마다 문 하나)
        x.wall_along_x(p + "wall_s", rd - tp, rd, 0, xr, z0, z1, "partition",
                       gaps=doors, door_h=cfg.door_height)
        x.wall_along_x(p + "wall_n", BY - rd, BY - rd + tp, 0, xr, z0, z1, "partition",
                       gaps=doors, door_h=cfg.door_height)
        # 방 사이 벽
        for k in range(1, nr):
            x.box(f"{p}wall_s_mid{k}", k * rw - tp / 2, k * rw + tp / 2, 0, rd - tp, z0, z1, "partition")
            x.box(f"{p}wall_n_mid{k}", k * rw - tp / 2, k * rw + tp / 2, BY - rd + tp, BY, z0, z1, "partition")
        # 방과 로비/계단 앞 사이 벽. 남쪽 끝 방은 로비 쪽으로도 문이 있다.
        x.wall_along_y(p + "wall_s_east", xr - tp, xr, 0, rd, z0, z1, "partition",
                       gaps=[(rd / 2 - dw / 2, rd / 2 + dw / 2)], door_h=cfg.door_height)
        x.box(p + "wall_n_east", xr - tp, xr, BY - rd, BY, z0, z1, "partition")

    return "\n    ".join(x.lines)


ASSETS = """
    <texture type="skybox" builtin="gradient" rgb1="0.35 0.38 0.45" rgb2="0.05 0.05 0.08" width="512" height="3072"/>
    <texture type="2d" name="asphalt" builtin="flat" mark="random" random="0.02" rgb1="0.20 0.21 0.23"
             markrgb="0.3 0.3 0.32" width="512" height="512"/>
    <material name="ground" texture="asphalt" texuniform="true" texrepeat="0.5 0.5"/>
    <material name="floor" rgba="0.72 0.70 0.66 1"/>
    <material name="wall" rgba="0.80 0.78 0.74 1"/>
    <material name="partition" rgba="0.86 0.86 0.84 1"/>
    <material name="stair" rgba="0.55 0.57 0.62 1"/>
    <material name="rail" rgba="0.25 0.25 0.28 1"/>
    <material name="glass" rgba="0.6 0.8 0.9 0.12"/>
"""

DEFAULTS = """
    <default class="structure">
      <geom contype="1" conaffinity="1" friction="1.0" group="0"/>
    </default>
    <default class="visual">
      <geom contype="0" conaffinity="0" group="1"/>
    </default>
"""


def building_lights(cfg: BuildingConfig) -> str:
    out = ['<light name="sun" directional="true" pos="0 0 30" dir="0.3 0.4 -1" '
           'diffuse="0.7 0.7 0.7" ambient="0.25 0.25 0.25" castshadow="true"/>']
    for f in range(1, cfg.floors + 1):
        z = cfg.floor_z(f) + cfg.floor_height - cfg.slab - 0.1
        for k, fx in enumerate((0.25, 0.75)):
            out.append(
                f'<light name="lamp_f{f}_{k}" pos="{cfg.size_x * fx} {cfg.size_y / 2} {z:.3f}" dir="0 0 -1" '
                f'diffuse="0.4 0.4 0.38" attenuation="1 0.01 0.004" castshadow="false"/>'
            )
    return "\n    ".join(out)


def look_at_camera(name: str, pos, target, fovy: float = 45.0) -> str:
    """pos 에서 target 을 바라보는 고정 카메라."""
    fwd = [t - p for p, t in zip(pos, target)]
    n = math.sqrt(sum(v * v for v in fwd))
    fwd = [v / n for v in fwd]
    right = [fwd[1], -fwd[0], 0.0]                       # fwd x (0, 0, 1)
    n = math.hypot(right[0], right[1])
    right = [v / n for v in right]
    up = [right[1] * fwd[2] - right[2] * fwd[1],
          right[2] * fwd[0] - right[0] * fwd[2],
          right[0] * fwd[1] - right[1] * fwd[0]]
    axes = " ".join(f"{v:.4f}" for v in right + up)
    return (f'<camera name="{name}" pos="{pos[0]:.3f} {pos[1]:.3f} {pos[2]:.3f}" '
            f'xyaxes="{axes}" fovy="{fovy}"/>')


def building_xml(cfg: BuildingConfig | None = None, extra_worldbody: str = "",
                 extra_asset: str = "") -> str:
    """건물만 들어 있는 완결된 MJCF 문자열."""
    cfg = cfg or BuildingConfig()
    cx, cy = cfg.size_x / 2, cfg.size_y / 2
    top = cfg.floors * cfg.floor_height
    return f"""<mujoco model="hotdog_building">
  <compiler angle="radian" autolimits="true"/>
  <option timestep="0.002" cone="elliptic" impratio="100"/>
  <visual>
    <global offwidth="1280" offheight="720" azimuth="-60" elevation="-25"/>
    <headlight diffuse="0.35 0.35 0.35" ambient="0.3 0.3 0.3" specular="0 0 0"/>
    <quality shadowsize="4096"/>
    <map znear="0.003" zfar="10"/>
  </visual>
  <statistic center="{cx} {cy} {cfg.floors * cfg.floor_height / 2}" extent="{max(cfg.size_x, cfg.size_y) * 1.3}"/>
  <default>{DEFAULTS}  </default>
  <asset>{ASSETS}{extra_asset}  </asset>
  <worldbody>
    <geom name="ground" type="plane" pos="{cx} {cy} 0" size="70 70 0.1" material="ground" friction="1.0"/>
    {building_lights(cfg)}
    {look_at_camera("overview", (cfg.size_x * 1.05, -17.5, top + 7), (cx + 0.5, cy - 4, top * 0.3), fovy=55)}
    {building_geoms(cfg)}
    {extra_worldbody}
  </worldbody>
</mujoco>
"""
