"""건물 MJCF 생성기 (10개 층 + 옥상).

좌표계 (m): 건물 내부는 x 0~size_x, y 0~size_y, n층 바닥 윗면은 z = (n-1) * floor_height.
옥상(PH층)은 floors + 1 번째 층으로 센다 (roof_level). 계단실은 북동쪽 모서리에 있는 ㄷ자(U자) 계단이고
옥상까지 이어진다. 옥상에는 계단실을 덮는 옥탑이 있고, 계단을 다 올라오면 서쪽 문으로 옥상 바닥에 나온다.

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

from .materials import EXPOSURE, RENDER_CUSTOM, SKY_INTENSITY, SUN_DIR, SUN_INTENSITY, material_assets
from .textures import TEXTURE_DIR


@dataclass
class BuildingConfig:
    floors: int = 10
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

    # 옥상
    parapet: float = 1.1           # 옥상 둘레 난간 벽 높이
    penthouse: float = 2.5         # 옥탑(계단실 지붕)의 안쪽 높이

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
        """floor 층(1부터) 바닥 윗면 높이. 옥상은 roof_level 층이다."""
        return (floor - 1) * self.floor_height

    @property
    def roof_level(self) -> int:
        """옥상(PH층)을 층 번호로 센 것."""
        return self.floors + 1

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

    def box(self, name, x0, x1, y0, y1, z0, z1, material, cls="structure", face=None):
        """축에 나란한 상자. face="x"/"y" 는 그 방향이 법선인 벽이라는 뜻이다.

        벽은 로컬 z 가 법선이 되도록 돌려서 만든다. 텍스처가 상자의 로컬 xy 평면에 투영되므로
        이렇게 해야 벽면에 무늬가 실제 크기로 입혀진다 (충돌 모양은 같다).
        """
        if x1 - x0 <= 1e-6 or y1 - y0 <= 1e-6 or z1 - z0 <= 1e-6:
            return
        self.count += 1
        pos = ((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2)
        hx, hy, hz = (x1 - x0) / 2, (y1 - y0) / 2, (z1 - z0) / 2
        if face == "x":                     # 로컬 (x, y, z) -> 세계 (y, z, x)
            size, quat = (hy, hz, hx), ' quat="0.5 0.5 0.5 0.5"'
        elif face == "y":                   # 로컬 (x, y, z) -> 세계 (x, z, -y)
            size, quat = (hx, hz, hy), ' quat="0.70711 0.70711 0 0"'
        else:
            size, quat = (hx, hy, hz), ""
        self.lines.append(
            f'<geom name="{name}" class="{cls}" type="box" material="{material}" '
            f'pos="{pos[0]:.4f} {pos[1]:.4f} {pos[2]:.4f}"{quat} '
            f'size="{size[0]:.4f} {size[1]:.4f} {size[2]:.4f}"/>'
        )

    def door_trim(self, name, axis, a, b, c0, c1, z0, door_h):
        """문틀. axis="x" 면 x 방향 벽의 [a, b] 구멍, 벽 두께 범위는 [c0, c1]."""
        w, e = 0.05, 0.012                  # 문틀 폭, 벽보다 튀어나오는 두께
        for k, (u0, u1, v0, v1) in enumerate((
                (a - w, a, z0, z0 + door_h), (b, b + w, z0, z0 + door_h),
                (a - w, b + w, z0 + door_h, z0 + door_h + w))):
            if axis == "x":
                self.box(f"{name}_trim{k}", u0, u1, c0 - e, c1 + e, v0, v1, "darkwood", cls="visual")
            else:
                self.box(f"{name}_trim{k}", c0 - e, c1 + e, u0, u1, v0, v1, "darkwood", cls="visual")

    def wall_along_x(self, name, y0, y1, x0, x1, z0, z1, material, gaps=(), door_h=2.1, trim=True):
        """x 방향으로 뻗은 벽. gaps = [(xa, xb), ...] 는 문 구멍(위에 인방을 둔다)."""
        cur, k = x0, 0
        for a, b in sorted(gaps):
            self.box(f"{name}_{k}", cur, a, y0, y1, z0, z1, material, face="y")
            self.box(f"{name}_lintel{k}", a, b, y0, y1, z0 + door_h, z1, material, face="y")
            if trim:
                self.door_trim(f"{name}_{k}", "x", a, b, y0, y1, z0, door_h)
            cur, k = b, k + 1
        self.box(f"{name}_{k}", cur, x1, y0, y1, z0, z1, material, face="y")

    def wall_along_y(self, name, x0, x1, y0, y1, z0, z1, material, gaps=(), door_h=2.1, trim=True):
        cur, k = y0, 0
        for a, b in sorted(gaps):
            self.box(f"{name}_{k}", x0, x1, cur, a, z0, z1, material, face="x")
            self.box(f"{name}_lintel{k}", x0, x1, a, b, z0 + door_h, z1, material, face="x")
            if trim:
                self.door_trim(f"{name}_{k}", "y", a, b, x0, x1, z0, door_h)
            cur, k = b, k + 1
        self.box(f"{name}_{k}", x0, x1, cur, y1, z0, z1, material, face="x")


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
    # 1층은 지면(plane)을 그대로 밟는다. 눈에 보이는 바닥재와 천장은 interior.py 가 얹는다.
    # 옥상 바닥도 같은 모양이다 (계단실 자리만 뚫려 있다).
    for f in range(2, cfg.roof_level + 1):
        z = cfg.floor_z(f)
        x.box(f"floor{f}_west", 0, xa, 0, BY, z - cfg.slab, z, "concrete")
        x.box(f"floor{f}_east", xa, BX, 0, sy0, z - cfg.slab, z, "concrete")
    # 옥상 둘레 난간 벽. 남쪽은 아래 유리벽을 이은 유리 난간이다. 북동쪽 모서리는 옥탑 벽이 대신한다
    pz = top + cfg.parapet
    x.box("parapet_w", -tw, 0, -tw, BY + tw, top, pz, "facade_panel", face="x")
    x.box("parapet_e", BX, BX + tw, -tw, sy0 - tp, top, pz, "facade_panel", face="x")
    x.box("parapet_n", 0, xa - tp, BY, BY + tw, top, pz, "facade_panel", face="y")
    x.box("parapet_s", 0, BX, -tw, 0, top, pz, "glass", face="y")
    x.box("parapet_s_rail", -tw, BX + tw, -tw - 0.02, 0.02, pz, pz + 0.06, "frame", cls="visual")
    for name, x0, x1, y0, y1 in (("w", -tw - 0.02, 0.02, -tw, BY + tw), ("e", BX - 0.02, BX + tw + 0.02, -tw, sy0 - tp),
                                 ("n", 0, xa - tp, BY - 0.02, BY + tw + 0.02)):
        x.box(f"parapet_{name}_cap", x0, x1, y0, y1, pz, pz + 0.05, "frame", cls="visual")

    # --- 외벽 ---------------------------------------------------------------
    x.box("wall_west", -tw, 0, -tw, BY + tw, 0, top, "facade_panel", face="x")
    x.box("wall_east", BX, BX + tw, -tw, BY + tw, 0, top, "facade_panel", face="x")
    x.box("wall_north", 0, BX, BY, BY + tw, 0, top, "facade_panel", face="y")
    # 외벽 안쪽 면은 실내 마감(석고)으로 덮는다
    li = 0.004
    x.box("lining_west", 0, li, 0, BY, 0, top - cfg.slab, "plaster", cls="visual", face="x")
    x.box("lining_east", BX - li, BX, 0, sy0 - tp, 0, top - cfg.slab, "plaster", cls="visual", face="x")
    x.box("lining_north", 0, xa, BY - li, BY, 0, top - cfg.slab, "plaster", cls="visual", face="y")
    # 남쪽 벽은 안이 보이도록 유리(커튼월). 1층에만 출입구.
    x.wall_along_x("wall_south_1f", -tw, 0, 0, BX, 0, H, "glass",
                   gaps=[cfg.entrance], door_h=cfg.door_height, trim=False)
    x.box("wall_south_upper", 0, BX, -tw, 0, H, top, "glass", face="y")
    e0, e1 = cfg.entrance
    n_mull = 10
    for k in range(n_mull + 1):                            # 세로 창틀
        xm = BX * k / n_mull
        zb = cfg.door_height if e0 - 0.05 < xm < e1 + 0.05 else 0
        x.box(f"mullion{k}", xm - 0.04, xm + 0.04, -tw - 0.03, 0.01, zb, pz, "frame", cls="visual")
    for f in range(1, cfg.floors + 1):                     # 층 사이 띠 (슬래브 옆면을 가린다)
        z = cfg.floor_z(f) + H
        x.box(f"spandrel{f}", 0, BX, -tw - 0.035, 0.012, z - cfg.slab - 0.05, min(z + 0.05, top + 0.1),
              "frame", cls="visual")
    x.box("plinth_l", 0, e0, -tw - 0.035, 0.012, 0, 0.12, "frame", cls="visual")
    x.box("plinth_r", e1, BX, -tw - 0.035, 0.012, 0, 0.12, "frame", cls="visual")
    for k, xm in enumerate((e0, e1)):                      # 출입구 문틀
        x.box(f"entrance_post{k}", xm - 0.05, xm + 0.05, -tw - 0.04, 0.02, 0, cfg.door_height + 0.08,
              "frame", cls="visual")
    x.box("entrance_head", e0 - 0.05, e1 + 0.05, -tw - 0.04, 0.02, cfg.door_height, cfg.door_height + 0.08,
          "frame", cls="visual")
    x.box("canopy", e0 - 0.6, e1 + 0.6, -tw - 1.4, -tw, cfg.door_height + 0.25, cfg.door_height + 0.37,
          "frame", cls="visual")

    # --- 계단실 -------------------------------------------------------------
    # 옥탑: 계단실을 옥상 위로 한 층 더 올려 지붕을 덮는다. 서쪽 벽의 B 구간 자리에 옥상으로 나가는 문이 있다.
    ph = top + cfg.penthouse
    # 계단실과 로비 사이 벽 (건물 전체 높이 + 옥탑)
    x.box("stairwell_wall", xa, BX, sy0 - tp, sy0, 0, ph, "plaster", face="y")
    # A/B 구간 사이 가운데 벽: 옥상에서는 난간 높이까지
    x.box("stair_divider", xa, x_land, a1, b0, 0, top + 1.0, "plaster", face="y")
    # 옥상에서는 더 올라갈 계단이 없다. A 구간 자리는 아래로 뚫린 구멍이라 옥탑 서쪽 벽이 막는다
    x.box("penthouse_west", xa - tp, xa, sy0 - tp, b0, top, ph, "facade_panel", face="x")
    x.box("penthouse_door_head", xa - tp, xa, b0, BY, top + cfg.door_height, ph, "facade_panel", face="x")
    x.box("penthouse_east", BX, BX + tw, sy0 - tp, BY + tw, top, ph, "facade_panel", face="x")
    x.box("penthouse_north", xa - tp, BX, BY, BY + tw, top, ph, "facade_panel", face="y")
    x.box("penthouse_roof", xa - tp - 0.15, BX + tw + 0.15, sy0 - tp - 0.15, BY + tw + 0.15, ph, ph + 0.15, "concrete")
    x.box("penthouse_lining_e", BX - li, BX, sy0, BY, 0, ph, "plaster", cls="visual", face="x")
    x.box("penthouse_lining_n", xa, BX, BY - li, BY, 0, ph, "plaster", cls="visual", face="y")
    x.door_trim("penthouse_door", "y", b0, BY - 0.02, xa - tp, xa, top, cfg.door_height)

    r, t, n = cfg.riser, cfg.tread, cfg.risers_per_flight
    th = cfg.step_thickness
    for f in range(1, cfg.roof_level):   # 꼭대기 층에서 옥상으로 오르는 계단까지
        z0 = cfg.floor_z(f)
        for i in range(1, n):            # A 구간: +x 로 올라간다
            ztop = z0 + i * r
            x.box(f"stair{f}_a{i}", xa + (i - 1) * t, xa + i * t, a0, a1,
                  ztop - th, ztop, "concrete")
        zl = z0 + n * r                  # 계단참
        x.box(f"stair{f}_landing", x_land, BX, sy0, BY, zl - cfg.slab, zl, "concrete")
        for j in range(1, n):            # B 구간: -x 로 올라간다
            ztop = zl + j * r
            x.box(f"stair{f}_b{j}", x_land - j * t, x_land - (j - 1) * t, b0, b1,
                  ztop - th, ztop, "concrete")

    # --- 내벽 (층마다 같은 배치) ---------------------------------------------
    nr, xr = cfg.rooms_per_side, cfg.rooms_x1
    doors = [((k + 0.5) * rw - dw / 2, (k + 0.5) * rw + dw / 2) for k in range(nr)]
    for f in range(1, cfg.floors + 1):
        z0 = cfg.floor_z(f)
        z1 = z0 + H - cfg.slab
        p = f"f{f}_"
        # 복도 양쪽 벽 (방마다 문 하나)
        x.wall_along_x(p + "wall_s", rd - tp, rd, 0, xr, z0, z1, "plaster",
                       gaps=doors, door_h=cfg.door_height)
        x.wall_along_x(p + "wall_n", BY - rd, BY - rd + tp, 0, xr, z0, z1, "plaster",
                       gaps=doors, door_h=cfg.door_height)
        # 방 사이 벽
        for k in range(1, nr):
            x.box(f"{p}wall_s_mid{k}", k * rw - tp / 2, k * rw + tp / 2, 0, rd - tp, z0, z1, "plaster", face="x")
            x.box(f"{p}wall_n_mid{k}", k * rw - tp / 2, k * rw + tp / 2, BY - rd + tp, BY, z0, z1, "plaster", face="x")
        # 방과 로비/계단 앞 사이 벽. 남쪽 끝 방은 로비 쪽으로도 문이 있다.
        x.wall_along_y(p + "wall_s_east", xr - tp, xr, 0, rd, z0, z1, "plaster",
                       gaps=[(rd / 2 - dw / 2, rd / 2 + dw / 2)], door_h=cfg.door_height)
        x.box(p + "wall_n_east", xr - tp, xr, BY - rd, BY, z0, z1, "plaster", face="x")

    return "\n    ".join(x.lines)


DEFAULTS = """
    <default class="structure">
      <geom contype="1" conaffinity="1" friction="1.0" group="0"/>
    </default>
    <default class="visual">
      <geom contype="0" conaffinity="0" group="1"/>
    </default>
"""


def building_lights(cfg: BuildingConfig) -> str:
    """하늘빛과 한낮의 해 (남서쪽 하늘, 유리벽인 남쪽 면을 비춘다). 실내등은 interior.py, 불빛은 hazards.py 가 만든다."""
    return (f'<light name="sky" type="image" texture="sky" intensity="{SKY_INTENSITY}"/>\n    '
            f'<light name="sun" type="directional" pos="0 0 60" dir="{SUN_DIR[0]} {SUN_DIR[1]} {SUN_DIR[2]}" '
            f'diffuse="1.0 0.97 0.9" ambient="0.25 0.25 0.25" intensity="{SUN_INTENSITY}" castshadow="true"/>')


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
                 extra_asset: str = "", exposure: float = EXPOSURE) -> str:
    """건물만 들어 있는 완결된 MJCF 문자열."""
    cfg = cfg or BuildingConfig()
    cx, cy = cfg.size_x / 2, cfg.size_y / 2
    top = cfg.floors * cfg.floor_height
    return f"""<mujoco model="hotdog_building">
  <compiler angle="radian" autolimits="true" texturedir="{TEXTURE_DIR}"/>
  <option timestep="0.002" integrator="implicitfast" cone="elliptic" impratio="100">
    <flag sleep="enable"/>
  </option>
  <visual>
    <global offwidth="1280" offheight="720" azimuth="-60" elevation="-25"/>
    <headlight diffuse="0.35 0.35 0.35" ambient="0.3 0.3 0.3" specular="0 0 0"/>
    <quality shadowsize="4096"/>
    <map znear="0.003" zfar="10"/>
  </visual>
  <statistic center="{cx} {cy} {cfg.floors * cfg.floor_height / 2}" extent="{max(cfg.size_x, cfg.size_y) * 1.3}"/>
  <custom>{RENDER_CUSTOM.format(exposure=exposure)}  </custom>
  <default>{DEFAULTS}  </default>
  <asset>
    {material_assets()}{extra_asset}  </asset>
  <worldbody>
    <geom name="ground" type="plane" pos="{cx} {cy} 0" size="70 70 0.1" material="ground" friction="1.0"/>
    {building_lights(cfg)}
    {look_at_camera("overview", (cfg.size_x + 9, -(15 + top / 3), top + 12), (cx + 1.0, cy - 3, top * 0.4), fovy=55)}
    {building_geoms(cfg)}
    {extra_worldbody}
  </worldbody>
</mujoco>
"""
