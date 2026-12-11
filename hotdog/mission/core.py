"""C++ 핵심 라이브러리(cpp/, libhotdog_core.so)를 ctypes 로 부른다.

임무 상태기계, 경로 탐색, 경로 따라가기, 물 구슬은 C++ 로 되어 있다 (cpp/include/hotdog/). 여기는 그 C 인터페이스
(cpp/include/hotdog/c_api.h)를 그대로 옮긴 얇은 층이다. 라이브러리가 없거나 소스보다 오래됐으면 cmake 로 빌드한다.
"""

from __future__ import annotations

import ctypes as C
import subprocess
from dataclasses import dataclass
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
CPP_DIR = ROOT / "cpp"
BUILD_DIR = ROOT / "build" / "cpp"
LIB_PATH = BUILD_DIR / "libhotdog_core.so"
ABI_VERSION = 6

STATES = ["대기", "수색", "둘러보기", "접근", "소화", "계단", "복귀", "완료", "실패", "빠져나오기"]
IDLE, SEARCH, SCAN, APPROACH, EXTINGUISH, STAIRS, RETURN, DONE, FAILED, RECOVER = range(10)
FIRE, SMOKE, PERSON = 0, 1, 2
KINDS = ["불", "연기", "사람"]
ACTIVE, EXTINGUISHED, GAVE_UP = 0, 1, 2
EVENTS = ["임무 시작", "층 수색 시작", "불 발견", "연기 발견", "사람 발견", "소화 시작", "불 꺼짐", "소화 포기",
          "불이 다시 보임", "살필 곳 건너뜀", "층 수색 끝", "계단 진입", "층 도착", "복귀 시작", "임무 완료",
          "넘어짐", "묶여서 물러남", "임무 실패", "계단에서 굳어 잠깐 섬", "같은 불로 합침", "다른 로봇을 기다림",
          "다른 로봇이 끔", "사람을 기다림", "소화를 미룸"]
(EV_START, EV_FLOOR_START, EV_FIRE, EV_SMOKE, EV_PERSON, EV_EXT_START, EV_FIRE_OUT, EV_GIVE_UP, EV_REIGNITE,
 EV_SKIP, EV_FLOOR_DONE, EV_STAIRS_START, EV_STAIRS_DONE, EV_RETURN, EV_DONE, EV_FELL, EV_STUCK, EV_FAILED,
 EV_STAIRS_STALL, EV_MERGED, EV_YIELD, EV_OUT_BY_PEER, EV_PERSON_WAIT,
 EV_FIRE_DEFERRED) = range(24)


class Config(C.Structure):
    _fields_ = [("floors", C.c_int32), ("top_floor", C.c_int32), ("return_home", C.c_int32), ("id", C.c_int32),
                ("walk_speed", C.c_double), ("stair_speed", C.c_double), ("turn_rate", C.c_double),
                ("robot_radius", C.c_double), ("standoff", C.c_double), ("fire_margin", C.c_double),
                ("person_margin", C.c_double), ("scan_angle", C.c_double), ("acquire_time", C.c_double),
                ("fire_gone_time", C.c_double), ("extinguish_timeout", C.c_double), ("stairs_timeout", C.c_double),
                ("stuck_time", C.c_double), ("nozzle_height", C.c_double), ("cannon_forward", C.c_double),
                ("barrel_length", C.c_double), ("water_speed", C.c_double), ("fall_up_z", C.c_double),
                ("front_radius", C.c_double), ("peer_ahead", C.c_double), ("peer_block", C.c_double),
                ("peer_radius", C.c_double), ("peer_patience", C.c_double), ("peer_timeout", C.c_double),
                ("person_radius", C.c_double), ("person_still_radius", C.c_double), ("person_ahead", C.c_double),
                ("person_block", C.c_double), ("person_still_block", C.c_double), ("person_lead", C.c_double), ("person_timeout", C.c_double), ("stair_hold_up", C.c_double),
                ("stair_hold_down", C.c_double), ("stair_clear", C.c_double), ("stair_gap", C.c_double)]


class CDetection(C.Structure):
    _fields_ = [("kind", C.c_int32), ("track", C.c_int32), ("x", C.c_double), ("y", C.c_double),
                ("z", C.c_double), ("size", C.c_double), ("upright", C.c_int32), ("reserved", C.c_int32)]


class CInput(C.Structure):
    _fields_ = [("time", C.c_double), ("x", C.c_double), ("y", C.c_double), ("z", C.c_double), ("yaw", C.c_double),
                ("up_z", C.c_double), ("det", C.POINTER(CDetection)), ("n_det", C.c_int32), ("det_fresh", C.c_int32)]


class Output(C.Structure):
    _fields_ = [("vx", C.c_double), ("vy", C.c_double), ("wz", C.c_double), ("pan", C.c_double), ("tilt", C.c_double),
                ("goal_x", C.c_double), ("goal_y", C.c_double), ("spray", C.c_int32), ("state", C.c_int32),
                ("floor", C.c_int32), ("target", C.c_int32), ("viewpoints_done", C.c_int32),
                ("viewpoints_total", C.c_int32), ("claim_lo", C.c_int32), ("claim_hi", C.c_int32),
                ("claim_dir", C.c_int32), ("claim_stop", C.c_int32), ("waiting", C.c_int32),
                ("waiting_person", C.c_int32)]


class CPeer(C.Structure):
    """다른 로봇이 알려 온 것: 자리와 계단 차지 (그 로봇의 Output 에서 만든다)."""
    _fields_ = [("id", C.c_int32), ("claim_lo", C.c_int32), ("claim_hi", C.c_int32), ("claim_dir", C.c_int32),
                ("claim_stop", C.c_int32), ("reserved", C.c_int32), ("x", C.c_double), ("y", C.c_double),
                ("z", C.c_double)]


class CMover(C.Structure):
    """지금 보이는 사람 (서 있거나 걷는 사람): 추적 번호, 발 자리, 속도."""
    _fields_ = [("id", C.c_int32), ("reserved", C.c_int32), ("x", C.c_double), ("y", C.c_double), ("z", C.c_double),
                ("vx", C.c_double), ("vy", C.c_double)]


class CObject(C.Structure):
    _fields_ = [("id", C.c_int32), ("kind", C.c_int32), ("floor", C.c_int32), ("status", C.c_int32),
                ("x", C.c_double), ("y", C.c_double), ("z", C.c_double), ("size", C.c_double),
                ("first_seen", C.c_double), ("last_seen", C.c_double), ("track", C.c_int32), ("moving", C.c_int32)]


class CEvent(C.Structure):
    _fields_ = [("type", C.c_int32), ("floor", C.c_int32), ("id", C.c_int32), ("reserved", C.c_int32),
                ("x", C.c_double), ("y", C.c_double), ("time", C.c_double)]


class CViewpoint(C.Structure):
    _fields_ = [("x", C.c_double), ("y", C.c_double), ("scan", C.c_int32), ("state", C.c_int32)]


SCOUT_STATES = ["대기", "이륙", "상승", "옥상", "하강", "지켜봄"]
SCOUT_IDLE, SCOUT_TAKEOFF, SCOUT_ASCEND, SCOUT_ROOF, SCOUT_DESCEND, SCOUT_WATCH = range(6)
SCOUT_EVENTS = ["정찰 시작", "불 보임", "연기 보임", "사람 보임", "창밖 연기 보임", "화재 층 확인", "정찰 끝", "상태 바뀜"]
(SEV_START, SEV_FIRE, SEV_SMOKE, SEV_PERSON, SEV_PLUME, SEV_FIRE_FLOOR, SEV_SCAN_DONE, SEV_STATE) = range(8)


class ScoutConfig(C.Structure):
    _fields_ = [("floors", C.c_int32), ("confirm", C.c_int32), ("floor_height", C.c_double), ("size_x", C.c_double),
                ("size_y", C.c_double), ("standoff", C.c_double), ("column", C.c_double), ("low", C.c_double),
                ("above_top", C.c_double), ("roof_height", C.c_double), ("roof_hover", C.c_double),
                ("scan_speed", C.c_double), ("transit_speed", C.c_double), ("watch_distance", C.c_double),
                ("reach", C.c_double), ("fire_merge", C.c_double), ("person_merge", C.c_double),
                ("smoke_merge", C.c_double), ("plume_merge", C.c_double)]


class CScoutDetection(C.Structure):
    _fields_ = [("kind", C.c_int32), ("floor", C.c_int32), ("outside", C.c_int32), ("track", C.c_int32),
                ("x", C.c_double), ("y", C.c_double), ("z", C.c_double), ("size", C.c_double)]


class CScoutInput(C.Structure):
    _fields_ = [("time", C.c_double), ("x", C.c_double), ("y", C.c_double), ("z", C.c_double),
                ("det", C.POINTER(CScoutDetection)), ("n_det", C.c_int32), ("det_fresh", C.c_int32)]


class ScoutOutput(C.Structure):
    _fields_ = [("x", C.c_double), ("y", C.c_double), ("z", C.c_double), ("yaw", C.c_double), ("speed", C.c_double),
                ("progress", C.c_double), ("state", C.c_int32), ("leg", C.c_int32)]


class CSighting(C.Structure):
    _fields_ = [("id", C.c_int32), ("kind", C.c_int32), ("floor", C.c_int32), ("outside", C.c_int32),
                ("frames", C.c_int32), ("confirmed", C.c_int32), ("x", C.c_double), ("y", C.c_double),
                ("z", C.c_double), ("size", C.c_double), ("first_seen", C.c_double), ("last_seen", C.c_double),
                ("track", C.c_int32), ("reserved", C.c_int32)]


class CFloorSummary(C.Structure):
    _fields_ = [("floor", C.c_int32), ("fires", C.c_int32), ("smokes", C.c_int32), ("people", C.c_int32),
                ("plumes", C.c_int32), ("reserved", C.c_int32)]


class WaterConfig(C.Structure):
    _fields_ = [("speed", C.c_double), ("rate", C.c_double), ("spread", C.c_double), ("speed_jitter", C.c_double),
                ("gravity", C.c_double), ("lifetime", C.c_double), ("damage", C.c_double),
                ("splash_life", C.c_double), ("steam_life", C.c_double), ("steam_rise", C.c_double),
                ("splash", C.c_int32), ("steam_every", C.c_int32), ("max_particles", C.c_int32), ("seed", C.c_uint32)]


class WaterStats(C.Structure):
    _fields_ = [("fired", C.c_int64), ("hit_fire", C.c_int64), ("hit_world", C.c_int64), ("expired", C.c_int64),
                ("spray_time", C.c_double), ("on_target_time", C.c_double)]


@dataclass
class Detection:
    kind: int            # FIRE, SMOKE, PERSON
    x: float
    y: float
    z: float
    size: float          # 바닥에서 차지하는 반지름 (m)
    track: int = 0       # 사람: 같은 사람이면 같은 번호 (모르면 0)
    upright: bool = False  # 사람: 서 있거나 걷는 사람 (쓰러진 사람이 아니다)


@dataclass
class Event:
    type: int
    floor: int
    id: int
    x: float
    y: float
    time: float

    @property
    def text(self) -> str:
        return EVENTS[self.type]


def build(force: bool = False) -> Path:
    """libhotdog_core.so 가 없거나 소스보다 오래됐으면 빌드한다."""
    sources = [p for p in CPP_DIR.rglob("*") if p.suffix in (".cpp", ".hpp", ".h", ".txt")]
    newest = max(p.stat().st_mtime for p in sources)
    if not force and LIB_PATH.exists() and LIB_PATH.stat().st_mtime >= newest:
        return LIB_PATH
    try:
        subprocess.run(["cmake", "-S", str(CPP_DIR), "-B", str(BUILD_DIR), "-DCMAKE_BUILD_TYPE=Release"],
                       check=True, capture_output=True, text=True)
        subprocess.run(["cmake", "--build", str(BUILD_DIR), "-j"], check=True, capture_output=True, text=True)
    except FileNotFoundError as e:
        raise RuntimeError("C++ 라이브러리를 빌드하려면 cmake 와 g++ 이 필요합니다 (sudo apt install cmake g++).") from e
    except subprocess.CalledProcessError as e:
        raise RuntimeError(f"C++ 라이브러리 빌드 실패:\n{e.stdout}\n{e.stderr}") from e
    return LIB_PATH


_lib = None


def lib() -> C.CDLL:
    global _lib
    if _lib is not None:
        return _lib
    L = C.CDLL(str(build()))
    L.hd_abi_version.restype = C.c_int
    if L.hd_abi_version() != ABI_VERSION:
        raise RuntimeError("libhotdog_core.so 와 hotdog/mission/core.py 의 인터페이스 판이 다릅니다.")
    L.hd_sizeof.restype = C.c_int
    for which, struct in enumerate((Config, CDetection, CInput, Output, CObject, CEvent, CViewpoint, WaterConfig,
                                    WaterStats, ScoutConfig, CScoutDetection, CScoutInput, ScoutOutput, CSighting,
                                    CFloorSummary, CPeer, CMover)):
        if L.hd_sizeof(which) != C.sizeof(struct):
            raise RuntimeError(f"{struct.__name__} 구조체 크기가 C++ 쪽과 다릅니다.")
    u8 = C.POINTER(C.c_uint8)
    dbl = C.POINTER(C.c_double)
    L.hd_default_config.argtypes = [C.POINTER(Config)]
    L.hd_mission_create.restype = C.c_void_p
    L.hd_mission_create.argtypes = [C.POINTER(Config)]
    L.hd_mission_destroy.argtypes = [C.c_void_p]
    L.hd_mission_set_floor_map.argtypes = [C.c_void_p, C.c_int, C.c_int, C.c_int, C.c_double, C.c_double, C.c_double,
                                           u8, u8]
    L.hd_mission_set_viewpoints.argtypes = [C.c_void_p, C.c_int, C.POINTER(CViewpoint), C.c_int]
    L.hd_mission_set_stairs.argtypes = [C.c_void_p, dbl]
    L.hd_mission_set_stair_zone.argtypes = [C.c_void_p, dbl]
    L.hd_mission_set_targets.argtypes = [C.c_void_p, C.POINTER(C.c_int32), C.c_int]
    L.hd_mission_set_home.argtypes = [C.c_void_p, C.c_double, C.c_double]
    L.hd_mission_start.argtypes = [C.c_void_p, C.c_int, C.c_double, C.c_double, C.c_double]
    L.hd_mission_set_paused.argtypes = [C.c_void_p, C.c_int]
    L.hd_mission_set_peers.argtypes = [C.c_void_p, C.POINTER(CPeer), C.c_int]
    L.hd_mission_set_people.argtypes = [C.c_void_p, C.POINTER(CMover), C.c_int]
    L.hd_mission_set_peer_floors.argtypes = [C.c_void_p, C.POINTER(C.c_int32), C.c_int]
    L.hd_mission_note_fire_out.argtypes = [C.c_void_p, C.c_int, C.c_double, C.c_double, C.c_double]
    L.hd_assign_floors.argtypes = [C.POINTER(C.c_int32), C.c_int, C.c_int, C.c_double, C.c_double,
                                   C.POINTER(C.c_int32)]
    L.hd_mission_step.argtypes = [C.c_void_p, C.POINTER(CInput), C.POINTER(Output)]
    L.hd_mission_objects.restype = C.c_int
    L.hd_mission_objects.argtypes = [C.c_void_p, C.POINTER(CObject), C.c_int]
    L.hd_mission_path.restype = C.c_int
    L.hd_mission_path.argtypes = [C.c_void_p, dbl, C.c_int]
    L.hd_mission_viewpoints.restype = C.c_int
    L.hd_mission_viewpoints.argtypes = [C.c_void_p, C.c_int, C.POINTER(CViewpoint), C.c_int]
    L.hd_mission_poll_event.restype = C.c_int
    L.hd_mission_poll_event.argtypes = [C.c_void_p, C.POINTER(CEvent)]
    L.hd_mission_clearance.restype = C.c_int
    L.hd_mission_clearance.argtypes = [C.c_void_p, C.c_int, C.POINTER(C.c_float), C.c_int]
    L.hd_plan.restype = C.c_int
    L.hd_plan.argtypes = [C.c_int, C.c_int, C.c_double, C.c_double, C.c_double, u8, C.c_double, C.c_double,
                          C.c_double, C.c_double, C.c_double, dbl, C.c_int]
    L.hd_aim_tilt.restype = C.c_double
    L.hd_aim_tilt.argtypes = [C.c_double, C.c_double, C.c_double]
    i32 = C.POINTER(C.c_int32)
    L.hd_water_default_config.argtypes = [C.POINTER(WaterConfig)]
    L.hd_water_create.restype = C.c_void_p
    L.hd_water_create.argtypes = [C.POINTER(WaterConfig)]
    L.hd_water_destroy.argtypes = [C.c_void_p]
    L.hd_water_add_fire.restype = C.c_int
    L.hd_water_add_fire.argtypes = [C.c_void_p] + [C.c_double] * 6
    L.hd_water_fire_hp.restype = C.c_double
    L.hd_water_fire_hp.argtypes = [C.c_void_p, C.c_int]
    L.hd_water_set_fire_hp.argtypes = [C.c_void_p, C.c_int, C.c_double]
    L.hd_water_begin.restype = C.c_int
    L.hd_water_begin.argtypes = [C.c_void_p, C.c_double, C.c_int, dbl, dbl, dbl, dbl, C.c_int]
    L.hd_water_end.argtypes = [C.c_void_p, dbl, dbl, C.c_int]
    L.hd_water_hit_fires.restype = C.c_int
    L.hd_water_hit_fires.argtypes = [C.c_void_p, i32, C.c_int]
    L.hd_water_particles.restype = C.c_int
    L.hd_water_particles.argtypes = [C.c_void_p, dbl, i32, C.c_int]
    L.hd_water_get_stats.argtypes = [C.c_void_p, C.POINTER(WaterStats)]
    L.hd_water_clear.argtypes = [C.c_void_p]
    L.hd_scout_default_config.argtypes = [C.POINTER(ScoutConfig)]
    L.hd_scout_create.restype = C.c_void_p
    L.hd_scout_create.argtypes = [C.POINTER(ScoutConfig)]
    L.hd_scout_destroy.argtypes = [C.c_void_p]
    L.hd_scout_start.argtypes = [C.c_void_p, C.c_double, C.c_double, C.c_double]
    L.hd_scout_step.argtypes = [C.c_void_p, C.POINTER(CScoutInput), C.POINTER(ScoutOutput)]
    L.hd_scout_sightings.restype = C.c_int
    L.hd_scout_sightings.argtypes = [C.c_void_p, C.POINTER(CSighting), C.c_int]
    L.hd_scout_fire_floors.restype = C.c_int
    L.hd_scout_fire_floors.argtypes = [C.c_void_p, i32, C.c_int]
    L.hd_scout_summary.restype = C.c_int
    L.hd_scout_summary.argtypes = [C.c_void_p, C.POINTER(CFloorSummary), C.c_int]
    L.hd_scout_poll_event.restype = C.c_int
    L.hd_scout_poll_event.argtypes = [C.c_void_p, C.POINTER(CEvent)]
    _lib = L
    return L


def default_config() -> Config:
    cfg = Config()
    lib().hd_default_config(C.byref(cfg))
    return cfg


def _u8(a: np.ndarray):
    return np.ascontiguousarray(a, dtype=np.uint8).ctypes.data_as(C.POINTER(C.c_uint8))


def plan_path(occ: np.ndarray, res: float, x0: float, y0: float, start, goal, radius: float = 0.3) -> np.ndarray:
    """지도 하나에서 길 찾기. (n, 2) 배열을 돌려준다 (못 찾으면 빈 배열)."""
    ny, nx = occ.shape
    buf = (C.c_double * 2000)()
    n = lib().hd_plan(nx, ny, res, x0, y0, _u8(occ), radius, start[0], start[1], goal[0], goal[1], buf, 1000)
    return np.array(buf[:2 * n]).reshape(-1, 2)


def assign_floors(floors, robots: int, search_time: float = 0.0, stair_time: float = 0.0) -> list[list[int]]:
    """수색할 층들을 로봇 robots 대에게 나눈다. 로봇마다 맡을 층의 목록을 돌려준다 (0번이 가장 높은 층을 맡는다).

    가장 늦게 끝나는 로봇이 가장 빨리 끝나도록 나눈다 (cpp/include/hotdog/mission.hpp 의 assign_floors).
    """
    floors = sorted({int(f) for f in floors})
    n = len(floors)
    owner = (C.c_int32 * max(n, 1))()
    lib().hd_assign_floors((C.c_int32 * max(n, 1))(*floors), n, int(robots), search_time, stair_time, owner)
    return [[f for f, o in zip(floors, owner) if o == r] for r in range(robots)]


class MissionCore:
    """C++ Mission 하나."""

    def __init__(self, config: Config | None = None):
        self.L = lib()
        self.config = config or default_config()
        self.h = self.L.hd_mission_create(C.byref(self.config))
        self._shapes: dict[int, tuple[int, int]] = {}

    def close(self):
        if self.h:
            self.L.hd_mission_destroy(self.h)
            self.h = None

    def __del__(self):
        try:
            self.close()
        except Exception:
            pass

    def set_floor_map(self, floor: int, occ: np.ndarray, high: np.ndarray | None, res: float, x0: float, y0: float):
        ny, nx = occ.shape
        self._shapes[floor] = (ny, nx)
        self.L.hd_mission_set_floor_map(self.h, floor, nx, ny, res, x0, y0, _u8(occ),
                                        _u8(high) if high is not None else None)

    def set_viewpoints(self, floor: int, points):
        """points: (x, y, 둘러볼지) 들."""
        arr = (CViewpoint * len(points))(*[CViewpoint(float(x), float(y), int(bool(scan)), 0) for x, y, scan in points])
        self.L.hd_mission_set_viewpoints(self.h, floor, arr, len(points))

    def set_stairs(self, a_foot, a_top, b_top, b_foot):
        xy = (C.c_double * 8)(*a_foot, *a_top, *b_top, *b_foot)
        self.L.hd_mission_set_stairs(self.h, xy)

    def set_stair_zone(self, x0: float, y0: float, x1: float, y1: float):
        """계단실이 차지하는 네모. 이 안에서 보인 불은 계단 앞에서 올려다보고 끈다."""
        self.L.hd_mission_set_stair_zone(self.h, (C.c_double * 4)(x0, y0, x1, y1))

    def set_targets(self, floors):
        """수색할 층들 (비면 시작한 층부터 top_floor 까지 모두). start 전에 부른다."""
        floors = [int(f) for f in floors]
        self.L.hd_mission_set_targets(self.h, (C.c_int32 * max(len(floors), 1))(*floors), len(floors))

    def set_home(self, x: float, y: float):
        self.L.hd_mission_set_home(self.h, x, y)

    def start(self, floor: int, x: float, y: float, time: float):
        self.L.hd_mission_start(self.h, floor, x, y, time)

    def set_paused(self, paused: bool):
        self.L.hd_mission_set_paused(self.h, int(paused))

    def set_peers(self, peers):
        """다른 로봇들의 자리와 계단 차지 (CPeer 들). 다음 step 부터 쓴다. 비우면 혼자 하는 임무와 똑같다."""
        peers = list(peers)
        self.L.hd_mission_set_peers(self.h, (CPeer * max(len(peers), 1))(*peers), len(peers))

    def set_people(self, people):
        """지금 보이는 사람들 (CMover 들). 다시 부를 때까지 step 마다 이 목록을 쓴다. 비우면 사람을 피하는 일은 하지 않는다."""
        people = list(people)
        self.L.hd_mission_set_people(self.h, (CMover * max(len(people), 1))(*people), len(people))

    def set_peer_floors(self, floors):
        """다른 로봇이 맡은 층들: 그 층을 지나가다 본 불은 계단 앞을 막는 것만 끈다."""
        floors = [int(f) for f in floors]
        self.L.hd_mission_set_peer_floors(self.h, (C.c_int32 * max(len(floors), 1))(*floors), len(floors))

    def note_fire_out(self, floor: int, x: float, y: float, size: float):
        """다른 로봇이 그 자리의 불을 껐다고 알려 왔다."""
        self.L.hd_mission_note_fire_out(self.h, int(floor), float(x), float(y), float(size))

    def step(self, time: float, x: float, y: float, z: float, yaw: float, up_z: float,
             detections: list[Detection] | None = None) -> Output:
        """detections 가 None 이면 이번 틱에는 새 인식 결과가 없다는 뜻이다 (빈 목록과 다르다)."""
        dets = detections or []
        arr = (CDetection * max(len(dets), 1))(*[CDetection(d.kind, d.track, d.x, d.y, d.z, d.size, int(d.upright), 0) for d in dets])
        inp = CInput(time, x, y, z, yaw, up_z, arr, len(dets), int(detections is not None))
        out = Output()
        self.L.hd_mission_step(self.h, C.byref(inp), C.byref(out))
        return out

    def events(self) -> list[Event]:
        out, e = [], CEvent()
        while self.L.hd_mission_poll_event(self.h, C.byref(e)):
            out.append(Event(e.type, e.floor, e.id, e.x, e.y, e.time))
        return out

    def objects(self) -> list[CObject]:
        n = self.L.hd_mission_objects(self.h, None, 0)
        arr = (CObject * max(n, 1))()
        self.L.hd_mission_objects(self.h, arr, n)
        return [arr[i] for i in range(n)]

    def path(self) -> np.ndarray:
        buf = (C.c_double * 2000)()
        n = self.L.hd_mission_path(self.h, buf, 1000)
        return np.array(buf[:2 * n]).reshape(-1, 2)

    def viewpoints(self, floor: int) -> list[tuple[float, float, bool, int]]:
        arr = (CViewpoint * 64)()
        n = self.L.hd_mission_viewpoints(self.h, floor, arr, 64)
        return [(arr[i].x, arr[i].y, bool(arr[i].scan), arr[i].state) for i in range(n)]

    def clearance(self, floor: int) -> np.ndarray | None:
        if floor not in self._shapes:
            return None
        ny, nx = self._shapes[floor]
        out = np.zeros((ny, nx), dtype=np.float32)
        n = self.L.hd_mission_clearance(self.h, floor, out.ctypes.data_as(C.POINTER(C.c_float)), out.size)
        return out if n else None


def default_scout_config() -> ScoutConfig:
    cfg = ScoutConfig()
    lib().hd_scout_default_config(C.byref(cfg))
    return cfg


class ScoutCore:
    """C++ Scout 하나: 정찰 드론의 비행 계획과, 본 것을 묶은 보고."""

    def __init__(self, config: ScoutConfig | None = None):
        self.L = lib()
        self.config = config or default_scout_config()
        self.h = self.L.hd_scout_create(C.byref(self.config))

    def close(self):
        if self.h:
            self.L.hd_scout_destroy(self.h)
            self.h = None

    def __del__(self):
        try:
            self.close()
        except Exception:
            pass

    def start(self, pad_x: float, pad_y: float, time: float):
        self.L.hd_scout_start(self.h, pad_x, pad_y, time)

    def step(self, time: float, x: float, y: float, z: float, detections=None) -> ScoutOutput:
        """detections: (kind, x, y, z, size, floor, outside, track) 들. None 이면 이번 틱에는 새 인식 결과가 없다는 뜻이다."""
        dets = detections or []
        arr = (CScoutDetection * max(len(dets), 1))(
            *[CScoutDetection(int(k), int(floor), int(bool(outside)), int(track), x_, y_, z_, size)
              for k, x_, y_, z_, size, floor, outside, track in dets])
        inp = CScoutInput(time, x, y, z, arr, len(dets), int(detections is not None))
        out = ScoutOutput()
        self.L.hd_scout_step(self.h, C.byref(inp), C.byref(out))
        return out

    def events(self) -> list[Event]:
        out, e = [], CEvent()
        while self.L.hd_scout_poll_event(self.h, C.byref(e)):
            out.append(Event(e.type, e.floor, e.id, e.x, e.y, e.time))
        return out

    def sightings(self) -> list[CSighting]:
        arr = (CSighting * 512)()
        n = self.L.hd_scout_sightings(self.h, arr, 512)
        return [arr[i] for i in range(n)]

    def fire_floors(self) -> list[int]:
        arr = (C.c_int32 * 64)()
        n = self.L.hd_scout_fire_floors(self.h, arr, 64)
        return [int(arr[i]) for i in range(n)]

    def summary(self) -> list[CFloorSummary]:
        arr = (CFloorSummary * 64)()
        n = self.L.hd_scout_summary(self.h, arr, 64)
        return [arr[i] for i in range(n)]


DROP, SPLASH, STEAM = 0, 1, 2        # 물 알갱이의 종류


def default_water_config() -> WaterConfig:
    cfg = WaterConfig()
    lib().hd_water_default_config(C.byref(cfg))
    return cfg


def _dbl(a: np.ndarray):
    return a.ctypes.data_as(C.POINTER(C.c_double))


class WaterCore:
    """C++ WaterJet 하나: 물 구슬의 물리와 불 맞음 판정.

    한 걸음은 begin() → (선분마다 세계와의 충돌 검사) → end() 순서다.
    """

    def __init__(self, config: WaterConfig | None = None):
        self.L = lib()
        self.config = config or default_water_config()
        self.h = self.L.hd_water_create(C.byref(self.config))
        n = int(self.config.max_particles)
        self._seg = np.zeros((n, 6))
        self._xyz = np.zeros((n, 3))
        self._kind = np.zeros(n, dtype=np.int32)
        self._ids = np.zeros(64, dtype=np.int32)

    def close(self):
        if self.h:
            self.L.hd_water_destroy(self.h)
            self.h = None

    def __del__(self):
        try:
            self.close()
        except Exception:
            pass

    def add_fire(self, x: float, y: float, z: float, radius: float, height: float, hp: float) -> int:
        return self.L.hd_water_add_fire(self.h, x, y, z, radius, height, hp)

    def fire_hp(self, fire: int) -> float:
        return self.L.hd_water_fire_hp(self.h, fire)

    def set_fire_hp(self, fire: int, hp: float):
        self.L.hd_water_set_fire_hp(self.h, fire, hp)

    def begin(self, dt: float, spraying: bool, nozzle, direction, velocity) -> np.ndarray:
        """구슬을 dt 만큼 옮기고, 구슬마다 이번에 지나간 선분 (n, 6: 시작 xyz, 끝 xyz)을 돌려준다."""
        nz = np.ascontiguousarray(nozzle, dtype=np.float64)
        dr = np.ascontiguousarray(direction, dtype=np.float64)
        vel = np.ascontiguousarray(velocity, dtype=np.float64)
        n = self.L.hd_water_begin(self.h, dt, int(spraying), _dbl(nz), _dbl(dr), _dbl(vel), _dbl(self._seg),
                                  len(self._seg))
        return self._seg[:min(n, len(self._seg))]

    def end(self, fraction: np.ndarray, normal: np.ndarray) -> list[int]:
        """선분마다 세계에 닿은 곳(0~1, 안 닿았으면 음수)과 그 면의 법선을 알려 준다. 이번에 물을 맞은 불 번호들을 돌려준다."""
        fraction = np.ascontiguousarray(fraction, dtype=np.float64)
        normal = np.ascontiguousarray(normal, dtype=np.float64)
        self.L.hd_water_end(self.h, _dbl(fraction), _dbl(normal), len(fraction))
        n = self.L.hd_water_hit_fires(self.h, self._ids.ctypes.data_as(C.POINTER(C.c_int32)), len(self._ids))
        return self._ids[:min(n, len(self._ids))].tolist()

    def particles(self) -> tuple[np.ndarray, np.ndarray]:
        """살아 있는 알갱이의 위치 (n, 3)와 종류 (n,: DROP, SPLASH, STEAM)."""
        n = self.L.hd_water_particles(self.h, _dbl(self._xyz), self._kind.ctypes.data_as(C.POINTER(C.c_int32)),
                                      len(self._xyz))
        n = min(n, len(self._xyz))
        return self._xyz[:n], self._kind[:n]

    def stats(self) -> WaterStats:
        out = WaterStats()
        self.L.hd_water_get_stats(self.h, C.byref(out))
        return out

    def clear(self):
        self.L.hd_water_clear(self.h)
