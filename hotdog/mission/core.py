"""C++ 핵심 라이브러리(cpp/, libhotdog_core.so)를 ctypes 로 부른다.

임무 상태기계, 경로 탐색, 경로 따라가기는 C++ 로 되어 있다 (cpp/include/hotdog/). 여기는 그 C 인터페이스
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
ABI_VERSION = 2

STATES = ["대기", "수색", "둘러보기", "접근", "소화", "계단", "복귀", "완료", "실패", "빠져나오기"]
IDLE, SEARCH, SCAN, APPROACH, EXTINGUISH, STAIRS, RETURN, DONE, FAILED, RECOVER = range(10)
FIRE, SMOKE, PERSON = 0, 1, 2
KINDS = ["불", "연기", "사람"]
ACTIVE, EXTINGUISHED, GAVE_UP = 0, 1, 2
EVENTS = ["임무 시작", "층 수색 시작", "불 발견", "연기 발견", "사람 발견", "소화 시작", "불 꺼짐", "소화 포기",
          "불이 다시 보임", "살필 곳 건너뜀", "층 수색 끝", "계단 진입", "층 도착", "복귀 시작", "임무 완료",
          "넘어짐", "묶여서 물러남", "임무 실패"]
(EV_START, EV_FLOOR_START, EV_FIRE, EV_SMOKE, EV_PERSON, EV_EXT_START, EV_FIRE_OUT, EV_GIVE_UP, EV_REIGNITE,
 EV_SKIP, EV_FLOOR_DONE, EV_STAIRS_START, EV_STAIRS_DONE, EV_RETURN, EV_DONE, EV_FELL, EV_STUCK, EV_FAILED) = range(18)


class Config(C.Structure):
    _fields_ = [("floors", C.c_int32), ("top_floor", C.c_int32), ("return_home", C.c_int32), ("reserved", C.c_int32),
                ("walk_speed", C.c_double), ("stair_speed", C.c_double), ("turn_rate", C.c_double),
                ("robot_radius", C.c_double), ("standoff", C.c_double), ("fire_margin", C.c_double),
                ("person_margin", C.c_double), ("scan_angle", C.c_double), ("acquire_time", C.c_double),
                ("fire_gone_time", C.c_double), ("extinguish_timeout", C.c_double), ("stairs_timeout", C.c_double),
                ("stuck_time", C.c_double), ("nozzle_height", C.c_double), ("water_speed", C.c_double),
                ("fall_up_z", C.c_double)]


class CDetection(C.Structure):
    _fields_ = [("kind", C.c_int32), ("reserved", C.c_int32), ("x", C.c_double), ("y", C.c_double),
                ("z", C.c_double), ("size", C.c_double)]


class CInput(C.Structure):
    _fields_ = [("time", C.c_double), ("x", C.c_double), ("y", C.c_double), ("z", C.c_double), ("yaw", C.c_double),
                ("up_z", C.c_double), ("det", C.POINTER(CDetection)), ("n_det", C.c_int32), ("det_fresh", C.c_int32)]


class Output(C.Structure):
    _fields_ = [("vx", C.c_double), ("vy", C.c_double), ("wz", C.c_double), ("pan", C.c_double), ("tilt", C.c_double),
                ("goal_x", C.c_double), ("goal_y", C.c_double), ("spray", C.c_int32), ("state", C.c_int32),
                ("floor", C.c_int32), ("target", C.c_int32), ("viewpoints_done", C.c_int32),
                ("viewpoints_total", C.c_int32)]


class CObject(C.Structure):
    _fields_ = [("id", C.c_int32), ("kind", C.c_int32), ("floor", C.c_int32), ("status", C.c_int32),
                ("x", C.c_double), ("y", C.c_double), ("z", C.c_double), ("size", C.c_double),
                ("first_seen", C.c_double), ("last_seen", C.c_double)]


class CEvent(C.Structure):
    _fields_ = [("type", C.c_int32), ("floor", C.c_int32), ("id", C.c_int32), ("reserved", C.c_int32),
                ("x", C.c_double), ("y", C.c_double), ("time", C.c_double)]


class CViewpoint(C.Structure):
    _fields_ = [("x", C.c_double), ("y", C.c_double), ("scan", C.c_int32), ("state", C.c_int32)]


@dataclass
class Detection:
    kind: int            # FIRE, SMOKE, PERSON
    x: float
    y: float
    z: float
    size: float          # 바닥에서 차지하는 반지름 (m)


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
    for which, struct in enumerate((Config, CDetection, CInput, Output, CObject, CEvent, CViewpoint)):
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
    L.hd_mission_set_home.argtypes = [C.c_void_p, C.c_double, C.c_double]
    L.hd_mission_start.argtypes = [C.c_void_p, C.c_int, C.c_double, C.c_double, C.c_double]
    L.hd_mission_set_paused.argtypes = [C.c_void_p, C.c_int]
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

    def set_home(self, x: float, y: float):
        self.L.hd_mission_set_home(self.h, x, y)

    def start(self, floor: int, x: float, y: float, time: float):
        self.L.hd_mission_start(self.h, floor, x, y, time)

    def set_paused(self, paused: bool):
        self.L.hd_mission_set_paused(self.h, int(paused))

    def step(self, time: float, x: float, y: float, z: float, yaw: float, up_z: float,
             detections: list[Detection] | None = None) -> Output:
        """detections 가 None 이면 이번 틱에는 새 인식 결과가 없다는 뜻이다 (빈 목록과 다르다)."""
        dets = detections or []
        arr = (CDetection * max(len(dets), 1))(*[CDetection(d.kind, 0, d.x, d.y, d.z, d.size) for d in dets])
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
