#!/usr/bin/env python3
"""Hotdog 웹 HUD 노드: 드론과 로봇들의 ROS 2 토픽을 모아 브라우저에 보여 준다.

    ros2 run hotdog_hud hud                      # http://127.0.0.1:8080
    ros2 run hotdog_hud hud --ros-args -p port:=9000 -p host:=0.0.0.0 -p robots:=2

    받는 것   hotdog1/building, sim/truth, team/plan
              hotdogN/odom, scan, cannon, detections, mission/status, mission/events, mission/path   (로봇마다)
              drone/odom, drone/status, drone/events, drone/detections
              카메라 그림: hotdogN/camera, hotdogN/chase, drone/camera, drone/down (…/image_raw/compressed)
    내는 것   team/command      화면의 단추로 보내는 "start" | "pause" | "resume" (뒤에 drone, hotdog1 … 을 붙이면 그것만)

카메라 그림은 화면에서 보고 있는 것만 구독한다. 시뮬레이터는 구독자가 없는 카메라는 그리지 않으므로, 화면에서
고른 대상의 카메라만 그려진다.

rosbridge 없이 돈다: 이 노드가 작은 HTTP 서버를 같이 띄운다 (표준 라이브러리만 쓴다).

    /                              HUD 화면 (web/index.html, hud.css, hud.js)
    /api/building                  건물 도면의 크기와 살필 곳 (JSON)
    /api/map/<층>.bin              그 층의 격자 지도 (칸마다 1바이트: 1 = 막힘, 2 = 높은 것, 3 = 둘 다)
    /api/state                     지금 상태 전체 (JSON, 한 번)
    /api/stream                    상태를 1초에 10번 밀어 준다 (Server-Sent Events)
    /api/command                   POST {"command": "start", "unit": "hotdog1"}   (unit 이 없으면 모두)
    /stream/<대상>/<카메라>.mjpg   카메라 영상 (MJPEG). hotdog1/body, hotdog1/chase, drone/front, drone/down …
    /snapshot/<대상>/<카메라>.jpg  카메라 그림 한 장

기본으로 이 컴퓨터(127.0.0.1)에서만 열린다. 명령을 보낼 수 있는 화면이라서다.
"""

from __future__ import annotations

import gzip
import json
import math
import threading
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist  # noqa: F401  (ros2 topic echo 로 볼 때의 타입 안내용)
from hotdog_msgs.msg import (Building, CannonCommand, DetectionArray, MissionEvent, MissionStatus, ScoutStatus,
                             TeamPlan)
from nav_msgs.msg import Odometry, Path as PathMsg
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import CompressedImage, LaserScan
from std_msgs.msg import String

STATES = ["대기", "수색", "둘러보기", "접근", "소화", "계단", "복귀", "완료", "실패", "빠져나오기"]
EVENTS = ["임무 시작", "층 수색 시작", "불 발견", "연기 발견", "사람 발견", "소화 시작", "불 꺼짐", "소화 포기",
          "불이 다시 보임", "살필 곳 건너뜀", "층 수색 끝", "계단 진입", "층 도착", "복귀 시작", "임무 완료",
          "넘어짐", "묶여서 물러남", "임무 실패", "계단에서 굳어 잠깐 섬", "같은 불로 합침", "다른 로봇을 기다림",
          "다른 로봇이 끔", "사람을 기다림", "소화를 미룸"]
SCOUT_STATES = ["대기", "이륙", "상승", "옥상", "하강", "지켜봄"]
SCOUT_EVENTS = ["정찰 시작", "불 보임", "연기 보임", "사람 보임", "창밖 연기 보임", "화재 층 확인", "정찰 끝", "상태 바뀜"]
SCOUT_STATE_EVENT = 7    # 드론의 상태가 바뀔 때마다 오는 사건. 알림에는 넣지 않는다 (상태는 맨 위 줄에 보인다)
FIRE, SMOKE, PERSON = 0, 1, 2
ACTIVE, EXTINGUISHED = 0, 1
MERGE_RADIUS = {FIRE: 1.5, PERSON: 1.5, SMOKE: 3.0}      # 두 로봇이 본 것을 같은 것으로 칠 거리 (m)
COMMANDS = ("start", "pause", "resume")
STATIC = {"/": ("index.html", "text/html; charset=utf-8"),
          "/index.html": ("index.html", "text/html; charset=utf-8"),
          "/hud.css": ("hud.css", "text/css; charset=utf-8"),
          "/hud.js": ("hud.js", "text/javascript; charset=utf-8")}
ROBOT_CAMERAS = {"body": "camera", "chase": "chase"}     # 화면에서 부르는 이름 → 토픽의 가운데 이름
DRONE_CAMERAS = {"front": "camera", "down": "down"}
CAMERA_IDLE = 3.0        # 보는 화면이 없어진 카메라는 이만큼 뒤에 구독을 끊는다 (s)
TRAIL_STEP = 0.15        # 지나간 길은 이만큼 움직일 때마다 한 점씩 적는다 (m)
TRAIL_MAX = 6000         # 층마다 남겨 두는 점의 수
LIDAR_X = -0.1           # 몸통 중심에서 라이다까지 (앞쪽이 +, m)


def latched(depth: int = 1) -> QoSProfile:
    return QoSProfile(depth=depth, reliability=QoSReliabilityPolicy.RELIABLE,
                      durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)


def lossy(depth: int = 1) -> QoSProfile:
    """놓쳐도 되는 것(그림, 라이다)을 받을 때: 밀리면 버린다."""
    return QoSProfile(depth=depth, reliability=QoSReliabilityPolicy.BEST_EFFORT)


def stamp_seconds(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


class Robot:
    """로봇 한 대에 대해 받은 것들."""

    def __init__(self, index: int):
        self.index, self.key, self.name = index, f"hotdog{index + 1}", f"Hotdog{index + 1}"
        self.reset()

    def reset(self):
        self.pose = None
        self.pose_wall = 0.0
        self.distance = 0.0
        self.last_xy = None
        self.trail: dict[int, list[float]] = {}
        self.cannon = {"pan": 0.0, "tilt": 0.0, "spray": False}
        self.status = None
        self.status_wall = 0.0
        self.objects: list[dict] = []
        self.path: list[float] = []
        self.path_version = 0
        self.scan = {"min": None, "pts": []}
        self.det = None
        self.det_wall = 0.0


class Drone:
    key, name = "drone", "드론"

    def __init__(self):
        self.reset()

    def reset(self):
        self.pose = None
        self.pose_wall = 0.0
        self.status = None
        self.status_wall = 0.0
        self.sightings: list[dict] = []
        self.det = None
        self.det_wall = 0.0


class Hud(Node):
    def __init__(self):
        super().__init__("hotdog_hud")
        self.host = self.declare_parameter("host", "127.0.0.1").value
        self.port = int(self.declare_parameter("port", 8080).value)
        n = max(1, int(self.declare_parameter("robots", 2).value))
        web = self.declare_parameter("web_dir", "").value
        self.web_dir = Path(web) if web else self._find_web()

        self.lock = threading.Lock()
        self.frame_ready = threading.Condition()
        self.frames: dict[str, tuple[int, bytes]] = {}       # "hotdog1/body" → (몇 번째 그림, JPEG)
        self.wanted: dict[str, float] = {}                   # 카메라 이름 → 화면이 마지막으로 찾은 때
        self.camera_subs: dict[str, object] = {}
        self.building = None                 # /api/building 으로 내줄 것
        self.maps: dict[int, bytes] = {}     # 층 → gzip 으로 줄인 격자
        self.floor_height, self.floors = 2.7, 1
        self.sim_time = 0.0
        self.rate = 0.0                      # 모의 시간이 실제 시간의 몇 배로 흐르는가
        self._rate_ref = None
        self.robots = [Robot(i) for i in range(n)]
        self.drone = Drone()
        self.events: list[dict] = []
        self.plan = None
        self.truth = None
        self.truth_version = 0
        self.camera_topics = {f"{r.key}/{name}": f"{r.key}/{mid}/image_raw/compressed"
                              for r in self.robots for name, mid in ROBOT_CAMERAS.items()}
        self.camera_topics.update({f"drone/{name}": f"drone/{mid}/image_raw/compressed"
                                   for name, mid in DRONE_CAMERAS.items()})

        self.command_pub = self.create_publisher(String, "team/command", 10)
        self.create_subscription(Building, "hotdog1/building", self.on_building, latched())
        self.create_subscription(TeamPlan, "team/plan", self.on_plan, latched())
        self.create_subscription(String, "sim/truth", self.on_truth, latched())
        for r in self.robots:
            k = r.key
            self.create_subscription(Odometry, f"{k}/odom", lambda m, r=r: self.on_odom(r, m), 20)
            self.create_subscription(LaserScan, f"{k}/scan", lambda m, r=r: self.on_scan(r, m), lossy(2))
            self.create_subscription(CannonCommand, f"{k}/cannon", lambda m, r=r: self.on_cannon(r, m), 10)
            self.create_subscription(DetectionArray, f"{k}/detections", lambda m, r=r: self.on_detections(r, m), 10)
            self.create_subscription(MissionStatus, f"{k}/mission/status", lambda m, r=r: self.on_status(r, m), 10)
            self.create_subscription(MissionEvent, f"{k}/mission/events", lambda m, r=r: self.on_event(r, m),
                                     latched(500))
            self.create_subscription(PathMsg, f"{k}/mission/path", lambda m, r=r: self.on_path(r, m), 10)
        self.create_subscription(Odometry, "drone/odom", self.on_drone_odom, 20)
        self.create_subscription(ScoutStatus, "drone/status", self.on_drone_status, 10)
        self.create_subscription(MissionEvent, "drone/events", self.on_drone_event, latched(500))
        self.create_subscription(DetectionArray, "drone/detections", lambda m: self.on_detections(self.drone, m), 10)
        self.create_timer(0.2, self.update_cameras)

        handler = type("Handler", (Handler,), {"hud": self})
        self.server = ThreadingHTTPServer((self.host, self.port), handler)
        self.server.daemon_threads = True
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.get_logger().info(f"HUD: http://{self.host}:{self.port}  (화면 파일: {self.web_dir}, 로봇 {n}대)")

    @staticmethod
    def _find_web() -> Path:
        try:
            from ament_index_python.packages import get_package_share_directory
            share = Path(get_package_share_directory("hotdog_hud")) / "web"
            if share.is_dir():
                return share
        except Exception:                    # 설치하지 않고 소스에서 바로 돌릴 때
            pass
        return Path(__file__).resolve().parents[1] / "web"

    def _reset(self):
        """시뮬레이터를 다시 띄웠다: 지난 임무의 기록을 지운다 (lock 을 잡고 부른다)."""
        for r in self.robots:
            version = r.path_version
            r.reset()
            r.path_version = version + 1
        self.drone.reset()
        self.events, self.plan, self._rate_ref = [], None, None

    # --- 카메라: 보는 화면이 있는 것만 구독한다 ----------------------------------
    def want_camera(self, name: str) -> bool:
        if name not in self.camera_topics:
            return False
        with self.lock:
            self.wanted[name] = time.monotonic()
        return True

    def update_cameras(self):
        """화면이 찾는 카메라는 구독하고, 찾지 않게 된 카메라는 구독을 끊는다 (노드의 타이머에서 돈다)."""
        now = time.monotonic()
        with self.lock:
            live = {name for name, t in self.wanted.items() if now - t < CAMERA_IDLE}
        for name in live - set(self.camera_subs):
            self.camera_subs[name] = self.create_subscription(
                CompressedImage, self.camera_topics[name], lambda msg, name=name: self.on_image(name, msg), lossy(1))
        for name in set(self.camera_subs) - live:
            self.destroy_subscription(self.camera_subs.pop(name))
            with self.frame_ready:
                self.frames.pop(name, None)

    def on_image(self, name: str, msg: CompressedImage):
        with self.frame_ready:
            seq = self.frames.get(name, (0, b""))[0] + 1
            self.frames[name] = (seq, bytes(msg.data))
            self.frame_ready.notify_all()

    # --- 받는 쪽 -------------------------------------------------------------
    def on_building(self, msg: Building):
        floors, maps = [], {}
        for f in msg.floors:
            occ, high = bytes(f.occupied), bytes(f.high)
            cells = f.width * f.height
            if len(occ) != cells:
                continue
            if len(high) != cells:
                high = bytes(cells)
            maps[f.floor] = gzip.compress(bytes(a | (b << 1) for a, b in zip(occ, high)), 6)
            v = list(f.viewpoints)
            floors.append({"floor": f.floor, "w": f.width, "h": f.height, "res": f.resolution,
                           "x0": f.origin_x, "y0": f.origin_y,
                           "viewpoints": [[round(v[i], 2), round(v[i + 1], 2), bool(v[i + 2])]
                                          for i in range(0, len(v) - 2, 3)]})
        s = list(msg.stairs)
        with self.lock:
            if self.building is not None:
                self._reset()
            self.maps = maps
            self.floors = max((f["floor"] for f in floors), default=1)
            self.floor_height = msg.floor_height or 2.7
            self.building = {"floors": floors, "floor_height": self.floor_height,
                             "size": [msg.size_x, msg.size_y],
                             "stairs": [[s[i], s[i + 1]] for i in range(0, 8, 2)],
                             "home": [msg.home_x, msg.home_y], "states": STATES, "scout_states": SCOUT_STATES,
                             "units": [{"key": self.drone.key, "name": self.drone.name, "kind": "drone",
                                        "cameras": list(DRONE_CAMERAS)}]
                             + [{"key": r.key, "name": r.name, "kind": "robot", "cameras": list(ROBOT_CAMERAS)}
                                for r in self.robots]}
        self.get_logger().info(f"건물 도면을 받았습니다: {len(floors)}개 층")

    def floor_of(self, z: float, roof: bool = False) -> int:
        return int(min(max(math.floor((z - 0.3) / self.floor_height + 0.5) + 1, 1), self.floors + int(roof)))

    def on_plan(self, msg: TeamPlan):
        with self.lock:
            self.plan = {"floors": [int(f) for f in msg.floors], "owner": [int(o) for o in msg.owner],
                         "scouted": bool(msg.scouted), "t": round(stamp_seconds(msg.stamp), 1)}

    def on_odom(self, r: Robot, msg: Odometry):
        p, q, t = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
        pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
        now = time.monotonic()
        sim = stamp_seconds(msg.header.stamp)
        with self.lock:
            if r.index == 0:
                if sim < self.sim_time - 1.0:        # 시뮬레이터를 다시 띄웠다: 처음부터 다시 적는다
                    self._reset()
                self.sim_time = sim
                if self._rate_ref is None or now - self._rate_ref[0] > 2.0:
                    if self._rate_ref is not None:
                        self.rate = (sim - self._rate_ref[1]) / (now - self._rate_ref[0])
                    self._rate_ref = (now, sim)
            floor = self.floor_of(p.z)
            r.pose = {"x": round(p.x, 3), "y": round(p.y, 3), "z": round(p.z, 3), "yaw": round(yaw, 3),
                      "roll": round(roll, 3), "pitch": round(pitch, 3),
                      "v": round(math.hypot(t.linear.x, t.linear.y), 3), "w": round(t.angular.z, 3),
                      "floor": floor}
            r.pose_wall = now
            if r.last_xy is None:
                r.last_xy = (p.x, p.y)
            step = math.hypot(p.x - r.last_xy[0], p.y - r.last_xy[1])
            if step >= TRAIL_STEP:
                r.distance += step
                r.last_xy = (p.x, p.y)
                trail = r.trail.setdefault(floor, [])
                trail += [round(p.x, 2), round(p.y, 2)]
                if len(trail) > 2 * TRAIL_MAX:
                    del trail[:2 * (TRAIL_MAX // 10)]

    def on_scan(self, r: Robot, msg: LaserScan):
        with self.lock:
            pose = r.pose
        if pose is None:
            return
        c, s = math.cos(pose["yaw"]), math.sin(pose["yaw"])
        ox, oy = pose["x"] + LIDAR_X * c, pose["y"] + LIDAR_X * s
        pts, nearest = [], None
        for i in range(0, len(msg.ranges), 2):
            d = msg.ranges[i]
            if not (msg.range_min < d < msg.range_max):
                continue
            a = pose["yaw"] + msg.angle_min + i * msg.angle_increment
            pts += [round(ox + d * math.cos(a), 2), round(oy + d * math.sin(a), 2)]
            if nearest is None or d < nearest:
                nearest = d
        with self.lock:
            r.scan = {"min": None if nearest is None else round(nearest, 2), "pts": pts, "floor": pose["floor"]}

    def on_cannon(self, r: Robot, msg: CannonCommand):
        with self.lock:
            r.cannon = {"pan": round(msg.pan, 3), "tilt": round(msg.tilt, 3), "spray": bool(msg.spray)}

    def on_detections(self, unit, msg: DetectionArray):
        items = [{"kind": d.kind, "x": round(d.position.x, 2), "y": round(d.position.y, 2),
                  "size": round(d.size, 2), "dist": round(d.distance, 2), "box": [int(v) for v in d.box]}
                 for d in msg.detections]
        with self.lock:
            unit.det = {"w": msg.image_width, "h": msg.image_height, "items": items}
            unit.det_wall = time.monotonic()

    def on_status(self, r: Robot, msg: MissionStatus):
        objects = [{"id": o.id, "kind": o.kind, "floor": o.floor, "status": o.status,
                    "x": round(o.position.x, 2), "y": round(o.position.y, 2), "size": round(o.size, 2),
                    "first": round(o.first_seen, 1), "last": round(o.last_seen, 1), "track": o.track,
                    "moving": bool(o.moving)} for o in msg.objects]
        with self.lock:
            r.status = {"state": msg.state, "label": STATES[msg.state] if msg.state < len(STATES) else "?",
                        "started": msg.started, "paused": msg.paused, "floor": msg.floor, "target": msg.target,
                        "vp_done": msg.viewpoints_done, "vp_total": msg.viewpoints_total,
                        "goal": [round(msg.goal.x, 2), round(msg.goal.y, 2)],
                        "waiting": bool(msg.waiting), "waiting_person": bool(msg.waiting_person),
                        "targets": [int(f) for f in msg.target_floors]}
            r.status_wall = time.monotonic()
            r.objects = objects

    def _add_event(self, unit, t: float, kind: int, text: str, floor: int, ident: int, x: float, y: float):
        self.events.append({"seq": len(self.events) + 1, "unit": unit.key, "t": round(t, 1), "type": kind,
                            "text": text, "floor": floor, "id": ident, "x": round(x, 2), "y": round(y, 2)})

    def on_event(self, r: Robot, msg: MissionEvent):
        with self.lock:
            self._add_event(r, stamp_seconds(msg.stamp), msg.type, EVENTS[msg.type] if msg.type < len(EVENTS) else "?",
                            msg.floor, msg.id, msg.x, msg.y)

    def on_path(self, r: Robot, msg: PathMsg):
        pts = [round(v, 2) for p in msg.poses for v in (p.pose.position.x, p.pose.position.y)]
        with self.lock:
            if pts != r.path:
                r.path = pts
                r.path_version += 1

    def on_drone_odom(self, msg: Odometry):
        p, q, t = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        with self.lock:
            self.drone.pose = {"x": round(p.x, 2), "y": round(p.y, 2), "z": round(p.z, 2), "yaw": round(yaw, 3),
                               "v": round(math.sqrt(t.linear.x ** 2 + t.linear.y ** 2 + t.linear.z ** 2), 2),
                               "vz": round(t.linear.z, 2), "floor": self.floor_of(p.z - 0.5, roof=True)}
            self.drone.pose_wall = time.monotonic()

    def on_drone_status(self, msg: ScoutStatus):
        sightings = [{"id": g.id, "kind": g.kind, "floor": g.floor, "outside": bool(g.outside),
                      "x": round(g.position.x, 2), "y": round(g.position.y, 2), "size": round(g.size, 2),
                      "track": g.track} for g in msg.sightings if g.confirmed]
        with self.lock:
            self.drone.status = {"state": msg.state,
                                 "label": SCOUT_STATES[msg.state] if msg.state < len(SCOUT_STATES) else "?",
                                 "started": msg.started, "paused": msg.paused, "scan_done": msg.scan_done,
                                 "scout": bool(msg.scout), "dispatch": bool(msg.dispatch),
                                 "progress": round(float(msg.progress), 3),
                                 "fire_floors": [int(f) for f in msg.fire_floors],
                                 "summary": [[int(v) for v in msg.summary[i:i + 5]]
                                             for i in range(0, len(msg.summary) - 4, 5)]}
            self.drone.status_wall = time.monotonic()
            self.drone.sightings = sightings

    def on_drone_event(self, msg: MissionEvent):
        if msg.type == SCOUT_STATE_EVENT:
            return
        text = SCOUT_EVENTS[msg.type] if msg.type < len(SCOUT_EVENTS) else "?"
        with self.lock:
            # 드론의 사건은 번호가 로봇의 것과 겹치므로 100 을 더해 구분한다 (화면에서 색을 고를 때 쓴다)
            self._add_event(self.drone, stamp_seconds(msg.stamp), 100 + msg.type, text, msg.floor, msg.id, msg.x, msg.y)

    def on_truth(self, msg: String):
        try:
            truth = json.loads(msg.data)
        except ValueError:
            return
        with self.lock:
            self.truth = truth
            self.truth_version += 1

    # --- 내주는 쪽 -----------------------------------------------------------
    def merged_objects(self) -> list[dict]:
        """로봇들이 찾은 것을 합친다: 같은 층에서 가까이 있는 같은 종류는 한 물체다 (lock 을 잡고 부른다).

        추적 번호가 붙은 사람은 번호로 합친다. 상태는 좋은 쪽을 따른다: 한 로봇이 포기한 불도 다른 로봇이 껐으면 꺼진 불이다.
        ids 는 로봇 번호 → 그 로봇이 붙인 번호다.
        """
        out: list[dict] = []
        for r in self.robots:
            mine = []
            for o in r.objects:
                same = None
                if o["kind"] == PERSON and o["track"] > 0:
                    same = next((s for s in out + mine if s["kind"] == PERSON and s["track"] == o["track"]), None)
                    if same is not None and o["last"] > same["last"]:
                        same.update(floor=o["floor"], x=o["x"], y=o["y"], last=o["last"])
                else:
                    radius = MERGE_RADIUS[o["kind"]]
                    near = [s for s in out if s["kind"] == o["kind"] and s["floor"] == o["floor"]
                            and str(r.index) not in s["ids"]
                            and math.hypot(s["x"] - o["x"], s["y"] - o["y"])
                            < (max(radius, 1.2 * max(s["size"], o["size"])) if o["kind"] == FIRE else radius)]
                    if near:
                        same = min(near, key=lambda s: math.hypot(s["x"] - o["x"], s["y"] - o["y"]))
                        if o["size"] > same["size"]:
                            same.update(x=o["x"], y=o["y"], size=o["size"])
                        if EXTINGUISHED in (same["status"], o["status"]):
                            same["status"] = EXTINGUISHED
                        elif ACTIVE in (same["status"], o["status"]):
                            same["status"] = ACTIVE
                if same is None:
                    mine.append(dict(o, ids={str(r.index): o["id"]}))
                else:
                    same["ids"][str(r.index)] = o["id"]
                    same["moving"] = same["moving"] or o["moving"]
            out += mine
        return out

    def snapshot(self, seen: dict | None = None) -> dict:
        """지금 상태. seen 은 그 화면이 이미 받은 것(사건 번호, 경로 · 정답 판)을 적어 두는 곳이다. 없으면 전부 준다."""
        now = time.monotonic()
        with self.frame_ready:
            frames = {name: seq for name, (seq, _) in self.frames.items()}
        with self.lock:
            units = {}
            d = self.drone
            units[d.key] = {"kind": "drone", "name": d.name, "alive": d.pose is not None and now - d.pose_wall < 1.5,
                            "node": d.status is not None and now - d.status_wall < 1.5,
                            "pose": d.pose, "status": d.status, "sightings": d.sightings,
                            "det": d.det if d.det is not None and now - d.det_wall < 1.5 else None}
            for r in self.robots:
                units[r.key] = {"kind": "robot", "name": r.name, "index": r.index,
                                "alive": r.pose is not None and now - r.pose_wall < 1.5,
                                "node": r.status is not None and now - r.status_wall < 1.5,
                                "pose": r.pose, "status": r.status, "cannon": r.cannon, "scan": r.scan,
                                "dist": round(r.distance, 1), "objects": len(r.objects),
                                "det": r.det if r.det is not None and now - r.det_wall < 0.6 else None}
            out = {"t": round(self.sim_time, 2), "rate": round(self.rate, 2),
                   "sim": any(u["alive"] for u in units.values()),
                   "units": units, "plan": self.plan, "objects": self.merged_objects(), "frames": frames}
            if seen is None:
                seen = {}
            first = not seen
            n = seen.get("events", 0)
            if n > len(self.events):
                n = 0
                out["reset"] = True
            if first or n < len(self.events):
                out["events"] = self.events[n:]
            seen["events"] = len(self.events)
            paths = {r.key: r.path for r in self.robots if seen.get(f"path/{r.key}") != r.path_version}
            for r in self.robots:
                seen[f"path/{r.key}"] = r.path_version
            if paths:
                out["paths"] = paths
            if seen.get("truth") != self.truth_version:
                out["truth"] = self.truth
                seen["truth"] = self.truth_version
            if first or out.get("reset"):
                out["trail"] = {r.key: {str(k): list(v) for k, v in r.trail.items()} for r in self.robots}
        return out

    def send_command(self, command: str, unit: str = "") -> bool:
        if command not in COMMANDS or unit not in ("", self.drone.key, *(r.key for r in self.robots)):
            return False
        text = f"{command} {unit}".strip()
        self.command_pub.publish(String(data=text))
        self.get_logger().info(f"명령: {text}")
        return True


class Handler(BaseHTTPRequestHandler):
    hud: Hud = None
    protocol_version = "HTTP/1.1"
    server_version = "HotdogHUD/0.6"

    def log_message(self, fmt, *args):       # 요청마다 한 줄씩 찍지 않는다
        pass

    def _send(self, body: bytes, kind: str, status: int = 200, extra: dict | None = None):
        self.send_response(status)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        for k, v in (extra or {}).items():
            self.send_header(k, v)
        self.end_headers()
        self.wfile.write(body)

    def _json(self, obj, status: int = 200):
        body = json.dumps(obj, ensure_ascii=False, separators=(",", ":")).encode()
        if len(body) > 2048 and "gzip" in self.headers.get("Accept-Encoding", ""):
            self._send(gzip.compress(body, 5), "application/json; charset=utf-8", status, {"Content-Encoding": "gzip"})
        else:
            self._send(body, "application/json; charset=utf-8", status)

    def do_GET(self):
        hud, path = self.hud, self.path.split("?", 1)[0]
        try:
            if path in STATIC:
                name, kind = STATIC[path]
                self._send((hud.web_dir / name).read_bytes(), kind)
            elif path == "/api/building":
                with hud.lock:
                    building = hud.building
                self._json(building if building else {"floors": []})
            elif path.startswith("/api/map/") and path.endswith(".bin"):
                with hud.lock:
                    data = hud.maps.get(int(path[len("/api/map/"):-4]))
                if data is None:
                    self._send(b"", "text/plain", HTTPStatus.NOT_FOUND)
                else:
                    self._send(data, "application/octet-stream", 200, {"Content-Encoding": "gzip"})
            elif path == "/api/state":
                self._json(hud.snapshot())
            elif path == "/api/stream":
                self._stream()
            elif path.startswith("/stream/") and path.endswith(".mjpg"):
                self._mjpeg(path[len("/stream/"):-5])
            elif path.startswith("/snapshot/") and path.endswith(".jpg"):
                name = path[len("/snapshot/"):-4]
                frame = None
                if hud.want_camera(name):            # 구독을 걸고 첫 그림이 올 때까지 잠깐 기다린다
                    with hud.frame_ready:
                        hud.frame_ready.wait_for(lambda: name in hud.frames, timeout=3.0)
                        frame = hud.frames.get(name)
                if frame is None:
                    self._send(b"", "text/plain", HTTPStatus.NOT_FOUND)
                else:
                    self._send(frame[1], "image/jpeg")
            else:
                self._send(b"", "text/plain", HTTPStatus.NOT_FOUND)
        except (BrokenPipeError, ConnectionResetError):
            pass
        except ValueError:
            self._send(b"", "text/plain", HTTPStatus.BAD_REQUEST)

    def do_POST(self):
        # JSON 으로만 받는다: 다른 사이트의 폼으로는 보낼 수 없는 형식이다
        if self.path != "/api/command" or "application/json" not in self.headers.get("Content-Type", ""):
            self._send(b"", "text/plain", HTTPStatus.BAD_REQUEST)
            return
        try:
            body = json.loads(self.rfile.read(min(int(self.headers.get("Content-Length", 0)), 4096)))
            ok = self.hud.send_command(str(body.get("command", "")), str(body.get("unit", "") or ""))
        except (ValueError, AttributeError):
            ok = False
        self._json({"ok": ok}, 200 if ok else HTTPStatus.BAD_REQUEST)

    def _stream(self):
        """Server-Sent Events: 상태를 1초에 10번 보낸다."""
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Connection", "close")
        self.end_headers()
        self.close_connection = True
        seen: dict = {}
        while rclpy.ok():
            body = json.dumps(self.hud.snapshot(seen), ensure_ascii=False, separators=(",", ":"))
            self.wfile.write(f"data: {body}\n\n".encode())
            self.wfile.flush()
            time.sleep(0.1)

    def _mjpeg(self, name: str):
        hud = self.hud
        if not hud.want_camera(name):
            self._send(b"", "text/plain", HTTPStatus.NOT_FOUND)
            return
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Connection", "close")
        self.end_headers()
        self.close_connection = True
        last = 0
        idle = 0
        while rclpy.ok():
            hud.want_camera(name)            # 보고 있는 동안은 구독을 이어 간다
            with hud.frame_ready:
                hud.frame_ready.wait_for(lambda: hud.frames.get(name, (0, b""))[0] != last, timeout=1.0)
                seq, jpeg = hud.frames.get(name, (0, b""))
            if seq == last or not jpeg:
                # 그림이 오지 않는 동안에도 가끔 빈 줄을 보내 본다: 화면이 떠났으면 여기서 끊긴 것을 안다
                idle += 1
                if idle % 5 == 0:
                    self.wfile.write(b"\r\n")
                    self.wfile.flush()
                continue
            idle = 0
            last = seq
            self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " + str(len(jpeg)).encode()
                             + b"\r\n\r\n" + jpeg + b"\r\n")
            self.wfile.flush()


def main():
    rclpy.init()
    hud = Hud()
    try:
        rclpy.spin(hud)
    except KeyboardInterrupt:
        pass
    finally:
        hud.server.shutdown()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
