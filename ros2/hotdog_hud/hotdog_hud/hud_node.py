#!/usr/bin/env python3
"""Hotdog 웹 HUD 노드: ROS 2 토픽을 모아 브라우저에 보여 준다.

    ros2 run hotdog_hud hud                      # http://127.0.0.1:8080
    ros2 run hotdog_hud hud --ros-args -p port:=9000 -p host:=0.0.0.0

    받는 것   hotdog/building, hotdog/odom, hotdog/scan, hotdog/cannon, hotdog/detections,
              hotdog/mission/status, hotdog/mission/events, hotdog/mission/path,
              hotdog/camera/image_raw/compressed, hotdog/chase/image_raw/compressed, hotdog/sim/truth
    내는 것   hotdog/mission/command              화면의 단추로 보내는 "start" | "pause" | "resume"

rosbridge 없이 돈다: 이 노드가 작은 HTTP 서버를 같이 띄운다 (표준 라이브러리만 쓴다).

    /                     HUD 화면 (web/index.html, hud.css, hud.js)
    /api/building         건물 도면의 크기와 살필 곳 (JSON)
    /api/map/<층>.bin     그 층의 격자 지도 (칸마다 1바이트: 1 = 막힘, 2 = 높은 것, 3 = 둘 다)
    /api/state            지금 상태 전체 (JSON, 한 번)
    /api/stream           상태를 1초에 10번 밀어 준다 (Server-Sent Events)
    /api/command          POST {"command": "pause"}
    /stream/<이름>.mjpg   카메라 영상 (MJPEG). 이름은 body 또는 chase
    /snapshot/<이름>.jpg  카메라 그림 한 장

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
from hotdog_msgs.msg import Building, CannonCommand, DetectionArray, MissionEvent, MissionStatus
from nav_msgs.msg import Odometry, Path as PathMsg
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import CompressedImage, LaserScan
from std_msgs.msg import String

STATES = ["대기", "수색", "둘러보기", "접근", "소화", "계단", "복귀", "완료", "실패", "빠져나오기"]
EVENTS = ["임무 시작", "층 수색 시작", "불 발견", "연기 발견", "사람 발견", "소화 시작", "불 꺼짐", "소화 포기",
          "불이 다시 보임", "살필 곳 건너뜀", "층 수색 끝", "계단 진입", "층 도착", "복귀 시작", "임무 완료",
          "넘어짐", "묶여서 물러남", "임무 실패", "계단에서 굳어 잠깐 섬", "같은 불로 합침"]
COMMANDS = ("start", "pause", "resume")
STATIC = {"/": ("index.html", "text/html; charset=utf-8"),
          "/index.html": ("index.html", "text/html; charset=utf-8"),
          "/hud.css": ("hud.css", "text/css; charset=utf-8"),
          "/hud.js": ("hud.js", "text/javascript; charset=utf-8")}
CAMERAS = {"body": "hotdog/camera/image_raw/compressed", "chase": "hotdog/chase/image_raw/compressed"}
TRAIL_STEP = 0.15        # 지나간 길은 이만큼 움직일 때마다 한 점씩 적는다 (m)
TRAIL_MAX = 6000         # 층마다 남겨 두는 점의 수
LIDAR_X = -0.1           # 몸통 중심에서 라이다까지 (앞쪽이 +, m)


def latched(depth: int = 1) -> QoSProfile:
    return QoSProfile(depth=depth, reliability=QoSReliabilityPolicy.RELIABLE,
                      durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)


def lossy(depth: int = 1) -> QoSProfile:
    """놓쳐도 되는 것(그림, 라이다)을 받을 때: 밀리면 버린다."""
    return QoSProfile(depth=depth, reliability=QoSReliabilityPolicy.BEST_EFFORT)


class Hud(Node):
    def __init__(self):
        super().__init__("hotdog_hud")
        self.host = self.declare_parameter("host", "127.0.0.1").value
        self.port = int(self.declare_parameter("port", 8080).value)
        web = self.declare_parameter("web_dir", "").value
        self.web_dir = Path(web) if web else self._find_web()

        self.lock = threading.Lock()
        self.frame_ready = threading.Condition()
        self.frames: dict[str, tuple[int, bytes]] = {}
        self.building = None                 # /api/building 으로 내줄 것
        self.maps: dict[int, bytes] = {}     # 층 → gzip 으로 줄인 격자
        self.floor_height, self.floors = 2.7, 1
        self.pose = None
        self.pose_wall = 0.0
        self.sim_time = 0.0
        self.rate = 0.0                      # 모의 시간이 실제 시간의 몇 배로 흐르는가
        self._rate_ref = None
        self.distance = 0.0
        self._last_xy = None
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
        self.events: list[dict] = []
        self.truth = None
        self.truth_version = 0

        self.command_pub = self.create_publisher(String, "hotdog/mission/command", 10)
        self.create_subscription(Building, "hotdog/building", self.on_building, latched())
        self.create_subscription(Odometry, "hotdog/odom", self.on_odom, 20)
        self.create_subscription(LaserScan, "hotdog/scan", self.on_scan, lossy(2))
        self.create_subscription(CannonCommand, "hotdog/cannon", self.on_cannon, 10)
        self.create_subscription(DetectionArray, "hotdog/detections", self.on_detections, 10)
        self.create_subscription(MissionStatus, "hotdog/mission/status", self.on_status, 10)
        self.create_subscription(MissionEvent, "hotdog/mission/events", self.on_event, latched(500))
        self.create_subscription(PathMsg, "hotdog/mission/path", self.on_path, 10)
        self.create_subscription(String, "hotdog/sim/truth", self.on_truth, latched())
        for name, topic in CAMERAS.items():
            self.create_subscription(CompressedImage, topic, lambda msg, name=name: self.on_image(name, msg), lossy(1))

        handler = type("Handler", (Handler,), {"hud": self})
        self.server = ThreadingHTTPServer((self.host, self.port), handler)
        self.server.daemon_threads = True
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.get_logger().info(f"HUD: http://{self.host}:{self.port}  (화면 파일: {self.web_dir})")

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
            if self.building is not None:        # 시뮬레이터를 다시 띄웠다: 지난 임무의 기록을 지운다
                self.trail, self.events, self.distance, self._last_xy, self._rate_ref = {}, [], 0.0, None, None
                self.objects, self.path, self.status = [], [], None
                self.path_version += 1
            self.maps = maps
            self.floors = max((f["floor"] for f in floors), default=1)
            self.floor_height = msg.floor_height or 2.7
            self.building = {"floors": floors, "floor_height": self.floor_height,
                             "stairs": [[s[i], s[i + 1]] for i in range(0, 8, 2)],
                             "home": [msg.home_x, msg.home_y], "states": STATES}
        self.get_logger().info(f"건물 도면을 받았습니다: {len(floors)}개 층")

    def floor_of(self, z: float) -> int:
        return int(min(max(math.floor((z - 0.3) / self.floor_height + 0.5) + 1, 1), self.floors))

    def on_odom(self, msg: Odometry):
        p, q, t = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
        pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
        now = time.monotonic()
        sim = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        with self.lock:
            floor = self.floor_of(p.z)
            self.pose = {"x": round(p.x, 3), "y": round(p.y, 3), "z": round(p.z, 3), "yaw": round(yaw, 3),
                         "roll": round(roll, 3), "pitch": round(pitch, 3),
                         "v": round(math.hypot(t.linear.x, t.linear.y), 3), "w": round(t.angular.z, 3),
                         "floor": floor}
            self.pose_wall = now
            if sim < self.sim_time - 1.0:            # 시뮬레이터를 다시 띄웠다: 처음부터 다시 적는다
                self.trail, self.events, self.distance, self._last_xy, self._rate_ref = {}, [], 0.0, None, None
                self.objects, self.path, self.status = [], [], None
                self.path_version += 1
            self.sim_time = sim
            if self._rate_ref is None or now - self._rate_ref[0] > 2.0:
                if self._rate_ref is not None:
                    self.rate = (sim - self._rate_ref[1]) / (now - self._rate_ref[0])
                self._rate_ref = (now, sim)
            if self._last_xy is None:
                self._last_xy = (p.x, p.y)
            step = math.hypot(p.x - self._last_xy[0], p.y - self._last_xy[1])
            if step >= TRAIL_STEP:
                self.distance += step
                self._last_xy = (p.x, p.y)
                trail = self.trail.setdefault(floor, [])
                trail += [round(p.x, 2), round(p.y, 2)]
                if len(trail) > 2 * TRAIL_MAX:
                    del trail[:2 * (TRAIL_MAX // 10)]

    def on_scan(self, msg: LaserScan):
        with self.lock:
            pose = self.pose
        if pose is None:
            return
        c, s = math.cos(pose["yaw"]), math.sin(pose["yaw"])
        ox, oy = pose["x"] + LIDAR_X * c, pose["y"] + LIDAR_X * s
        pts, nearest = [], None
        for i in range(0, len(msg.ranges), 2):
            r = msg.ranges[i]
            if not (msg.range_min < r < msg.range_max):
                continue
            a = pose["yaw"] + msg.angle_min + i * msg.angle_increment
            pts += [round(ox + r * math.cos(a), 2), round(oy + r * math.sin(a), 2)]
            if nearest is None or r < nearest:
                nearest = r
        with self.lock:
            self.scan = {"min": None if nearest is None else round(nearest, 2), "pts": pts, "floor": pose["floor"]}

    def on_cannon(self, msg: CannonCommand):
        with self.lock:
            self.cannon = {"pan": round(msg.pan, 3), "tilt": round(msg.tilt, 3), "spray": bool(msg.spray)}

    def on_detections(self, msg: DetectionArray):
        items = [{"kind": d.kind, "x": round(d.position.x, 2), "y": round(d.position.y, 2),
                  "size": round(d.size, 2), "dist": round(d.distance, 2), "box": [int(v) for v in d.box]}
                 for d in msg.detections]
        with self.lock:
            self.det = {"w": msg.image_width, "h": msg.image_height, "items": items}
            self.det_wall = time.monotonic()

    def on_status(self, msg: MissionStatus):
        objects = [{"id": o.id, "kind": o.kind, "floor": o.floor, "status": o.status,
                    "x": round(o.position.x, 2), "y": round(o.position.y, 2), "size": round(o.size, 2),
                    "first": round(o.first_seen, 1)} for o in msg.objects]
        with self.lock:
            self.status = {"state": msg.state, "label": STATES[msg.state] if msg.state < len(STATES) else "?",
                           "started": msg.started, "paused": msg.paused, "floor": msg.floor, "target": msg.target,
                           "vp_done": msg.viewpoints_done, "vp_total": msg.viewpoints_total,
                           "goal": [round(msg.goal.x, 2), round(msg.goal.y, 2)]}
            self.status_wall = time.monotonic()
            self.objects = objects

    def on_event(self, msg: MissionEvent):
        with self.lock:
            self.events.append({"seq": len(self.events) + 1, "t": round(msg.stamp.sec + msg.stamp.nanosec * 1e-9, 1),
                                "type": msg.type, "text": EVENTS[msg.type] if msg.type < len(EVENTS) else "?",
                                "floor": msg.floor, "id": msg.id, "x": round(msg.x, 2), "y": round(msg.y, 2)})

    def on_path(self, msg: PathMsg):
        pts = [round(v, 2) for p in msg.poses for v in (p.pose.position.x, p.pose.position.y)]
        with self.lock:
            if pts != self.path:
                self.path = pts
                self.path_version += 1

    def on_truth(self, msg: String):
        try:
            truth = json.loads(msg.data)
        except ValueError:
            return
        with self.lock:
            self.truth = truth
            self.truth_version += 1

    def on_image(self, name: str, msg: CompressedImage):
        with self.frame_ready:
            seq = self.frames.get(name, (0, b""))[0] + 1
            self.frames[name] = (seq, bytes(msg.data))
            self.frame_ready.notify_all()

    # --- 내주는 쪽 -----------------------------------------------------------
    def snapshot(self, seen: dict | None = None) -> dict:
        """지금 상태. seen 은 그 화면이 이미 받은 것(사건 번호, 경로 · 정답 판)을 적어 두는 곳이다. 없으면 전부 준다."""
        now = time.monotonic()
        with self.lock:
            out = {"t": round(self.sim_time, 2), "rate": round(self.rate, 2), "dist": round(self.distance, 1),
                   "sim": self.pose is not None and now - self.pose_wall < 1.5,
                   "mission": self.status is not None and now - self.status_wall < 1.5,
                   "cameras": sorted(self.frames),
                   "pose": self.pose, "status": self.status, "cannon": self.cannon, "objects": self.objects,
                   "scan": self.scan,
                   "det": self.det if self.det is not None and now - self.det_wall < 0.6 else None}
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
            if seen.get("path") != self.path_version:
                out["path"] = self.path
                seen["path"] = self.path_version
            if seen.get("truth") != self.truth_version:
                out["truth"] = self.truth
                seen["truth"] = self.truth_version
            if first or out.get("reset"):
                out["trail"] = {str(k): list(v) for k, v in self.trail.items()}
        return out

    def send_command(self, command: str) -> bool:
        if command not in COMMANDS:
            return False
        self.command_pub.publish(String(data=command))
        self.get_logger().info(f"명령: {command}")
        return True


class Handler(BaseHTTPRequestHandler):
    hud: Hud = None
    protocol_version = "HTTP/1.1"
    server_version = "HotdogHUD/0.5"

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
                frame = hud.frames.get(path[len("/snapshot/"):-4])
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
            ok = self.hud.send_command(str(body.get("command", "")))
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
        if name not in CAMERAS:
            self._send(b"", "text/plain", HTTPStatus.NOT_FOUND)
            return
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Connection", "close")
        self.end_headers()
        self.close_connection = True
        last = 0
        while rclpy.ok():
            with hud.frame_ready:
                hud.frame_ready.wait_for(lambda: hud.frames.get(name, (0, b""))[0] != last, timeout=1.0)
                seq, jpeg = hud.frames.get(name, (0, b""))
            if seq == last:
                continue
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
