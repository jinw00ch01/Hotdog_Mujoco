"""임무 상태기계와 정찰 판단부를 ROS 2 토픽 너머의 노드(C++, ros2/hotdog_mission)에 맡기는 연결부.

MissionRunner 는 원래 같은 프로세스 안의 C++ 라이브러리(MissionCore)를 부른다. RosBrain 은 그것과 같은 모양을
하고 있지만, step() 이 하는 일은 이렇다 (토픽은 로봇의 네임스페이스 hotdog1, hotdog2 아래에 있다).

    1. 이번 틱의 감지 결과(detections), 둘레에 보이는 사람(people), 로봇 자세(odom)를 내보낸다
    2. 임무 노드가 그 odom 으로 만든 명령(cmd_vel, cannon)이 돌아오기를 기다린다
    3. 받은 명령과 가장 최근의 임무 상태(mission/status)를 Output 으로 돌려준다

2번이 "발맞춤(lockstep)" 이다. 물대포 명령에는 그 명령을 만들 때 쓴 odom 의 시각이 적혀 있어서, 같은 시각의
답이 올 때까지 물리 계산을 멈추고 기다린다. 그래서 시뮬레이션을 실제 시간보다 빨리 돌려도 결과가 같다.
임무 노드가 없거나 답이 늦으면(wait 초) 기다리지 않고 지나가고, 명령이 0.5초 넘게 끊기면 로봇을 세운다.

로봇이 여러 대면 RosBrain 도 여러 개고, 한 틱 안에서 번호 순서로 한 대씩 묻는다. 다른 로봇의 자리와 계단 차지,
끈 불은 여기서 전하지 않는다: 임무 노드끼리 토픽(peer, mission/events)으로 직접 주고받는다.

RosScoutBrain 은 드론의 정찰 판단부(ScoutCore) 자리에 들어간다: drone/odom 과 drone/detections 를 내고,
정찰 노드가 준 drone/goal 을 비행 제어기에 넘긴다.
"""

from __future__ import annotations

import time as walltime

import numpy as np
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Twist
from types import SimpleNamespace

from hotdog_msgs.msg import (Building, CannonCommand, Detection, DetectionArray, DroneGoal, FloorMap, MissionEvent,
                             MissionStatus, Person, PersonArray, ScoutStatus)
from nav_msgs.msg import Odometry, Path
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import String

from ..mission import core

MAP_FRAME = "map"
BASE_FRAME = "base_link"
COMMAND_TIMEOUT = 0.5        # 명령이 이만큼(실제 시간, 초) 끊기면 로봇을 세운다


def latched(depth: int = 1) -> QoSProfile:
    """늦게 붙은 구독자도 마지막 메시지를 받는 QoS (transient local)."""
    return QoSProfile(depth=depth, reliability=QoSReliabilityPolicy.RELIABLE,
                      durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)


def stamp_of(t: float) -> Time:
    ns = int(round(t * 1e9))
    return Time(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000)


def seconds_of(stamp: Time) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


def namespace_of(index: int) -> str:
    """로봇 번호(0 부터) → 토픽 네임스페이스."""
    return f"hotdog{index + 1}"


class Link:
    """시뮬레이터 노드 하나와 그 실행기. 로봇들의 RosBrain 과 드론의 RosScoutBrain 이 같이 쓴다."""

    def __init__(self, node):
        self.node = node
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(node)
        self.callbacks = 0               # 처리한 구독 콜백의 수 (와 있는 메시지를 다 처리했는지 볼 때 쓴다)

    def drain(self):
        """와 있는 메시지를 모두 처리한다 (기다리지 않는다)."""
        while True:
            n = self.callbacks
            self.executor.spin_once(timeout_sec=0.0)
            if self.callbacks == n:
                return

    def wait(self, done, timeout: float) -> bool:
        """done() 이 참이 될 때까지 메시지를 처리하며 기다린다. 시간 안에 됐는지를 돌려준다."""
        deadline = walltime.monotonic() + timeout
        while not done():
            left = deadline - walltime.monotonic()
            if left <= 0.0:
                return False
            self.executor.spin_once(timeout_sec=left)
        return True


class RosBrain:
    def __init__(self, link: Link, scene, config: core.Config, lockstep: bool = True, wait: float = 0.2,
                 handshake: float = 10.0):
        """scene: 이 로봇을 가리키는 장면 (scene.view(i)). 토픽은 그 로봇의 네임스페이스(hotdog1, hotdog2) 아래다."""
        self.link, self.node, self.scene, self.config = link, link.node, scene, config
        node = link.node
        self.ns = ns = namespace_of(scene.index)
        self.base_frame = f"{ns}/{BASE_FRAME}"
        self.lockstep, self.wait, self.handshake = lockstep, wait, handshake
        self.base = scene.model.body(scene.robot.base_body).id
        self.executor = link.executor
        self.detector = None             # 상자를 같이 내보내려면 CameraDetector 를 넣어 둔다
        self.on_state = None             # odom 을 내보내기 직전에 부른다 (같은 시각의 다른 센서를 내보낼 자리)

        self.building = Building()
        self.building.floor_height = float(scene.cfg.floor_height)
        self.building.size_x, self.building.size_y = float(scene.cfg.size_x), float(scene.cfg.size_y)
        self.building.stair_hold_up = float(config.stair_hold_up)
        self.building.stair_hold_down = float(config.stair_hold_down)
        self._floors: dict[int, FloorMap] = {}
        self.building_pub = node.create_publisher(Building, f"{ns}/building", latched())
        self.odom_pub = node.create_publisher(Odometry, f"{ns}/odom", 50)
        self.detection_pub = node.create_publisher(DetectionArray, f"{ns}/detections", 10)
        self.people_pub = node.create_publisher(PersonArray, f"{ns}/people", 10)
        self._people = None              # 아직 내보내지 않은, 지금 보이는 사람들 (set_people)
        self.command_pub = node.create_publisher(String, f"{ns}/mission/command", 10)
        # 구독은 만든 순서대로 처리된다: 속도 명령을 물대포 명령보다 먼저 받도록 먼저 만든다
        node.create_subscription(Twist, f"{ns}/cmd_vel", self._on_cmd, 10)
        node.create_subscription(CannonCommand, f"{ns}/cannon", self._on_cannon, 10)
        node.create_subscription(MissionStatus, f"{ns}/mission/status", self._on_status, 10)
        node.create_subscription(MissionEvent, f"{ns}/mission/events", self._on_event, latched(500))
        node.create_subscription(Path, f"{ns}/mission/path", self._on_path, 10)

        self.out = core.Output()
        self.out.floor = 1
        self.out.target = -1
        self._events: list[core.Event] = []
        self._objects: list[core.CObject] = []
        self._path = np.zeros((0, 2))
        self._ready = False              # start() 에서 도면을 보내고 임무 노드와 맞춘 뒤에야 받은 것을 쓴다
        self._ack = False                # 임무 노드가 이번 도면을 받았다고 알렸는가
        self.mission_started = False     # 임무 노드가 임무를 시작했다고 알렸는가
        self.started_at: float | None = None     # 임무를 시작한 모의 시각 ("임무 시작" 사건)
        self.assigned: list[int] = []    # 임무 노드가 알린, 이 로봇이 맡은 층
        self._reply = None               # 가장 최근에 받은 물대포 명령의 시각 (sec, nanosec)
        self._last_command = 0.0         # 명령을 마지막으로 받은 때 (실제 시간)
        self.alive = False               # 임무 노드가 답하고 있는가
        self.status_seen = False
        self.ticks = self.missed = 0
        self._missed_run = 0
        self.wait_time = 0.0             # 답을 기다리느라 쓴 실제 시간의 합 (초)

    # --- MissionCore 와 같은 준비 함수: 건물 도면을 모아 두었다가 start() 에서 내보낸다 ------------
    def set_floor_map(self, floor: int, occ: np.ndarray, high: np.ndarray | None, res: float, x0: float, y0: float):
        f = FloorMap()
        f.floor = int(floor)
        f.height, f.width = (int(n) for n in occ.shape)
        f.resolution, f.origin_x, f.origin_y = float(res), float(x0), float(y0)
        f.occupied = np.ascontiguousarray(occ, dtype=np.uint8).tobytes()
        if high is not None:
            f.high = np.ascontiguousarray(high, dtype=np.uint8).tobytes()
        self._floors[int(floor)] = f

    def set_viewpoints(self, floor: int, points):
        self._floors[int(floor)].viewpoints = [float(v) for x, y, scan in points for v in (x, y, 1.0 if scan else 0.0)]

    def set_stairs(self, a_foot, a_top, b_top, b_foot):
        self.building.stairs = [float(v) for p in (a_foot, a_top, b_top, b_foot) for v in p]

    def set_stair_zone(self, x0: float, y0: float, x1: float, y1: float):
        self.building.stair_zone = [float(x0), float(y0), float(x1), float(y1)]

    def set_targets(self, floors):
        self.building.target_floors = [int(f) for f in floors]

    # 팀일 때 Team 이 부르는 것들. 여기서는 할 일이 없다: 로봇마다 맡을 층은 정찰 · 배정 노드가 team/plan 으로 알리고,
    # 다른 로봇의 자리 · 계단 차지 · 끈 불은 임무 노드끼리 직접 주고받는다
    def set_peer_floors(self, floors):
        del floors

    def set_peers(self, peers):
        del peers

    def note_fire_out(self, floor: int, x: float, y: float, size: float = 0.5):
        del floor, x, y, size

    def set_home(self, x: float, y: float):
        self.building.home_x, self.building.home_y = float(x), float(y)

    def start(self, floor: int, x: float, y: float, time: float):
        """도면을 내보낸다. 임무 노드는 도면과 첫 odom 을 받으면 스스로 시작한다 (autostart 를 끄면 "start" 명령을
        기다린다. 그 명령은 HUD 의 시작 단추나 `ros2 topic pub` 으로 보낸다)."""
        del floor, x, y, time
        self.building.floors = [self._floors[k] for k in sorted(self._floors)]
        self._ready = self._ack = False
        self.building_pub.publish(self.building)
        # 임무 노드가 이 도면으로 임무를 (다시) 준비했다고 알릴 때까지 기다린다. 그 전에 온 것은 지난 실행의
        # 것일 수 있어서 (임무 노드를 그대로 두고 시뮬레이터만 다시 띄웠을 때) 쓰지 않고 버린다
        if self.node.count_publishers(f"{self.ns}/cannon") > 0:       # 임무 노드가 떠 있을 때만
            if self.link.wait(lambda: self._ack, self.handshake):
                self.drain()
            else:
                self.node.get_logger().warn(f"{self.ns}: 임무 노드가 건물 도면을 받았다는 답이 없습니다. 그대로 진행합니다.")
        self._events.clear()
        self._ready = True

    def set_people(self, people):
        """지금 보이는 사람들 (CMover 들). 다음 틱에 odom 보다 먼저 내보낸다."""
        self._people = list(people)

    def set_paused(self, paused: bool):
        self.command("pause" if paused else "resume")

    def command(self, text: str):
        self.command_pub.publish(String(data=text))

    def close(self):
        pass

    # --- 받는 쪽 -------------------------------------------------------------
    def _on_cmd(self, msg: Twist):
        self.link.callbacks += 1
        if not self._ready:
            return
        self._last_command = walltime.monotonic()
        self.out.vx, self.out.vy, self.out.wz = msg.linear.x, msg.linear.y, msg.angular.z

    def _on_cannon(self, msg: CannonCommand):
        self.link.callbacks += 1
        if not self._ready:
            return
        self._last_command = walltime.monotonic()
        self._reply = (msg.stamp.sec, msg.stamp.nanosec)
        self.out.pan, self.out.tilt, self.out.spray = float(msg.pan), float(msg.tilt), int(msg.spray)
        if not self.alive:
            self.alive = True
            self._missed_run = 0

    def _on_status(self, msg: MissionStatus):
        self.link.callbacks += 1
        if not self._ready:
            # 도면을 받은 임무 노드는 "아직 시작 전" 상태를 한 번 알린다. 지난 임무의 상태는 시작된 것으로 온다
            self._ack = self._ack or not msg.started
            return
        self.status_seen = True
        self.mission_started = bool(msg.started)
        self.assigned = [int(f) for f in msg.target_floors]
        o = self.out
        o.state, o.floor, o.target = int(msg.state), int(msg.floor), int(msg.target)
        o.viewpoints_done, o.viewpoints_total = int(msg.viewpoints_done), int(msg.viewpoints_total)
        o.goal_x, o.goal_y = msg.goal.x, msg.goal.y
        o.waiting_person = int(msg.waiting_person)
        o.waiting = int(msg.waiting)
        self._objects = [core.CObject(m.id, m.kind, m.floor, m.status, m.position.x, m.position.y, m.position.z,
                                      m.size, m.first_seen, m.last_seen, m.track, int(m.moving))
                         for m in msg.objects]

    def _on_event(self, msg: MissionEvent):
        self.link.callbacks += 1
        if not self._ready:
            return
        e = core.Event(int(msg.type), int(msg.floor), int(msg.id), msg.x, msg.y, seconds_of(msg.stamp))
        if e.type == core.EV_START and self.started_at is None:
            self.started_at = e.time
        self._events.append(e)

    def _on_path(self, msg: Path):
        self.link.callbacks += 1
        if not self._ready:
            return
        self._path = np.array([[p.pose.position.x, p.pose.position.y] for p in msg.poses]).reshape(-1, 2)

    # --- 한 틱 ---------------------------------------------------------------
    def odometry(self, stamp: Time) -> Odometry:
        r, d = self.scene.robot, self.scene.data
        a, v = r.base_qadr, r.base_vadr
        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = MAP_FRAME
        msg.child_frame_id = self.base_frame
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        p.x, p.y, p.z = (float(x) for x in d.qpos[a:a + 3])
        q.w, q.x, q.y, q.z = (float(x) for x in d.qpos[a + 3:a + 7])
        # 자유 관절의 속도는 선속도가 세계 기준, 각속도가 몸 기준이다. twist 는 몸(child_frame_id) 기준으로 낸다
        lin = d.xmat[self.base].reshape(3, 3).T @ d.qvel[v:v + 3]
        t = msg.twist.twist
        t.linear.x, t.linear.y, t.linear.z = (float(x) for x in lin)
        t.angular.x, t.angular.y, t.angular.z = (float(x) for x in d.qvel[v + 3:v + 6])
        return msg

    def detections(self, stamp: Time, dets) -> DetectionArray:
        msg = DetectionArray()
        msg.header.stamp = stamp
        msg.header.frame_id = MAP_FRAME
        seen = getattr(self.detector, "last", None)
        boxed = seen is not None and len(seen) == len(dets)
        if boxed:
            msg.image_width, msg.image_height = int(self.detector.width), int(self.detector.height)
        for i, d in enumerate(dets):
            m = Detection()
            m.kind = int(d.kind)
            m.position.x, m.position.y, m.position.z = float(d.x), float(d.y), float(d.z)
            m.size = float(d.size)
            m.track, m.upright = int(d.track), bool(d.upright)
            if boxed:
                m.distance = float(seen[i].distance)
                m.box = [int(v) for v in seen[i].box]
            msg.detections.append(m)
        return msg

    def publish_state(self, time: float, dets=None) -> Time:
        """이번 틱의 감지 결과와 자세를 내보낸다 (답을 기다리지 않는다)."""
        stamp = stamp_of(time)
        if dets is not None:
            self.detection_pub.publish(self.detections(stamp, dets))
        if self._people is not None:
            msg = PersonArray()
            msg.header.stamp = stamp
            msg.header.frame_id = MAP_FRAME
            for p in self._people:
                m = Person()
                m.id = int(p.id)
                m.position.x, m.position.y, m.position.z = float(p.x), float(p.y), float(p.z)
                m.vx, m.vy = float(p.vx), float(p.vy)
                msg.people.append(m)
            self.people_pub.publish(msg)
            self._people = None
        if self.on_state is not None:
            self.on_state(time, stamp)
        self.odom_pub.publish(self.odometry(stamp))
        return stamp

    def drain(self):
        """와 있는 메시지를 모두 처리한다 (기다리지 않는다)."""
        self.link.drain()

    def step(self, time: float, x: float, y: float, z: float, yaw: float, up_z: float, detections=None) -> core.Output:
        del x, y, z, yaw, up_z           # 자세는 odom 메시지에 시뮬레이터에서 바로 옮겨 적는다
        stamp = self.publish_state(time, detections)
        self.ticks += 1
        if self.lockstep and self.alive:
            key = (stamp.sec, stamp.nanosec)
            t0 = walltime.monotonic()
            deadline = t0 + self.wait
            while self._reply != key:
                left = deadline - walltime.monotonic()
                if left <= 0.0:
                    self.missed += 1
                    self._missed_run += 1
                    if self._missed_run >= 25:      # 임무 노드가 사라졌다: 다시 답이 올 때까지 기다리지 않는다
                        self.alive = False
                        self.node.get_logger().warn(f"{self.ns}: 임무 노드의 답이 끊겼습니다. 기다리지 않고 진행합니다.")
                    break
                self.executor.spin_once(timeout_sec=left)
            else:
                self._missed_run = 0
            self.wait_time += walltime.monotonic() - t0
        self.drain()
        if walltime.monotonic() - self._last_command > COMMAND_TIMEOUT:
            self.out.vx = self.out.vy = self.out.wz = 0.0
            self.out.spray = 0
        return self.out

    # --- 임무가 알고 있는 것 -------------------------------------------------
    def events(self) -> list[core.Event]:
        out, self._events = self._events, []
        return out

    def objects(self) -> list[core.CObject]:
        return list(self._objects)

    def path(self) -> np.ndarray:
        return self._path

    def viewpoints(self, floor: int) -> list[tuple[float, float, bool, int]]:
        v = self._floors[int(floor)].viewpoints
        return [(v[i], v[i + 1], bool(v[i + 2]), 0) for i in range(0, len(v) - 2, 3)]


class RosScoutBrain:
    """드론의 정찰 판단부 자리에 들어가는 것 (ScoutCore 와 같은 모양). 판단은 토픽 너머의 정찰 노드가 한다.

    step() 은 드론 자세(drone/odom)와 이번 틱의 감지 결과(drone/detections)를 내보내고, 정찰 노드가 그 odom 으로 만든
    drone/goal 을 기다렸다가 돌려준다. 정찰을 언제 시작할지는 정찰 노드가 정한다 (autostart 또는 team/command).
    그 전에는 state 가 "대기" 로 오고 드론은 이착륙장에 앉아 있다.
    """

    NS = "drone"

    def __init__(self, link: Link, scene, config=None, lockstep: bool = True, wait: float = 0.2,
                 handshake: float = 10.0):
        del config                       # 정찰 경로의 설정은 정찰 노드가 건물 도면에서 만든다
        self.link, self.node, self.scene = link, link.node, scene
        node, ns = link.node, self.NS
        self.lockstep, self.wait, self.handshake = lockstep, wait, handshake
        self.base_frame = f"{ns}/{BASE_FRAME}"
        self.on_state = None             # odom 을 내보내기 직전에 부른다 (드론 카메라 그림을 내보낼 자리)
        self.detector = None             # 상자를 같이 내보내려면 AerialDetector 를 넣어 둔다
        self.odom_pub = node.create_publisher(Odometry, f"{ns}/odom", 50)
        self.detection_pub = node.create_publisher(DetectionArray, f"{ns}/detections", 10)
        node.create_subscription(DroneGoal, f"{ns}/goal", self._on_goal, 10)
        node.create_subscription(ScoutStatus, f"{ns}/status", self._on_status, 10)
        node.create_subscription(MissionEvent, f"{ns}/events", self._on_event, latched(500))
        self.out = core.ScoutOutput()
        self._events: list[core.Event] = []
        self._sightings: list[SimpleNamespace] = []
        self._fire_floors: list[int] = []
        self._summary: list[SimpleNamespace] = []
        self._ready = self._ack = False
        self._reply = None
        self.alive = False
        self.scout_started = False       # 정찰 노드가 정찰을 시작했다고 알렸는가
        self.ticks = self.missed = 0
        self._missed_run = 0
        self.wait_time = 0.0

    # --- ScoutCore 와 같은 함수들 ----------------------------------------------
    def start(self, pad_x: float, pad_y: float, time: float):
        """정찰 노드가 건물 도면으로 정찰을 준비했다고 알릴 때까지 기다린다 (도면은 Hotdog1 의 RosBrain 이 먼저 낸다)."""
        del pad_x, pad_y, time
        self._ready = False              # _ack 는 지우지 않는다: 도면은 로봇의 start 가 먼저 냈고 답이 이미 와 있을 수 있다
        if self.node.count_publishers(f"{self.NS}/goal") > 0:        # 정찰 노드가 떠 있을 때만
            if self.link.wait(lambda: self._ack, self.handshake):
                self.link.drain()
            else:
                self.node.get_logger().warn("정찰 노드가 건물 도면을 받았다는 답이 없습니다. 그대로 진행합니다.")
        self._events.clear()
        self._ready = True

    def close(self):
        pass

    def _on_goal(self, msg: DroneGoal):
        self.link.callbacks += 1
        if not self._ready:
            return
        self._reply = (msg.stamp.sec, msg.stamp.nanosec)
        o = self.out
        if msg.fly:
            o.x, o.y, o.z = msg.position.x, msg.position.y, msg.position.z
            o.yaw, o.speed = float(msg.yaw), float(msg.speed)
            if o.state == core.SCOUT_IDLE:       # 상태 메시지보다 명령이 먼저 왔다: 일단 떠오르는 중으로 본다
                o.state = core.SCOUT_TAKEOFF
        if not self.alive:
            self.alive = True
            self._missed_run = 0

    def _on_status(self, msg: ScoutStatus):
        self.link.callbacks += 1
        if not self._ready:
            self._ack = self._ack or not msg.started
            return
        self.scout_started = bool(msg.started)
        self.out.state, self.out.progress = int(msg.state), float(msg.progress)
        self._fire_floors = [int(f) for f in msg.fire_floors]
        v = list(msg.summary)
        self._summary = [SimpleNamespace(floor=v[i], fires=v[i + 1], smokes=v[i + 2], people=v[i + 3], plumes=v[i + 4])
                         for i in range(0, len(v) - 4, 5)]
        self._sightings = [SimpleNamespace(id=g.id, kind=int(g.kind), floor=g.floor, outside=int(g.outside),
                                           confirmed=int(g.confirmed), x=g.position.x, y=g.position.y, z=g.position.z,
                                           size=float(g.size), frames=g.frames, track=g.track)
                           for g in msg.sightings]

    def _on_event(self, msg: MissionEvent):
        self.link.callbacks += 1
        if not self._ready:
            return
        self._events.append(core.Event(int(msg.type), int(msg.floor), int(msg.id), msg.x, msg.y,
                                       seconds_of(msg.stamp)))

    def odometry(self, stamp: Time) -> Odometry:
        drone, d = self.scene.drone, self.scene.data
        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = MAP_FRAME
        msg.child_frame_id = self.base_frame
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        p.x, p.y, p.z = (float(x) for x in d.qpos[drone.qadr:drone.qadr + 3])
        q.w, q.x, q.y, q.z = (float(x) for x in d.qpos[drone.qadr + 3:drone.qadr + 7])
        lin = drone.rot(d).T @ d.qvel[drone.vadr:drone.vadr + 3]          # 몸 기준 속도
        t = msg.twist.twist
        t.linear.x, t.linear.y, t.linear.z = (float(x) for x in lin)
        t.angular.x, t.angular.y, t.angular.z = (float(x) for x in d.qvel[drone.vadr + 3:drone.vadr + 6])
        return msg

    def publish_state(self, time: float, detections=None) -> Time:
        stamp = stamp_of(time)
        if detections is not None:
            msg = DetectionArray()
            msg.header.stamp = stamp
            msg.header.frame_id = MAP_FRAME
            seen = getattr(self.detector, "last", None)
            boxed = seen is not None and len(seen) == len(detections)
            if boxed:
                msg.image_width, msg.image_height = int(self.detector.width), int(self.detector.height)
            for i, (kind, x, y, z, size, floor, outside, track) in enumerate(detections):
                m = Detection()
                m.kind = int(kind)
                m.position.x, m.position.y, m.position.z = float(x), float(y), float(z)
                m.size = float(size)
                m.floor, m.outside, m.track = int(floor), bool(outside), int(track)
                if boxed:
                    m.distance = float(seen[i].distance)
                    if seen[i].camera == self.scene.drone.front_cam:      # 상자는 앞 카메라 그림의 것만 낸다
                        m.box = [int(v) for v in seen[i].box]
                msg.detections.append(m)
            self.detection_pub.publish(msg)
        if self.on_state is not None:
            self.on_state(time, stamp)
        self.odom_pub.publish(self.odometry(stamp))
        return stamp

    def step(self, time: float, x: float, y: float, z: float, detections=None) -> core.ScoutOutput:
        del x, y, z
        stamp = self.publish_state(time, detections)
        self.ticks += 1
        if self.lockstep and self.alive:
            key = (stamp.sec, stamp.nanosec)
            t0 = walltime.monotonic()
            if self.link.wait(lambda: self._reply == key, self.wait):
                self._missed_run = 0
            else:
                self.missed += 1
                self._missed_run += 1
                if self._missed_run >= 25:
                    self.alive = False
                    self.node.get_logger().warn("정찰 노드의 답이 끊겼습니다. 기다리지 않고 진행합니다.")
            self.wait_time += walltime.monotonic() - t0
        self.link.drain()
        return self.out

    def events(self) -> list[core.Event]:
        out, self._events = self._events, []
        return out

    def sightings(self) -> list[SimpleNamespace]:
        return list(self._sightings)

    def fire_floors(self) -> list[int]:
        return list(self._fire_floors)

    def summary(self) -> list[SimpleNamespace]:
        return list(self._summary)
