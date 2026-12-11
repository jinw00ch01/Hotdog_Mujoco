"""시뮬레이터 노드 (hotdog_sim): MuJoCo 건물과 드론 · 로봇들을 돌리면서 센서를 ROS 2 토픽으로 내보내고 명령을 받는다.

로봇마다의 토픽은 네임스페이스 hotdog1, hotdog2 아래에, 드론의 토픽은 drone 아래에 있다.

    내는 것   /clock                                모의 시간
              /tf, /tf_static                       map → hotdogN/base_link → lidar_link · camera_link · imu_link, map → drone/base_link
              hotdogN/odom                          로봇 자세와 속도 (50 Hz)
              hotdogN/imu                           IMU (50 Hz)
              hotdogN/joint_states                  다리 12개와 물대포 2개 관절 (50 Hz)
              hotdogN/scan                          2차원 라이다 360점 (10 Hz)
              hotdogN/camera/image_raw/compressed   Body 카메라 (JPEG, 10 Hz. 구독자가 있을 때만 그린다)
              hotdogN/chase/image_raw/compressed    추적 카메라 (JPEG, 10 Hz. 구독자가 있을 때만)
              hotdogN/detections                    카메라가 본 불 · 연기 · 사람 (5 Hz)
              hotdogN/people                        둘레에 보이는, 서 있거나 걷는 사람 (10 Hz)
              hotdogN/building                      건물 도면 (한 번)
              drone/odom                            드론 자세와 속도 (50 Hz)
              drone/detections                      드론 카메라가 본 것 (정찰 중 5 Hz, 지켜보는 동안 1 Hz)
              drone/camera/image_raw/compressed     드론 앞 카메라 (JPEG, 10 Hz. 구독자가 있을 때만)
              drone/down/image_raw/compressed       드론 아래 카메라 (JPEG, 10 Hz. 구독자가 있을 때만)
              sim/truth                             시뮬레이터만 아는 정답: 불의 HP, 사람 위치와 대피 현황 (평가와 HUD 표시용)
    받는 것   hotdogN/cmd_vel                       몸 기준 속도 명령 → 보행 정책
              hotdogN/cannon                        물대포 팬 · 틸트, 물 on/off
              drone/goal                            드론이 갈 자리 → 비행 제어기
              team/plan                             어느 로봇이 어느 층을 맡는지 (결과를 견줄 때 쓴다)

물리, 보행 정책, 카메라 감지, 물 구슬, 드론 비행은 창 없는 임무 실행(scripts/mission.py)과 같은 코드(Team, ScoutRunner)다.
다른 것은 판단하는 곳뿐이다: 여기서는 토픽 너머의 임무 노드들과 정찰 · 배정 노드(ros2/hotdog_mission)가 한다.
"""

from __future__ import annotations

import io
import json
import math
import time as walltime

import mujoco
import numpy as np

from ..mission.runner import TICK
from ..mission.team import Team
from ..mission.water import DROPS
from ..robot.go2 import LEG_JOINTS
from ..scene import ROBOT_NAMES, make_scene
from .bridge import BASE_FRAME, MAP_FRAME, Link, RosBrain, RosScoutBrain, latched, namespace_of, stamp_of

SCAN_DT = 0.1
TRUTH_DT = 0.5
CAMERA_SIZE = (640, 360)       # 카메라 그림의 크기 (로봇의 Body · 추적 카메라, 드론의 앞 · 아래 카메라)


class Unit:
    """로봇 한 대의 토픽과 주소들."""

    def __init__(self, node, scene, brain: RosBrain, types):
        Clock, CompressedImage, Imu, JointState, LaserScan, String, TFMessage, TransformStamped = types
        m, r = scene.model, scene.robot
        self.scene, self.brain, self.ns = scene, brain, brain.ns
        ns = self.ns
        self.imu_pub = node.create_publisher(Imu, f"{ns}/imu", 50)
        self.joint_pub = node.create_publisher(JointState, f"{ns}/joint_states", 50)
        self.scan_pub = node.create_publisher(LaserScan, f"{ns}/scan", 5)
        self.camera_pub = node.create_publisher(CompressedImage, f"{ns}/camera/image_raw/compressed", 2)
        self.chase_pub = node.create_publisher(CompressedImage, f"{ns}/chase/image_raw/compressed", 2)
        cannon = [m.joint(r.prefix + j) for j in ("cannon_pan_joint", "cannon_tilt_joint")]
        self.joint_names = LEG_JOINTS + ["cannon_pan_joint", "cannon_tilt_joint"]
        self.joint_qadr = np.concatenate([r.leg_qadr, [j.qposadr[0] for j in cannon]])
        self.joint_vadr = np.concatenate([r.leg_vadr, [j.dofadr[0] for j in cannon]])
        self.frames = {"lidar_link": m.site(r.prefix + "lidar").id, "imu_link": m.site(r.prefix + "imu").id}
        self.camera_id = m.camera(r.body_cam).id
        self.next_scan = self.next_camera = self.next_chase = 0.0
        self.idle_at = None              # 임무를 마친 뒤: 다음에 자세를 내보낼 때


class RosSim:
    def __init__(self, node, detector: str = "camera", top_floor: int | None = None, return_home: bool = True,
                 spawn: str = "entrance", rate: float = 1.0, lockstep: bool = True, camera_hz: float = 10.0,
                 jpeg_quality: int = 80, verbose: bool = True, scenario: str | None = None, seed: int | None = None,
                 robots: int = 2, scout: bool = True, movers: bool = True):
        """scenario, seed: 화재 시나리오 (make_scene 과 같다. None 이면 2~3개 층에 무작위로 불, "all" 이면 모든 층).

        scout: 드론이 먼저 정찰해서 화재 층을 알려 준다. 끄면 드론은 앉아 있고, 로봇들은 시나리오의 화재 층
        (모든 층에 불이 난 시나리오면 top_floor 까지의 모든 층)을 나눠 맡는다. 어느 쪽이든 나누는 것은 정찰 · 배정 노드다.
        """
        from geometry_msgs.msg import TransformStamped
        from hotdog_msgs.msg import TeamPlan
        from rosgraph_msgs.msg import Clock
        from sensor_msgs.msg import CompressedImage, Imu, JointState, LaserScan
        from std_msgs.msg import String
        from tf2_msgs.msg import TFMessage

        self._types = (Clock, CompressedImage, Imu, JointState, LaserScan, String, TFMessage, TransformStamped)
        self.node, self.rate = node, rate
        self.camera_dt = 1.0 / camera_hz if camera_hz > 0 else 0.0
        self.jpeg_quality = jpeg_quality
        filament = detector == "camera" or self.camera_dt > 0
        self.scene = make_scene(classic=not filament, lamp_shadows=False, spawn=spawn, water_drops=DROPS,
                                scenario=scenario, seed=seed, robots=robots, movers=movers)
        scene = self.scene
        self.link = Link(node)
        self.team = Team(scene, top_floor=top_floor, return_home=return_home, verbose=verbose, detector=detector,
                         brain=lambda view, config: RosBrain(self.link, view, config, lockstep=lockstep))
        self.scouting = bool(scout and scene.drone is not None)
        self.units: list[Unit] = []
        for i, r in enumerate(self.team.runners):
            brain: RosBrain = r.core
            brain.detector = r.detector
            # 미리 아는 화재 층: 정찰을 하면 없고 (드론이 알려 준다), 안 하면 팀이 수색할 층 모두다
            brain.set_targets([] if self.scouting else self.team.targets)
            unit = Unit(node, scene.view(i), brain, self._types)
            brain.on_state = lambda time, stamp, unit=unit: self.publish_sensors(unit, time, stamp)
            self.units.append(unit)
        self.brains: list[RosBrain] = [u.brain for u in self.units]

        self.scout = None
        self.scout_brain: RosScoutBrain | None = None
        self.front_pub = self.down_pub = None
        self.next_drone_camera = 0.0
        if scene.drone is not None:
            from ..mission.scout import ScoutRunner
            # 드론의 감지기는 늘 카메라 그림으로 찾는다 (정답 감지기는 로봇 것만 있다)
            self.scout = ScoutRunner(scene, animator=self.team.animator, verbose=verbose,
                                     brain=lambda config: RosScoutBrain(self.link, scene, config, lockstep=lockstep))
            self.scout_brain = self.scout.core
            self.scout_brain.detector = self.scout.detector
            self.scout_brain.on_state = self.publish_drone
            self.front_pub = node.create_publisher(CompressedImage, "drone/camera/image_raw/compressed", 2)
            self.down_pub = node.create_publisher(CompressedImage, "drone/down/image_raw/compressed", 2)

        self.clock_pub = node.create_publisher(Clock, "/clock", 10)
        self.tf_pub = node.create_publisher(TFMessage, "/tf", 50)
        self.tf_static_pub = node.create_publisher(TFMessage, "/tf_static", latched())
        self.truth_pub = node.create_publisher(String, "sim/truth", latched())
        node.create_subscription(TeamPlan, "team/plan", self._on_plan, latched())
        self.plan_seen = False
        self.renderer = None                 # 모든 카메라가 렌더러 하나를 같이 쓴다 (그림 크기가 같다)
        if self.camera_dt > 0:
            from ..render import FilamentRenderer
            self.renderer = FilamentRenderer(scene.model, *CAMERA_SIZE)
        self.next_truth = 0.0
        self._truth = None
        self.images = 0
        self.done_at = None              # 임무가 끝난 모의 시각

    # --- 팀 계획 -------------------------------------------------------------
    def _on_plan(self, msg):
        """정찰 · 배정 노드가 정한 계획. 결과를 견줄 때 어느 층을 누가 맡았는지 알아야 한다."""
        self.link.callbacks += 1
        team = self.team
        floors, owner = [int(f) for f in msg.floors], [int(o) for o in msg.owner]
        team.targets = sorted(floors)
        team.plan = [sorted(f for f, o in zip(floors, owner) if o == i) for i in range(len(team.runners))]
        for r, mine in zip(team.runners, team.plan):
            r.targets = list(mine)
        self.plan_seen = True
        if team.verbose:
            print("수색할 층: " + ", ".join(f"{f}층" for f in team.targets)
                  + ("  (드론이 찾은 층)" if msg.scouted else "  (정찰 없이)"), flush=True)
            for r, mine in zip(team.runners, team.plan):
                what = ", ".join(f"{f}층" for f in mine) if mine else "맡은 층 없음 (출입구 앞에서 기다린다)"
                print(f"  {r.scene.name} {what}", flush=True)

    # --- 센서 ---------------------------------------------------------------
    def static_transforms(self):
        """몸통에 붙은 센서들의 자리 (움직이지 않는다)."""
        Clock, CompressedImage, Imu, JointState, LaserScan, String, TFMessage, TransformStamped = self._types
        m = self.scene.model
        out = []

        def add(parent, child, pos, quat):
            t = TransformStamped()
            t.header.frame_id, t.child_frame_id = parent, child
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = (float(v) for v in pos)
            q = t.transform.rotation
            q.w, q.x, q.y, q.z = (float(v) for v in quat)
            out.append(t)

        for u in self.units:
            base = u.brain.base_frame
            for name, site in u.frames.items():
                add(base, f"{u.ns}/{name}", m.site_pos[site], m.site_quat[site])
            add(base, f"{u.ns}/camera_link", m.cam_pos[u.camera_id], m.cam_quat[u.camera_id])
        if self.scout_brain is not None:
            drone = self.scene.drone
            for name, cam in (("camera_link", drone.front_cam), ("down_camera_link", drone.down_cam)):
                c = m.camera(cam).id
                add(self.scout_brain.base_frame, f"drone/{name}", m.cam_pos[c], m.cam_quat[c])
        self.tf_static_pub.publish(TFMessage(transforms=out))

    def _transform(self, stamp, child: str, qadr: int):
        TFMessage, TransformStamped = self._types[6], self._types[7]
        d = self.scene.data
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, MAP_FRAME, child
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = (
            float(v) for v in d.qpos[qadr:qadr + 3])
        q = t.transform.rotation
        q.w, q.x, q.y, q.z = (float(v) for v in d.qpos[qadr + 3:qadr + 7])
        self.tf_pub.publish(TFMessage(transforms=[t]))

    def _wanted(self, pub, due: float, time: float) -> bool:
        """그림을 그릴 때인가: 카메라를 켰고, 때가 됐고, 보는 이가 있을 때만 그린다 (HUD 는 고른 대상의 것만 구독한다)."""
        return self.renderer is not None and time >= due - 1e-9 and pub.get_subscription_count() > 0

    def publish_sensors(self, unit: Unit, time: float, stamp):
        """로봇 한 대의 제어 틱마다 (50 Hz), 그 로봇의 odom 을 내보내기 직전에 불린다."""
        Clock, CompressedImage, Imu, JointState, LaserScan, String, TFMessage, TransformStamped = self._types
        d, r = self.scene.data, unit.scene.robot
        if unit is self.units[0]:
            self.clock_pub.publish(Clock(clock=stamp))
            if time >= self.next_truth - 1e-9:
                self.next_truth = max(self.next_truth + TRUTH_DT, time)
                self.publish_truth()
        self._transform(stamp, unit.brain.base_frame, r.base_qadr)

        reading = r.imu.read(d)
        imu = Imu()
        imu.header.stamp, imu.header.frame_id = stamp, f"{unit.ns}/imu_link"
        o = imu.orientation
        o.w, o.x, o.y, o.z = (float(v) for v in reading.quat)
        g, acc = imu.angular_velocity, imu.linear_acceleration
        g.x, g.y, g.z = (float(v) for v in reading.gyro)
        acc.x, acc.y, acc.z = (float(v) for v in reading.accel)
        unit.imu_pub.publish(imu)

        js = JointState()
        js.header.stamp = stamp
        js.name = unit.joint_names
        js.position = d.qpos[unit.joint_qadr].tolist()
        js.velocity = d.qvel[unit.joint_vadr].tolist()
        js.effort = d.qfrc_actuator[unit.joint_vadr].tolist()
        unit.joint_pub.publish(js)

        if time >= unit.next_scan - 1e-9:
            unit.next_scan = max(unit.next_scan + SCAN_DT, time)
            lidar = r.lidar
            ranges = lidar.scan(d)[0]
            scan = LaserScan()
            scan.header.stamp, scan.header.frame_id = stamp, f"{unit.ns}/lidar_link"
            scan.angle_min = float(lidar.angles[0])
            scan.angle_increment = float(lidar.angles[1] - lidar.angles[0])
            scan.angle_max = float(lidar.angles[-1])
            scan.scan_time = SCAN_DT
            scan.range_min, scan.range_max = 0.05, float(lidar.max_range)
            scan.ranges = np.where(ranges >= lidar.max_range - 1e-6, np.inf, ranges).astype(np.float32).tolist()
            unit.scan_pub.publish(scan)

        body = self._wanted(unit.camera_pub, unit.next_camera, time)
        chase = self._wanted(unit.chase_pub, unit.next_chase, time)
        if body or chase:
            self.team.animator.update(time)
            if body:
                unit.next_camera = max(unit.next_camera + self.camera_dt, time)
                unit.camera_pub.publish(self._jpeg(self.renderer.render(d, unit.camera_id), stamp,
                                                   f"{unit.ns}/camera_link"))
            if chase:
                # 같은 순간이면 장면은 한 번만 읽고 카메라만 바꿔 그린다
                unit.scene.chase.update(d)
                unit.next_chase = max(unit.next_chase + self.camera_dt, time)
                rgb = self.renderer.render(d, unit.scene.chase.name, update=not body)
                unit.chase_pub.publish(self._jpeg(rgb, stamp, f"{unit.ns}/chase_camera"))

    def publish_drone(self, time: float, stamp):
        """드론의 제어 틱마다, drone/odom 을 내보내기 직전에 불린다."""
        drone, d = self.scene.drone, self.scene.data
        self._transform(stamp, self.scout_brain.base_frame, drone.qadr)
        if self.renderer is None or time < self.next_drone_camera - 1e-9:
            return
        front = self.front_pub.get_subscription_count() > 0
        down = self.down_pub.get_subscription_count() > 0
        if not (front or down):
            return
        self.next_drone_camera = max(self.next_drone_camera + self.camera_dt, time)
        self.team.animator.update(time)
        if front:
            self.front_pub.publish(self._jpeg(self.renderer.render(d, drone.front_cam), stamp, "drone/camera_link"))
        if down:
            rgb = self.renderer.render(d, drone.down_cam, update=not front)
            self.down_pub.publish(self._jpeg(rgb, stamp, "drone/down_camera_link"))

    def _jpeg(self, rgb: np.ndarray, stamp, frame: str):
        from PIL import Image

        CompressedImage = self._types[1]
        buf = io.BytesIO()
        Image.fromarray(rgb).save(buf, "JPEG", quality=self.jpeg_quality)
        msg = CompressedImage()
        msg.header.stamp, msg.header.frame_id = stamp, frame
        msg.format = "jpeg"
        msg.data = buf.getvalue()
        self.images += 1
        return msg

    def publish_truth(self, force: bool = False):
        """시뮬레이터만 아는 정답. 바뀌었을 때만 내보낸다."""
        String = self._types[5]
        fires, sc, crowd = self.team.fires, self.scene.scenario, self.scene.crowd
        truth = {
            "fire_floors": [int(f) for f in sc.fire_floors],
            "fires": [{"name": f.name, "floor": f.floor, "x": round(f.x, 2), "y": round(f.y, 2),
                       "hp": round(float(fires.hp[f.name]), 1), "burning": bool(fires.burning(f.name))}
                      for f in sc.fires],
            "people": [{"name": p.name, "floor": p.floor, "x": round(p.x, 2), "y": round(p.y, 2)}
                       for p in sc.people if not p.moving],
        }
        if crowd is not None:
            c = crowd.summary()
            truth["crowd"] = {k: c[k] for k in ("movers", "evacuees", "outside", "on_roof", "waiting", "contacts")}
        if force or truth != self._truth:
            self._truth = truth
            self.truth_pub.publish(String(data=json.dumps(truth, ensure_ascii=False)))

    # --- 진행 ---------------------------------------------------------------
    def wait_for_nodes(self, timeout: float = 15.0) -> list[str]:
        """임무 노드들과 정찰 노드가 명령을 낼 준비가 될 때까지 기다린다. 끝내 보이지 않는 것들의 이름을 돌려준다."""
        def missing():
            out = [b.ns for b in self.brains
                   if b.odom_pub.get_subscription_count() == 0 or self.node.count_publishers(f"{b.ns}/cannon") == 0]
            if self.scout_brain is not None and self.node.count_publishers("drone/goal") == 0:
                out.append("drone")
            return out

        t0 = walltime.monotonic()
        while walltime.monotonic() - t0 < timeout:
            if not missing():
                return []
            self.link.executor.spin_once(timeout_sec=0.05)
        return missing()

    @property
    def finished(self) -> bool:
        """맡은 층이 있는 로봇들이 모두 임무를 마쳤다 (계획이 오기 전에는 끝난 것이 아니다)."""
        return self.plan_seen and self.team.finished

    def step(self):
        """물리 스텝 하나: 드론과 로봇의 제어(필요하면 노드에 묻는다)를 먼저 하고 한 번만 밟는다."""
        d, team = self.scene.data, self.team
        if self.scout is not None:
            self.scout.control()
        team.control()
        for u, r in zip(self.units, team.runners):
            if not r.finished:
                continue
            # 임무를 마친 로봇도 센서와 자세는 계속 내보낸다 (HUD 가 멈추지 않고, 다른 로봇이 자리를 안다)
            if u.idle_at is None:
                u.idle_at = d.time
            if d.time >= u.idle_at - 1e-9:
                u.idle_at += TICK
                u.brain.publish_state(d.time)
                self.link.drain()
        if team.t0 == 0.0:
            began = [b.started_at for b in self.brains if b.started_at is not None]
            if began:
                team.t0 = min(began)
        self.scene.step()

    def run(self, limit: float = 0.0, exit_when_done: bool = False, linger: float = 2.0) -> float:
        """임무가 끝날 때까지(또는 limit 초의 모의 시간, 또는 Ctrl-C 까지) 돌린다. 실제로 걸린 시간을 돌려준다."""
        import rclpy

        d, team = self.scene.data, self.team
        self.static_transforms()
        self.publish_truth(force=True)
        for r in team.runners:           # 도면을 내보내고 임무 노드마다 맞춘다. 언제 출발할지는 노드들이 정한다
            r.start()
        team.started = True
        team.t0 = 0.0
        if self.scout is not None:
            self.scout.start()
        t0 = walltime.monotonic()
        ref_wall, ref_sim = t0, d.time
        try:
            while rclpy.ok():
                if limit and d.time >= limit:
                    break
                self.step()
                if self.finished:
                    if self.done_at is None:
                        self.done_at = d.time
                    if exit_when_done and d.time >= self.done_at + linger:
                        break
                if self.rate > 0:
                    ahead = (ref_wall + (d.time - ref_sim) / self.rate) - walltime.monotonic()
                    if ahead > 0.002:
                        walltime.sleep(ahead)
                    elif ahead < -0.5:           # 많이 밀렸으면 따라잡으려 하지 않고 기준을 다시 잡는다
                        ref_wall, ref_sim = walltime.monotonic(), d.time
        except KeyboardInterrupt:
            pass
        return walltime.monotonic() - t0

    def summary(self) -> dict:
        """팀의 결과 (scripts/mission.py 가 내는 것과 같은 모양)에 ROS 쪽 통계를 더한 것."""
        d = self.scene.data
        s = self.team.summary()
        if self.done_at is not None:
            s["time"] = float(self.done_at)      # 임무가 끝난 뒤에도 시뮬레이션은 계속 돌았을 수 있다
        s["mission_time"] = float((self.done_at if self.done_at is not None else d.time) - self.team.t0)
        if self.scout is not None and self.scouting:
            s["scout"] = self.scout.summary()
            s["scout"]["drone_height"] = float(self.scene.drone.pos(d)[2])
        brains = self.brains + ([self.scout_brain] if self.scout_brain is not None else [])
        s["ros_ticks"] = sum(b.ticks for b in brains)
        s["ros_missed"] = sum(b.missed for b in brains)
        s["ros_wait_ms"] = 1000.0 * sum(b.wait_time for b in brains) / max(s["ros_ticks"], 1)
        return s

    def close(self):
        self.team.close()
        if self.scout is not None:
            self.scout.close()
        if self.renderer is not None:
            self.renderer.close()


def floor_of(z: float, floor_height: float, floors: int) -> int:
    return int(min(max(math.floor((z - 0.3) / floor_height + 0.5) + 1, 1), floors))
