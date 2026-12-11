"""시뮬레이터 노드 (hotdog_sim): MuJoCo 건물과 로봇을 돌리면서 센서를 ROS 2 토픽으로 내보내고 명령을 받는다.

    내는 것   /clock                               모의 시간
              /tf, /tf_static                      map → base_link, base_link → lidar_link · camera_link · imu_link
              hotdog/odom                          로봇 자세와 속도 (50 Hz)
              hotdog/imu                           IMU (50 Hz)
              hotdog/joint_states                  다리 12개와 물대포 2개 관절 (50 Hz)
              hotdog/scan                          2차원 라이다 360점 (10 Hz)
              hotdog/camera/image_raw/compressed   Body 카메라 (JPEG, 10 Hz)
              hotdog/chase/image_raw/compressed    추적 카메라 (JPEG, 10 Hz)
              hotdog/detections                    카메라가 본 불 · 연기 · 사람 (5 Hz)
              hotdog/building                      건물 도면 (한 번)
              hotdog/sim/truth                     시뮬레이터만 아는 정답: 불의 HP, 사람 위치 (평가와 HUD 표시용)
    받는 것   hotdog/cmd_vel                       몸 기준 속도 명령 → 보행 정책
              hotdog/cannon                        물대포 팬 · 틸트, 물 on/off

물리, 보행 정책, 카메라 감지, 물 구슬은 창 없는 임무 실행(scripts/mission.py)과 같은 코드(MissionRunner)다.
다른 것은 임무 상태기계가 있는 곳뿐이다: 여기서는 토픽 너머의 임무 노드(ros2/hotdog_mission)가 한다.
"""

from __future__ import annotations

import io
import json
import math
import time as walltime

import mujoco
import numpy as np

from ..mission.runner import TICK, MissionRunner
from ..mission.water import DROPS
from ..robot.go2 import LEG_JOINTS
from ..scene import make_scene
from .bridge import BASE_FRAME, MAP_FRAME, RosBrain, latched, stamp_of

SCAN_DT = 0.1
TRUTH_DT = 0.5
CAMERA_SIZE = (640, 360)       # Body 카메라와 추적 카메라 그림의 크기


class RosSim:
    def __init__(self, node, detector: str = "camera", top_floor: int | None = None, return_home: bool = True,
                 spawn: str = "entrance", rate: float = 1.0, lockstep: bool = True, camera_hz: float = 10.0,
                 chase_hz: float = 10.0, jpeg_quality: int = 80, verbose: bool = True,
                 scenario: str | None = None, seed: int | None = None):
        """scenario, seed: 화재 시나리오 (make_scene 과 같다. None 이면 2~3개 층에 무작위로 불, "all" 이면 모든 층)."""
        from geometry_msgs.msg import TransformStamped
        from rosgraph_msgs.msg import Clock
        from sensor_msgs.msg import CompressedImage, Imu, JointState, LaserScan
        from std_msgs.msg import String
        from tf2_msgs.msg import TFMessage

        self._types = (Clock, CompressedImage, Imu, JointState, LaserScan, String, TFMessage, TransformStamped)
        self.node, self.rate = node, rate
        self.camera_dt = 1.0 / camera_hz if camera_hz > 0 else 0.0
        self.chase_dt = 1.0 / chase_hz if chase_hz > 0 else 0.0
        self.jpeg_quality = jpeg_quality
        filament = detector == "camera" or self.camera_dt > 0 or self.chase_dt > 0
        self.scene = make_scene(classic=not filament, lamp_shadows=False, spawn=spawn, water_drops=DROPS,
                                scenario=scenario, seed=seed)
        scene = self.scene
        self.runner = MissionRunner(
            scene, top_floor=top_floor, return_home=return_home, verbose=verbose, detector=detector,
            brain=lambda config: RosBrain(node, scene, config, lockstep=lockstep))
        self.brain: RosBrain = self.runner.core
        self.brain.detector = self.runner.detector
        self.brain.on_state = self.publish_sensors
        m, r = scene.model, scene.robot

        self.clock_pub = node.create_publisher(Clock, "/clock", 10)
        self.tf_pub = node.create_publisher(TFMessage, "/tf", 50)
        self.tf_static_pub = node.create_publisher(TFMessage, "/tf_static", latched())
        self.imu_pub = node.create_publisher(Imu, "hotdog/imu", 50)
        self.joint_pub = node.create_publisher(JointState, "hotdog/joint_states", 50)
        self.scan_pub = node.create_publisher(LaserScan, "hotdog/scan", 5)
        self.truth_pub = node.create_publisher(String, "hotdog/sim/truth", latched())
        self.camera_pub = self.chase_pub = None
        self.renderer = None                 # 두 카메라가 렌더러 하나를 같이 쓴다 (그림 크기가 같다)
        if self.camera_dt > 0 or self.chase_dt > 0:
            from ..render import FilamentRenderer
            self.renderer = FilamentRenderer(m, *CAMERA_SIZE)
        if self.camera_dt > 0:
            self.camera_pub = node.create_publisher(CompressedImage, "hotdog/camera/image_raw/compressed", 2)
        if self.chase_dt > 0:
            self.chase_pub = node.create_publisher(CompressedImage, "hotdog/chase/image_raw/compressed", 2)

        cannon = [m.joint(r.prefix + j) for j in ("cannon_pan_joint", "cannon_tilt_joint")]
        self.joint_names = LEG_JOINTS + ["cannon_pan_joint", "cannon_tilt_joint"]
        self.joint_qadr = np.concatenate([r.leg_qadr, [j.qposadr[0] for j in cannon]])
        self.joint_vadr = np.concatenate([r.leg_vadr, [j.dofadr[0] for j in cannon]])
        self.frames = {"lidar_link": m.site(r.prefix + "lidar").id, "imu_link": m.site(r.prefix + "imu").id}
        self.camera_id = m.camera(r.body_cam).id
        self.next_scan = self.next_camera = self.next_chase = self.next_truth = 0.0
        self._truth = None
        self.images = 0
        self.done_at = None              # 임무가 끝난 모의 시각

    # --- 센서 ---------------------------------------------------------------
    def static_transforms(self):
        """몸통에 붙은 센서들의 자리 (움직이지 않는다)."""
        Clock, CompressedImage, Imu, JointState, LaserScan, String, TFMessage, TransformStamped = self._types
        m = self.scene.model
        out = []

        def add(child, pos, quat):
            t = TransformStamped()
            t.header.frame_id, t.child_frame_id = BASE_FRAME, child
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = (float(v) for v in pos)
            q = t.transform.rotation
            q.w, q.x, q.y, q.z = (float(v) for v in quat)
            out.append(t)

        for name, site in self.frames.items():
            add(name, m.site_pos[site], m.site_quat[site])
        add("camera_link", m.cam_pos[self.camera_id], m.cam_quat[self.camera_id])
        self.tf_static_pub.publish(TFMessage(transforms=out))

    def publish_sensors(self, time: float, stamp):
        """제어 틱마다 (50 Hz), odom 을 내보내기 직전에 불린다."""
        Clock, CompressedImage, Imu, JointState, LaserScan, String, TFMessage, TransformStamped = self._types
        d, r = self.scene.data, self.scene.robot
        self.clock_pub.publish(Clock(clock=stamp))

        a = r.base_qadr
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, MAP_FRAME, BASE_FRAME
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = (
            float(v) for v in d.qpos[a:a + 3])
        q = t.transform.rotation
        q.w, q.x, q.y, q.z = (float(v) for v in d.qpos[a + 3:a + 7])
        self.tf_pub.publish(TFMessage(transforms=[t]))

        reading = r.imu.read(d)
        imu = Imu()
        imu.header.stamp, imu.header.frame_id = stamp, "imu_link"
        o = imu.orientation
        o.w, o.x, o.y, o.z = (float(v) for v in reading.quat)
        g, acc = imu.angular_velocity, imu.linear_acceleration
        g.x, g.y, g.z = (float(v) for v in reading.gyro)
        acc.x, acc.y, acc.z = (float(v) for v in reading.accel)
        self.imu_pub.publish(imu)

        js = JointState()
        js.header.stamp = stamp
        js.name = self.joint_names
        js.position = d.qpos[self.joint_qadr].tolist()
        js.velocity = d.qvel[self.joint_vadr].tolist()
        js.effort = d.qfrc_actuator[self.joint_vadr].tolist()
        self.joint_pub.publish(js)

        if time >= self.next_scan - 1e-9:
            self.next_scan = max(self.next_scan + SCAN_DT, time)
            lidar = r.lidar
            ranges = lidar.scan(d)[0]
            scan = LaserScan()
            scan.header.stamp, scan.header.frame_id = stamp, "lidar_link"
            scan.angle_min = float(lidar.angles[0])
            scan.angle_increment = float(lidar.angles[1] - lidar.angles[0])
            scan.angle_max = float(lidar.angles[-1])
            scan.scan_time = SCAN_DT
            scan.range_min, scan.range_max = 0.05, float(lidar.max_range)
            scan.ranges = np.where(ranges >= lidar.max_range - 1e-6, np.inf, ranges).astype(np.float32).tolist()
            self.scan_pub.publish(scan)

        body = self.camera_pub is not None and time >= self.next_camera - 1e-9
        chase = self.chase_pub is not None and time >= self.next_chase - 1e-9
        if body or chase:
            self.runner.animator.update(time)
            self.scene.chase.update(d)
            if body:
                self.next_camera = max(self.next_camera + self.camera_dt, time)
                self.camera_pub.publish(self._jpeg(self.renderer.render(d, self.camera_id), stamp, "camera_link"))
            if chase:
                # 같은 순간이면 장면은 한 번만 읽고 카메라만 바꿔 그린다
                self.next_chase = max(self.next_chase + self.chase_dt, time)
                rgb = self.renderer.render(d, self.scene.chase.name, update=not body)
                self.chase_pub.publish(self._jpeg(rgb, stamp, "chase_camera"))

        if time >= self.next_truth - 1e-9:
            self.next_truth = max(self.next_truth + TRUTH_DT, time)
            self.publish_truth()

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
        fires, sc = self.runner.fires, self.scene.scenario
        truth = {
            "fires": [{"name": f.name, "floor": f.floor, "x": round(f.x, 2), "y": round(f.y, 2),
                       "hp": round(float(fires.hp[f.name]), 1), "burning": bool(fires.burning(f.name))}
                      for f in sc.fires],
            "people": [{"name": p.name, "floor": p.floor, "x": round(p.x, 2), "y": round(p.y, 2)} for p in sc.people],
        }
        if force or truth != self._truth:
            self._truth = truth
            self.truth_pub.publish(String(data=json.dumps(truth, ensure_ascii=False)))

    # --- 진행 ---------------------------------------------------------------
    def wait_for_mission(self, timeout: float = 15.0) -> bool:
        """임무 노드가 odom 을 구독하고 명령을 낼 준비가 될 때까지 기다린다."""
        t0 = walltime.monotonic()
        while walltime.monotonic() - t0 < timeout:
            if self.brain.odom_pub.get_subscription_count() > 0 and self.node.count_publishers("hotdog/cannon") > 0:
                return True
            self.brain.executor.spin_once(timeout_sec=0.05)
        return False

    def run(self, limit: float = 0.0, exit_when_done: bool = False, linger: float = 2.0) -> float:
        """임무가 끝날 때까지(또는 limit 초의 모의 시간, 또는 Ctrl-C 까지) 돌린다. 실제로 걸린 시간을 돌려준다."""
        import rclpy

        d, runner, brain = self.scene.data, self.runner, self.brain
        self.static_transforms()
        self.publish_truth(force=True)
        runner.start()
        t0 = walltime.monotonic()
        ref_wall, ref_sim = t0, d.time
        next_idle = None
        try:
            while rclpy.ok():
                if limit and d.time >= limit:
                    break
                runner.step()
                if runner.finished:
                    # 임무가 끝난 뒤에도 센서와 자세는 계속 내보낸다 (HUD 가 멈추지 않게)
                    if self.done_at is None:
                        self.done_at = next_idle = d.time
                    if exit_when_done and d.time >= self.done_at + linger:
                        break
                    if d.time >= next_idle - 1e-9:
                        next_idle += TICK
                        brain.publish_state(d.time)
                        brain.drain()
                if self.rate > 0:
                    ahead = (ref_wall + (d.time - ref_sim) / self.rate) - walltime.monotonic()
                    if ahead > 0.002:
                        walltime.sleep(ahead)
                    elif ahead < -0.5:           # 많이 밀렸으면 따라잡으려 하지 않고 기준을 다시 잡는다
                        ref_wall, ref_sim = walltime.monotonic(), d.time
        except KeyboardInterrupt:
            pass
        return walltime.monotonic() - t0

    def close(self):
        self.runner.close()
        if self.renderer is not None:
            self.renderer.close()


def floor_of(z: float, floor_height: float, floors: int) -> int:
    return int(min(max(math.floor((z - 0.3) / floor_height + 0.5) + 1, 1), floors))
