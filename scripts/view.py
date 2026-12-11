#!/usr/bin/env python3
"""건물과 로봇을 창에 띄워 본다 (Filament PBR 렌더러).

    python scripts/view.py                 # 출입구 앞에 Go2 두 대 (Hotdog1, Hotdog2) 와 드론
    python scripts/view.py --robots 1      # Go2 한 대만
    python scripts/view.py --spawn stairs  # entrance | lobby | stairs | 2f | 3f | ... | 10f | roof
    python scripts/view.py --no-hazards    # 불 · 연기 · 사람 없이
    python scripts/view.py --seed 1        # 화재 시나리오를 고정 (6층과 8층에 불). --scenario all 은 모든 층에 불
    python scripts/view.py --cutaway       # 외벽을 반투명하게 (계단실이 보인다)
    python scripts/view.py --lidar         # 라이다 점 표시 + IMU 값 출력
    python scripts/view.py --view chase    # free(자유 시점) | chase(추적 카메라) | body(정면 Body 카메라) | drone(드론 카메라)
    python scripts/view.py --fast          # 천장등 그림자를 꺼서 더 빠르게
    python scripts/view.py --classic       # 예전 MuJoCo 기본 뷰어(고전 OpenGL)로 보기
    python scripts/view.py --stand         # 학습한 보행 정책 대신 제자리 서 있기 제어기
    python scripts/view.py --mission       # 드론 정찰 → 수색 · 진압 임무를 바로 시작 (--view chase 와 함께 보면 좋다)
    python scripts/view.py --scout --view drone --boxes   # 드론만 띄워서 드론 카메라와 감지 상자를 본다
    python scripts/view.py --view body --boxes   # Body 카메라 시점에 감지 상자(불 · 연기 · 사람)를 그린다

조작: 왼쪽 드래그 회전, 오른쪽 드래그 이동(Shift 를 누르면 위아래), 휠 확대/축소.
키: Tab 로봇 고르기 (Hotdog1 ↔ Hotdog2). 시점, 직접 조종, 층 옮기기는 고른 로봇에 듣는다
    1~9, 0 로봇을 그 층으로 (0 은 10층) · PageUp/PageDown 한 층 위/아래 · E 출입구 앞 · S 1층 계단 앞
    C 시점 바꾸기 (자유 → 추적 → Body → 드론) · F 로봇 따라가기 · L 라이다 점 켜고 끄기 · Esc 종료
    B Body 카메라 · 드론 카메라 시점에서 감지 상자 켜고 끄기
걷기 (policies/walk.npz 가 있을 때): 방향키 ↑↓ 앞뒤, ←→ 제자리 회전, Shift+←→ 옆걸음, 누르는 동안만 움직인다.
    U 계단으로 한 층 올라가기 · D 한 층 내려가기 (계단 앞에서 누른다, 방향키를 누르면 멈춘다)
물대포: Space 를 누르고 있는 동안 정면으로 물을 쏜다 (2.5 m 앞 바닥쯤에 떨어진다). 불에 맞으면 불이 줄다가 꺼진다.
드론: R 을 누르면 정찰 드론이 떠서 건물 남쪽 외벽을 1층부터 옥상까지 훑고, 불이 난 층을 알린 뒤 건물 앞에 떠서 지켜본다.
    드론 시점에서는 앞 카메라가 보이고, 옥상 위를 지날 때는 아래 카메라로 바뀐다.
임무: M 을 누르면 수색 · 진압 임무를 시작한다. 1층에 있고 드론이 아직 정찰하지 않았으면 드론이 먼저 정찰하고,
    드론이 찾은 층으로 로봇이 출발한다 (기다리는 중에 M 을 한 번 더 누르면 바로 출발한다. --no-scout 는 드론 없이).
    로봇이 두 대면 찾은 층을 나눠 맡는다. 화면 왼쪽 위에 로봇마다의 상태와 층이 나오고, 다른 로봇을 기다리는 중이면
    WAIT 라고 적힌다.
    다른 층에 있으면 그 층부터 바로 시작한다. 임무 중에 다시 누르면 잠깐 멈추고, 또 누르면 이어 간다.
    방향키를 누르면 임무가 멈추고 직접 조종한다. 로봇을 다른 곳으로 옮기면(숫자 키 등) 임무는 끝난다.
    기본 뷰어(--classic)에서는 방향키를 누를 때마다 속도가 조금씩 바뀌고 End 키로 멈춘다.
"""

import argparse
import os
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import mujoco
import numpy as np

from hotdog.control.route import RouteFollower, stair_route
from hotdog.control.stand import StandController
from hotdog.control.walk import DEFAULT_POLICY, WalkController, WalkPolicy
from hotdog.mission import core
from hotdog.mission.water import DROPS, WATER_SPEED, WaterJet
from hotdog.scene import (ROBOT_NAMES, floor_spawn, home_spawn, make_scene, set_cutaway, set_markers, spawn_points,
                          sync_world_geoms)
from hotdog.world.firefield import FireField
from hotdog.world.hazards import HazardAnimator


class Simulation:
    """뷰어 종류와 상관없는 부분: 실시간에 맞춘 물리 진행, 라이다/IMU, 불꽃 일렁임."""

    def __init__(self, args, classic: bool):
        self.args, self.classic = args, classic
        self.scene = make_scene(hazards=not args.no_hazards, spawn=args.spawn, classic=classic,
                                lamp_shadows=not args.fast, lidar_markers=0 if classic else 360,
                                water_drops=DROPS, seed=args.seed, robots=args.robots,
                                scenario=None if args.scenario == "random" else args.scenario)
        self.model, self.data = self.scene.model, self.scene.data
        self.views = [self.scene.view(i) for i in range(len(self.scene.robots))]     # 로봇마다의 장면
        self.sel = 0                            # 고른 로봇: 시점, 직접 조종, 층 옮기기가 이 로봇에 듣는다
        sc = self.scene.scenario
        if sc.fire_floors:
            print(f"화재 층: {', '.join(f'{f}층' for f in sc.fire_floors)} (seed {sc.seed})", flush=True)
        if args.cutaway:
            set_cutaway(self.model)
        if args.stand or not DEFAULT_POLICY.exists():
            if not args.stand:
                print(f"보행 정책({DEFAULT_POLICY})이 없어 제자리에 서 있기만 합니다.", flush=True)
            self.controllers = [StandController(r) for r in self.scene.robots]
        else:
            policy = WalkPolicy()               # 로봇들이 같은 정책을 함께 쓴다
            self.controllers = [WalkController(r, policy) for r in self.scene.robots]
            self.controllers[0].command[:] = [float(v) for v in args.command.split(",")]
        self.walking = isinstance(self.controllers[0], WalkController)
        self.routes: list[RouteFollower | None] = [None] * len(self.views)
        self.mission = None                     # Team (임무를 시작하면 만든다)
        self.mission_paused = False
        self.mission_pending = False            # 드론이 정찰을 마치면 임무를 시작한다
        self.scout = None                       # ScoutRunner (드론을 띄우면 만든다)
        self.show_boxes = args.boxes            # Body 카메라 시점에 감지 상자를 그릴지
        self._detectors = {}                    # 임무 밖에서 상자를 그릴 때 쓰는 카메라 감지기 (로봇마다)
        self._seen, self._seen_at = [], -1.0
        self.animator = HazardAnimator(self.model, self.scene.scenario)
        self.fires = FireField(self.scene.scenario, self.animator)      # 불의 HP. 임무와 직접 쏘기가 같이 쓴다
        if self.scene.crowd is not None:
            self.scene.crowd.burning = self.fires.burning
        self.waters = [WaterJet(v, self.fires, seed=1 + i) for i, v in enumerate(self.views)]
        for w in self.waters:
            w.shared = len(self.waters) > 1
        self.spraying = False                   # Space 를 누르고 있는가 (임무 밖에서 직접 쏘기)
        self.spray_tilt = core.lib().hd_aim_tilt(2.3, -0.3, WATER_SPEED)
        self.next_water = 0.0
        self.spawns = spawn_points(self.scene.cfg)
        self.show_lidar = args.lidar
        self.points = None
        self.rebase()

    def rebase(self):
        self.wall0, self.sim0, self.last_scan = time.time(), self.data.time, -1.0

    # 고른 로봇의 것들
    @property
    def robot(self):
        return self.scene.robots[self.sel]

    @property
    def controller(self):
        return self.controllers[self.sel]

    @property
    def water(self):
        return self.waters[self.sel]

    @property
    def route(self):
        return self.routes[self.sel]

    @route.setter
    def route(self, value):
        self.routes[self.sel] = value

    @property
    def name(self) -> str:
        return ROBOT_NAMES[self.sel]

    def select(self, index: int | None = None):
        """로봇을 고른다 (index 가 없으면 다음 로봇)."""
        n = len(self.views)
        index = (self.sel + 1) % n if index is None else index
        if n > 1 and index != self.sel:
            if self.walking and not self.mission_active:
                self.controller.command[:] = 0.0            # 두고 가는 로봇은 세운다
            self.sel = index
            self._seen_at = -1.0
            print(f"{self.name} 을(를) 골랐습니다.", flush=True)

    def floor_of(self, index: int) -> int:
        cfg = self.scene.cfg
        z = self.scene.robots[index].base_pos(self.data)[2]
        return int(np.clip(z // cfg.floor_height + 1, 1, cfg.roof_level))

    @property
    def floor(self) -> int:
        """고른 로봇이 지금 있는 층."""
        return self.floor_of(self.sel)

    def respawn(self, name: str):
        """고른 로봇을 그 자리로 옮긴다 (다른 로봇과 드론은 그대로). 하던 임무는 끝난다."""
        if name in self.spawns:
            # 출입구 앞은 로봇마다 제자리가 있다 (나란히 선다)
            self.views[self.sel].place(home_spawn(self.scene.cfg, self.sel) if name == "entrance" else name)
            if self.walking:
                self.controller.reset()
                self.controller.command[:] = 0.0
            self.route = None
            self.water.clear()
            if self.mission is not None:
                print("로봇을 옮겨서 임무를 끝냅니다.", flush=True)
                self.end_mission()
            self.mission_pending = False
            self.rebase()
            return True
        return False

    def end_mission(self):
        if self.mission is not None:
            self.mission.close()
            self.mission = None
            if self.walking:
                for c in self.controllers:
                    c.command[:] = 0.0

    def launch_scout(self) -> bool:
        """정찰 드론을 띄운다. 이미 떠 있으면 그대로 둔다."""
        if self.scout is not None or self.scene.drone is None:
            return False
        from hotdog.mission.scout import ScoutRunner

        self.scout = ScoutRunner(self.scene, animator=self.animator)
        self.scout.start()
        self.rebase()
        return True

    def toggle_mission(self):
        """임무 시작 / 잠깐 멈춤 / 이어 가기."""
        if not self.walking:
            print("임무에는 보행 정책이 필요합니다.", flush=True)
            return
        if self.mission_pending:                # 드론을 기다리던 중에 한 번 더: 바로 출발한다
            self.start_mission()
        elif self.mission is None or self.mission.finished:
            scouted = self.scout is not None and self.scout.scan_done
            if (not self.args.no_scout and not scouted and self.floor == 1 and self.scene.drone is not None
                    and self.scene.scenario.fire_floors):
                self.launch_scout()
                self.mission_pending = True
                print("드론이 정찰을 마치면 임무를 시작합니다 (M 을 한 번 더 누르면 바로 출발).", flush=True)
            else:
                self.start_mission()
        else:
            self.pause_mission(not self.mission_paused)

    def start_mission(self):
        """임무를 시작한다. 드론이 찾은 화재 층이 있으면 그 층들을, 없으면 시나리오가 아는 화재 층을 수색한다.

        로봇이 두 대면 층을 나눠 맡는다 (hotdog/mission/team.py).
        """
        from hotdog.mission.team import Team

        self.mission_pending = False
        self.routes = [None] * len(self.views)
        if self.mission is not None:            # 다시 시작: 꺼진 불을 되살린다
            self.mission.close()
            self.fires.reset()
            for w in self.waters:
                w.reset()
        found = self.scout.fire_floors() if self.scout is not None and not self.args.no_scout else []
        self.mission = Team(self.scene, detector=self.args.detector, animator=self.animator, fires=self.fires,
                            waters=self.waters, controllers=self.controllers)
        if found:
            self.mission.set_targets(found)
        print(f"수색할 층: {', '.join(f'{f}층' for f in self.mission.targets)}"
              + (" (드론이 찾은 층)" if found else ""), flush=True)
        self.mission.start()
        self.mission_paused = False
        self.rebase()

    def pause_mission(self, paused: bool):
        if self.mission is None or self.mission.finished or paused == self.mission_paused:
            return
        self.mission_paused = paused
        self.mission.set_paused(paused)
        for w, c in zip(self.waters, self.controllers):
            w.clear()
            c.command[:] = 0.0
        print("임무를 잠깐 멈춥니다 (M 으로 이어 가기)." if paused else "임무를 이어 갑니다.", flush=True)

    @property
    def mission_active(self) -> bool:
        return self.mission is not None and not self.mission_paused and not self.mission.finished

    def detections(self) -> list:
        """고른 로봇의 Body 카메라에 지금 보이는 것들 (감지 상자용). 임무가 카메라 감지기로 돌고 있으면 그 결과를 쓴다."""
        from hotdog.perception.camera import CameraDetector

        if self.mission_active:
            runner = self.mission.runners[self.sel]
            if runner.started and isinstance(runner.detector, CameraDetector):
                return runner.detector.last
        if self.sel not in self._detectors:
            self._detectors[self.sel] = CameraDetector(self.views[self.sel])
        if time.time() - self._seen_at > 0.1:           # 초당 10번이면 충분하다
            self._seen, self._seen_at = self._detectors[self.sel].observe(self.data), time.time()
        return self._seen

    def key_spawn(self, char: str):
        """키 글자에 해당하는 시작 위치 이름 (없으면 None)."""
        cfg = self.scene.cfg
        if char in "1234567890":
            return floor_spawn(cfg, 10 if char == "0" else int(char))
        if char in ("+", "-"):                  # 한 층 위/아래
            return floor_spawn(cfg, int(np.clip(self.floor + (1 if char == "+" else -1), 1, cfg.roof_level)))
        return {"E": "entrance", "S": "stairs"}.get(char)

    def climb(self, up: bool) -> bool:
        """계단으로 한 층 오르거나 내려가는 경로를 따라가기 시작한다."""
        if not self.walking:
            return False
        f = self.floor
        to = int(np.clip(f + (1 if up else -1), 1, self.scene.cfg.roof_level))
        if to == f:
            return False
        self.route = RouteFollower(stair_route(self.scene.cfg, f, to))
        print(f"{self.name}: {f}층 → {to}층 계단으로 이동", flush=True)
        return True

    def advance(self):
        """실제 시간만큼 물리를 진행한다 (한 화면에 최대 50 스텝)."""
        m, d = self.model, self.data
        steps = 0
        for i, route in enumerate(self.routes):  # 계단 경로를 따라가는 중이면 속도 명령을 경로가 정한다
            if route is None:
                continue
            r = self.scene.robots[i]
            w, x, y, z = d.qpos[r.base_qadr + 3:r.base_qadr + 7]
            yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
            self.controllers[i].command[:] = route.command(r.base_pos(d), yaw)
            if route.done:
                self.routes[i] = None
                print(f"{ROBOT_NAMES[i]} 도착: {self.floor_of(i)}층", flush=True)
        if self.mission_pending and self.scout is not None and self.scout.scan_done:
            self.start_mission()                # 드론이 정찰을 마쳤다: 찾은 층으로 출발
        while d.time - self.sim0 < time.time() - self.wall0 and steps < 50:
            if self.scout is not None:
                self.scout.control()            # 드론의 정찰 판단과 비행 제어
            if self.mission is not None and not self.mission_paused and not self.mission.finished:
                self.mission.control()          # 임무 상태기계가 속도 명령과 물대포를 정한다
                self.scene.step()
            else:
                for i, c in enumerate(self.controllers):        # 물은 고른 로봇만 쏜다
                    c.step(d, 0.0, self.spray_tilt if self.spraying and i == self.sel else 0.0)
                self.scene.step()
                if d.time >= self.next_water:   # 직접 쏘는 물 (50 Hz)
                    self.next_water = max(self.next_water + 0.02, d.time)
                    for i, w in enumerate(self.waters):
                        for name in w.step(d, 0.02, self.spraying and i == self.sel):
                            print(f"불이 꺼졌습니다: {name}", flush=True)
            steps += 1
        if steps == 50:                         # 너무 밀렸으면 따라잡으려 하지 않는다
            self.rebase()
        self.animator.update(d.time)
        for chase in self.scene.chases:
            chase.update(d)
        if self.classic:                        # Filament 쪽은 그릴 때 렌더러가 알아서 한다
            sync_world_geoms(m, d)
        if d.time - self.last_scan >= 0.1:      # 라이다 10 Hz (고른 로봇의 것)
            self.last_scan = d.time
            robot = self.robot
            if self.show_lidar:
                robot.lidar.scan(d)
                self.points = robot.lidar.points()
                if self.args.lidar and int(d.time * 10) % 10 == 0:
                    imu = robot.imu.read(d)
                    print(f"t={d.time:5.1f}s  rpy={imu.rpy.round(3)}  gyro={imu.gyro.round(3)}  "
                          f"accel={imu.accel.round(2)}  lidar min={robot.lidar.ranges.min():.2f} m", flush=True)
            else:
                self.points = None


def run_filament(args):
    import glfw

    from hotdog.render import FilamentRenderer, LampShadows

    sim = Simulation(args, classic=False)
    model, data = sim.model, sim.data

    if not glfw.init():
        raise RuntimeError("GLFW 를 초기화하지 못했습니다 (화면이 있는 환경에서 실행하세요).")
    window = glfw.create_window(args.width, args.height, "Hotdog - Filament", None, None)
    glfw.make_context_current(window)
    glfw.swap_interval(0)       # 수직동기를 기다리면 화면 한 장이 33 ms 를 조금만 넘어도 50 ms 로 밀린다
    context = mujoco.MjrContext(model, mujoco.mjtFontScale.mjFONTSCALE_150)   # 화면에 픽셀과 글자를 그리는 용도
    width, height = glfw.get_framebuffer_size(window)
    renderer = FilamentRenderer(model, width, height)

    cam = mujoco.MjvCamera()
    cam.lookat[:] = sim.robot.base_pos(data)
    cam.distance, cam.azimuth, cam.elevation = 6.0, 120, -20
    drone = sim.scene.drone
    views = ["free", "chase", "body"] + (["drone"] if drone is not None else [])
    labels = {"free": "FREE VIEW", "chase": "CHASE", "body": "BODY CAM", "drone": "SCOUT DRONE"}
    scout_names = ["IDLE", "TAKEOFF", "ASCEND", "ROOF", "DESCEND", "WATCH"]

    def view_camera():
        """지금 시점의 카메라 (추적 · Body 는 고른 로봇의 것). 드론 시점은 앞 카메라인데, 옥상 위에서는 아래 카메라다."""
        if state["view"] == "free":
            return cam
        if state["view"] == "chase":
            return sim.scene.chases[sim.sel].name
        if state["view"] == "body":
            return sim.robot.body_cam
        over_roof = sim.scout is not None and sim.scout.state == core.SCOUT_ROOF
        return drone.down_cam if over_roof else drone.front_cam

    state = {"view": args.view, "follow": False, "last": None, "quit": False}

    def on_key(_w, key, _sc, action, _mods):
        if action != glfw.PRESS:
            return
        if key == glfw.KEY_ESCAPE:
            state["quit"] = True
        elif key == glfw.KEY_C:
            state["view"] = views[(views.index(state["view"]) + 1) % len(views)]
        elif key == glfw.KEY_F:
            state["follow"] = not state["follow"]
        elif key == glfw.KEY_L:
            sim.show_lidar = not sim.show_lidar
        elif key == glfw.KEY_B:
            sim.show_boxes = not sim.show_boxes
        elif key in (glfw.KEY_UP, glfw.KEY_DOWN, glfw.KEY_LEFT, glfw.KEY_RIGHT):
            sim.route = None                    # 걷기 명령은 아래에서 누르고 있는 동안 읽는다
            sim.pause_mission(True)
        elif key == glfw.KEY_M:
            sim.toggle_mission()
        elif key == glfw.KEY_R:
            sim.launch_scout()
        elif key == glfw.KEY_TAB:
            sim.select()
            cam.lookat[:] = sim.robot.base_pos(data)
        elif key in (glfw.KEY_U, glfw.KEY_D):
            sim.climb(up=key == glfw.KEY_U)
        else:
            char = {glfw.KEY_PAGE_UP: "+", glfw.KEY_PAGE_DOWN: "-"}.get(key) or (chr(key) if 32 <= key < 127 else "")
            if char and sim.respawn(sim.key_spawn(char)):
                cam.lookat[:] = sim.robot.base_pos(data)

    def on_cursor(w, x, y):
        last, state["last"] = state["last"], (x, y)
        if last is None:
            return
        dx, dy = x - last[0], y - last[1]
        az = np.deg2rad(cam.azimuth)
        if glfw.get_mouse_button(w, glfw.MOUSE_BUTTON_LEFT) == glfw.PRESS:
            cam.azimuth -= 0.25 * dx
            cam.elevation = float(np.clip(cam.elevation - 0.25 * dy, -89, 89))
        elif glfw.get_mouse_button(w, glfw.MOUSE_BUTTON_RIGHT) == glfw.PRESS:
            k = 0.0015 * cam.distance
            cam.lookat[0] -= k * dx * np.sin(az)
            cam.lookat[1] += k * dx * np.cos(az)
            if glfw.get_key(w, glfw.KEY_LEFT_SHIFT) == glfw.PRESS:
                cam.lookat[2] += k * dy
            else:
                cam.lookat[0] += k * dy * np.cos(az)
                cam.lookat[1] += k * dy * np.sin(az)

    def on_scroll(_w, _dx, dy):
        cam.distance = float(np.clip(cam.distance * 0.9 ** dy, 0.3, 120.0))

    glfw.set_key_callback(window, on_key)
    glfw.set_cursor_pos_callback(window, on_cursor)
    glfw.set_scroll_callback(window, on_scroll)

    start, frames, fps, fps_t0 = time.time(), 0, 0.0, time.time()
    help_text = "1-9,0 floor   PgUp/PgDn   E entrance   S stairs   C view   F follow   L lidar   B boxes   Esc quit"
    if len(sim.views) > 1:
        help_text = "Tab robot   " + help_text
    if sim.walking:
        help_text = ("arrows walk/turn   Shift+arrows side step   Space water   U/D stairs   M mission   R drone\n"
                     + help_text)
    state_names = ["IDLE", "SEARCH", "SCAN", "APPROACH", "EXTINGUISH", "STAIRS", "RETURN", "DONE", "FAILED", "RECOVER"]
    if args.scout:
        sim.launch_scout()
    if args.mission:
        sim.toggle_mission()
    shadows = None if args.fast else LampShadows(model)
    # --command 로 준 값 (방향키를 놓으면 이 값). 첫 로봇에만 듣는다
    fixed_cmd = sim.controllers[0].command.copy() if sim.walking else None
    last_t = time.time()
    while not glfw.window_should_close(window) and not state["quit"]:
        now = time.time()
        dt, last_t = min(now - last_t, 0.1), now
        cmd = sim.controller.command if sim.walking else None      # 고른 로봇의 속도 명령
        if cmd is not None and sim.route is None and not sim.mission_active:   # 누르고 있는 방향키로 속도 명령
            held = lambda k: glfw.get_key(window, k) == glfw.PRESS
            shift = held(glfw.KEY_LEFT_SHIFT) or held(glfw.KEY_RIGHT_SHIFT)
            want = fixed_cmd.copy() if sim.sel == 0 else np.zeros(3)
            if held(glfw.KEY_UP) or held(glfw.KEY_DOWN):
                want[0] = 1.0 if held(glfw.KEY_UP) else -0.6
            side = (1.0 if held(glfw.KEY_LEFT) else 0.0) - (1.0 if held(glfw.KEY_RIGHT) else 0.0)
            if side and shift:
                want[1] = 0.4 * side
            elif side:
                want[2] = 1.0 * side
            cmd += np.clip(want - cmd, -2.0 * dt, 2.0 * dt)
        sim.spraying = not sim.mission_active and glfw.get_key(window, glfw.KEY_SPACE) == glfw.PRESS
        sim.advance()
        set_markers(model, sim.points if sim.points is not None else [])
        if state["follow"]:
            cam.lookat[:] = sim.robot.base_pos(data)
        w, h = glfw.get_framebuffer_size(window)
        if w > 0 and h > 0:
            if (w, h) != (renderer.width, renderer.height):
                renderer.resize(w, h)
            if shadows is not None:             # 그림자는 보는 곳 가까운 천장등에만
                shadows.focus(cam.lookat if state["view"] == "free" else sim.robot.base_pos(data))
            shown = view_camera()
            image = renderer.render(data, shown)
            if sim.show_boxes and state["view"] == "body":
                from hotdog.perception.camera import annotate, fit

                image = np.asarray(annotate(image, sim.detections(), *fit(w, h)))
            elif sim.show_boxes and state["view"] == "drone" and sim.scout is not None:
                from hotdog.perception.camera import annotate, fit

                det = sim.scout.detector        # 드론이 마지막으로 본 것 (정찰 중 초당 5번, 지켜볼 때 1번)
                image = np.asarray(annotate(image, [s for s in det.last if s.camera == shown],
                                            *fit(w, h, det.height, det.width)))
            viewport = mujoco.MjrRect(0, 0, w, h)
            mujoco.mjr_drawPixels(np.ascontiguousarray(image[::-1]).ravel(), None, viewport, context)
            mujoco.mjr_overlay(mujoco.mjtFont.mjFONT_NORMAL, mujoco.mjtGridPos.mjGRID_BOTTOMLEFT, viewport,
                               help_text, f"{fps:4.0f} fps", context)
            walk = f"   cmd {cmd[0]:+.1f} {cmd[1]:+.1f} m/s {cmd[2]:+.1f} rad/s" if cmd is not None else ""
            mission = ""
            if sim.mission is not None:
                objs = sim.mission.objects()            # 로봇들이 적어 둔 것을 합친 것
                fires = [o for o in objs if o.kind == core.FIRE]
                mission = (f"\nMISSION{' PAUSED' if sim.mission_paused else ''}"
                           f"   fires out {sum(o.status == core.EXTINGUISHED for o in fires)}/{len(fires)}"
                           f"   people found {sum(o.kind == core.PERSON for o in objs)}"
                           f"   t {data.time:.0f} s")
                for r, mine in zip(sim.mission.runners, sim.mission.plan):
                    what = "standby" if not mine else (state_names[r.state] + ("  WAIT" if r.out.waiting else ""))
                    floors = ",".join(str(f) for f in mine) or "-"
                    mission += (f"\n{'>' if r.scene.index == sim.sel else ' '} {r.scene.name.upper()}  {what}"
                                f"   {sim.floor_of(r.scene.index)}F   floors {floors}")
            elif sim.mission_pending:
                mission = "\nMISSION waits for the drone"
            if sim.scout is not None:
                floors = ", ".join(f"{f}F" for f in sim.scout.fire_floors()) or "-"
                mission += f"\nDRONE {scout_names[sim.scout.state]}   fire floors {floors}"
            who = f"{sim.name.upper()} " if state["view"] in ("chase", "body") or len(sim.views) > 1 else ""
            who = "" if state["view"] == "drone" else who
            mujoco.mjr_overlay(mujoco.mjtFont.mjFONT_NORMAL, mujoco.mjtGridPos.mjGRID_TOPLEFT, viewport,
                               f"{who}{labels[state['view']]}   {sim.floor}F{walk}{mission}", "", context)
            glfw.swap_buffers(window)
        glfw.poll_events()
        frames += 1
        if time.time() - fps_t0 > 0.5:
            fps, frames, fps_t0 = frames / (time.time() - fps_t0), 0, time.time()
        if args.duration and time.time() - start > args.duration:
            break
    print(f"마지막 화면 갱신 속도: {fps:.0f} fps", flush=True)
    renderer.close()


def run_classic(args):
    import mujoco.viewer

    sim = Simulation(args, classic=True)
    model, data, robot = sim.model, sim.data, sim.scene.robot      # 기본 뷰어는 첫 로봇만 조종한다
    pending = []

    def draw_points(viewer, points, radius=0.03, rgba=(0.1, 1.0, 1.0, 1.0)):
        scn = viewer.user_scn
        with viewer.lock():
            scn.ngeom = 0
            for pt in points[: scn.maxgeom]:
                mujoco.mjv_initGeom(scn.geoms[scn.ngeom], mujoco.mjtGeom.mjGEOM_SPHERE,
                                    np.array([radius, 0, 0]), pt, np.eye(3).flatten(),
                                    np.array(rgba, dtype=np.float32))
                scn.ngeom += 1

    if args.scout:
        sim.launch_scout()
    if args.mission:
        sim.toggle_mission()
    with mujoco.viewer.launch_passive(model, data, key_callback=lambda key: pending.append(key)) as viewer:
        viewer.cam.lookat[:] = robot.base_pos(data)
        viewer.cam.distance, viewer.cam.azimuth, viewer.cam.elevation = 6.0, 120, -20
        start = time.time()
        while viewer.is_running():
            if pending:
                key = pending.pop()
                # 방향키(GLFW 262~265)로 속도를 조금씩 바꾸고 End(269)로 멈춘다
                if sim.walking and key in (262, 263, 264, 265, 269):
                    c = sim.controller.command
                    if key == 269:
                        c[:] = 0
                    else:
                        i, step = {265: (0, 0.2), 264: (0, -0.2), 263: (2, 0.3), 262: (2, -0.3)}[key]
                        c[i] = float(np.clip(c[i] + step, -1.0, 1.0))
                    print(f"명령: 앞 {c[0]:+.1f} m/s, 회전 {c[2]:+.1f} rad/s", flush=True)
                    continue
                # 기본 뷰어가 글자 키를 이미 쓰고 있어서 숫자 키와 PageUp/PageDown(GLFW 266/267)만 받는다
                char = {266: "+", 267: "-"}.get(key) or (chr(key) if ord("0") <= key <= ord("9") else "")
                if char and sim.respawn(sim.key_spawn(char)):
                    viewer.cam.lookat[:] = robot.base_pos(data)
            sim.advance()
            if sim.points is not None:
                draw_points(viewer, sim.points)
            viewer.sync()
            if args.duration and time.time() - start > args.duration:
                break
            time.sleep(1 / 120)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--spawn", default="entrance", help="첫 로봇의 시작 자리 (둘째는 늘 출입구 앞)")
    ap.add_argument("--robots", type=int, default=2, choices=[1, 2], help="Go2 의 수 (기본 2)")
    ap.add_argument("--no-hazards", action="store_true")
    ap.add_argument("--seed", type=int, help="화재 시나리오의 씨앗 (같으면 같은 층에 같은 불. 없으면 매번 다르다)")
    ap.add_argument("--scenario", default="random", choices=["random", "all"],
                    help="random: 2~3개 층에 불 (기본). all: 모든 층에 불이 두세 곳씩 있는 예전 시나리오")
    ap.add_argument("--cutaway", action="store_true", help="외벽을 반투명하게")
    ap.add_argument("--lidar", action="store_true", help="라이다가 맞은 점을 그리고 IMU 값을 출력")
    ap.add_argument("--view", default="free", choices=["free", "chase", "body", "drone"],
                    help="처음 시점 (C 키로 바꾼다)")
    ap.add_argument("--fast", action="store_true", help="천장등 그림자를 끈다 (약 2배 빠름)")
    ap.add_argument("--classic", action="store_true", help="MuJoCo 기본 뷰어(고전 OpenGL 렌더러)")
    ap.add_argument("--stand", action="store_true", help="보행 정책을 쓰지 않고 제자리에 서 있기만")
    ap.add_argument("--command", default="0,0,0", help="처음 속도 명령 '앞,옆,회전' (m/s, m/s, rad/s)")
    ap.add_argument("--mission", action="store_true",
                    help="드론 정찰에 이어 수색 · 진압 임무를 바로 시작 (뷰어 안에서는 M 키)")
    ap.add_argument("--scout", action="store_true", help="정찰 드론을 바로 띄운다 (뷰어 안에서는 R 키)")
    ap.add_argument("--no-scout", action="store_true", help="임무를 드론 정찰 없이 시나리오가 아는 화재 층으로 시작한다")
    ap.add_argument("--detector", default="camera", choices=["camera", "truth"],
                    help="임무의 감지기. camera: Body 카메라 그림 (기본), truth: 정답 위치")
    ap.add_argument("--boxes", action="store_true",
                    help="Body 카메라 · 드론 카메라 시점에 감지 상자를 그린다 (뷰어 안에서는 B 키)")
    ap.add_argument("--width", type=int, default=1280)
    ap.add_argument("--height", type=int, default=720)
    ap.add_argument("--duration", type=float, default=0.0, help="초. 0 이면 창을 닫을 때까지")
    args = ap.parse_args()

    (run_classic if args.classic else run_filament)(args)

    # 이 노트북에서는 GLFW 가 프로세스 종료 때 세그폴트를 낸다(수업용 mujoco_env 도 같음).
    # 창은 이미 닫혔으므로 정리 단계를 건너뛰고 바로 끝낸다.
    sys.stdout.flush()
    os._exit(0)


if __name__ == "__main__":
    main()
