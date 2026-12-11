"""Hotdog 보행 학습 환경: MuJoCo Warp 로 GPU 에서 수천 대를 한꺼번에 돌린다 (rsl_rl 의 VecEnv).

정책은 50 Hz 로 관절 목표 각도를 낸다 (기본 자세 + 0.25 x 행동). 목표 각도는 PD(kp 50, kd 0.5)로 토크가 된다.
명령은 몸 기준 (앞 속도, 옆 속도, 회전 속도) 이고 3~8초마다 바뀐다.

보상과 넘어짐 판정은 두 묶음 중에서 고른다 (REWARDS, EnvConfig.fall_on).
- "legged" (기본, 지금 정책을 학습한 묶음): legged_gym / Isaac Lab 의 Go2 험지 과제 방식. 몸통 상자가 지형에 닿으면
  넘어진 것이고, 머리나 허벅지가 닿는 것은 벌점이다 (머리가 닿으면 끝내던 때는 계단 앞에서 얼어붙는 정책이 되었다).
- "mjlab": mjlab 의 Go1 험지 과제 방식. 허벅지/엉덩이가 닿으면 넘어진 것이고, 발을 10 cm 들도록 이끄는 보상,
  발 미끄러짐 벌점, 지형 기울기에 맞춘 몸 자세 보상을 쓴다.
어느 쪽이든 걸음마다의 보상 합은 0 아래로 내려가지 않게 자르고, 난이도는 "명령대로라면 갔어야 할 거리" 에 견준
실제 이동 거리로 올리고 내린다.

관측 (정책)
  몸통 속도 3, 자이로 3, 중력 방향 3, 명령 3, 관절 각도 12, 관절 속도 12, 직전 행동 12, 발밑 높이 스캔 15 x 9 = 135
  몸통 속도는 실제 로봇이라면 상태 추정기가 주는 값이다. 이것이 없으면 정책이 계단에 걸려 멈춘 것을 알아채지 못한다.
  높이 스캔은 몸 기준 앞 -0.6~0.8 m, 옆 -0.4~0.4 m 를 10 cm 간격으로 잰 지면 높이다 (건물에서는 광선으로 잰다).
가치 함수는 잡음 없는 값에 발 접촉(4)을 더 본다.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import mujoco
import mujoco_warp as mjw
import numpy as np
import torch
import warp as wp
from tensordict import TensorDict

from . import model as tmodel
from .terrain import Terrain, TerrainConfig, generate

SCAN_X = torch.arange(-0.6, 0.8001, 0.1)
SCAN_Y = torch.arange(-0.4, 0.4001, 0.1)
ACTION_SCALE = 0.25
CONTROL_DT = 0.02
BASE_HEIGHT = 0.30          # 높이 스캔의 기준 (서 있을 때 몸통 높이 근처)


# 보상 묶음. "mjlab": mjlab 의 Go1 험지 과제 방식, "legged": legged_gym / Isaac Lab 의 Go2 험지 과제 방식
REWARDS = {
    "mjlab": dict(track_lin_vel=2.0, track_ang_vel=2.0, upright=1.0, pose=1.0, dof_pos_limits=-1.0, action_rate=-0.05,
                  foot_clearance=-2.0, foot_swing=-0.25, foot_slip=-0.1, body_contact=-0.5, calf_contact=-0.2),
    "legged": dict(track_lin_xy=1.5, track_yaw=0.75, lin_vel_z=-2.0, ang_vel_xy=-0.05, torques=-2e-4, dof_acc=-2.5e-7,
                   action_rate=-0.01, feet_air_time=0.25, thigh_contact=-1.0, head_contact=-1.0, dof_pos_limits=-2.0,
                   stand_still=-0.5, progress=1.0),
}


@dataclass
class EnvConfig:
    num_envs: int = 4096
    episode_s: float = 20.0
    command_s: tuple = (3.0, 8.0)       # 명령이 바뀌는 간격 (초)
    vx: tuple = (-0.8, 1.2)
    vy: tuple = (-0.5, 0.5)
    wz: tuple = (-1.0, 1.0)
    still_prob: float = 0.1             # 가만히 서 있으라는 명령의 비율
    heading_prob: float = 0.3           # 회전 명령 대신 목표 방향을 주는 비율
    forward_prob: float = 0.2           # 옆걸음, 회전 없이 앞으로만 가라는 명령의 비율
    foot_height: float = 0.10           # 걸을 때 발을 드는 목표 높이 (m)
    push_s: float = 8.0
    push_vel: float = 0.5
    friction: tuple = (0.4, 1.25)
    kp_scale: tuple = (0.85, 1.15)
    added_mass: tuple = (-1.0, 3.0)     # 몸통 질량 변화 (kg): 물탱크 물 양 같은 것
    obs_noise: bool = True
    lin_vel_obs: bool = True            # 정책이 몸통 속도를 본다
    fall_on: str = "base"               # 넘어짐 판정: "base" 몸통 상자가 닿음, "thigh" 허벅지/엉덩이가 닿음
    max_init_level: int = 3
    sim_dt: float = tmodel.SIM_DT
    terrain: TerrainConfig = field(default_factory=TerrainConfig)
    rewards: dict = field(default_factory=lambda: dict(REWARDS["legged"]))


def quat_rotate_inverse(q: torch.Tensor, v: torch.Tensor) -> torch.Tensor:
    """세계 벡터 v 를 쿼터니언 q(w, x, y, z) 의 몸 좌표로."""
    w, xyz = q[:, :1], q[:, 1:]
    return v * (2 * w ** 2 - 1) - 2 * w * torch.cross(xyz, v, dim=-1) + 2 * xyz * (xyz * v).sum(-1, keepdim=True)


def yaw_of(q: torch.Tensor) -> torch.Tensor:
    w, x, y, z = q.unbind(-1)
    return torch.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


class HotdogWalkEnv:
    """rsl_rl.env.VecEnv 와 같은 모양 (num_envs, num_actions, max_episode_length, episode_length_buf, ...)."""

    def __init__(self, cfg: EnvConfig | None = None, device: str = "cuda:0", seed: int = 0):
        self.cfg = cfg or EnvConfig()
        self.device = torch.device(device)
        torch.manual_seed(seed)
        self.num_envs = n = self.cfg.num_envs
        self.terrain: Terrain = generate(self.cfg.terrain)
        asset, geom = self.terrain.hfield_xml()
        tm = tmodel.build(geom, sim_dt=self.cfg.sim_dt, asset=asset)
        self.terrain.fill_hfield(tm.model)
        self.tm = tm
        mjm = tm.model
        self.substeps = int(round(CONTROL_DT / mjm.opt.timestep))
        self.num_actions = 12
        self.max_episode_length = int(round(self.cfg.episode_s / CONTROL_DT))

        # --- 장치 위의 모델과 데이터 (몇 가지 값은 환경마다 다르게) -------------------
        batched = {"geom_friction": n, "actuator_gainprm": n, "actuator_biasprm": n, "body_mass": n}
        self.m = mjw.put_model(mjm, batch_sizes=batched)
        mjd = mujoco.MjData(mjm)
        mjd.qpos[:] = tm.default_qpos
        mujoco.mj_forward(mjm, mjd)
        self.d = mjw.put_data(mjm, mjd, nworld=n, nconmax=64, njmax=256)
        self.m.opt.warn_overflow = 0                      # 선 탐색 반복 한도 경고가 매 스텝 찍히지 않게
        t = wp.to_torch
        self.qpos, self.qvel, self.ctrl = t(self.d.qpos), t(self.d.qvel), t(self.d.ctrl)
        self.act_force = t(self.d.actuator_force)
        self.geom_xpos = t(self.d.geom_xpos)
        self.act_force_all = t(self.d.actuator_force)
        self.con_geom, self.con_world = t(self.d.contact.geom), t(self.d.contact.worldid)
        self.con_dist, self.nacon = t(self.d.contact.dist), t(self.d.nacon)
        self.friction = t(self.m.geom_friction)
        self.gain, self.bias = t(self.m.actuator_gainprm), t(self.m.actuator_biasprm)
        self.mass = t(self.m.body_mass)
        self._mass0 = self.mass[:, tm.base_body].clone()
        self._reset_mask = wp.zeros(n, dtype=bool)
        self._reset_mask_t = t(self._reset_mask)
        # 접촉이나 제약이 버퍼(nconmax, njmax)를 넘치면 MuJoCo Warp 는 넘친 것을 버리고 표시만 남긴다.
        # 반복 횟수 한도에 닿았다는 표시는 흔하고 해롭지 않으므로 뺀다
        self.overflow = t(self.d.overflow)
        self._buffer_bits = sum(int(e) for e in mjw.OverflowType if e.name not in ("ITERATIONS", "LS_ITERATIONS"))

        dev = self.device
        self.leg_q = torch.as_tensor(tm.leg_qadr, device=dev)
        self.leg_v = torch.as_tensor(tm.leg_vadr, device=dev)
        self.leg_act = torch.as_tensor(tm.leg_act, device=dev)
        self.q0 = torch.as_tensor(tm.default_qpos, device=dev, dtype=torch.float32)
        self.default_leg = self.q0[self.leg_q]
        lim = torch.as_tensor(mjm.jnt_range[[mjm.joint('go2/' + j).id for j in tmodel.LEG_JOINTS]], device=dev, dtype=torch.float32)
        mid, half = lim.mean(1), (lim[:, 1] - lim[:, 0]) / 2
        self.soft_lo, self.soft_hi = mid - 0.9 * half, mid + 0.9 * half
        self.part = torch.as_tensor(tm.part, device=dev)
        self.feet = torch.as_tensor(tm.feet_geoms, device=dev)
        self.foot_radius = float(mjm.geom_size[tm.feet_geoms[0], 0])
        hip_thigh, calf = torch.tensor([1.0, 1.0, 0.0] * 4, device=dev), torch.tensor([0.0, 0.0, 1.0] * 4, device=dev)
        self.pose_std_stand = 0.05 * hip_thigh + 0.1 * calf      # 서 있을 때는 기본 자세에 가깝게
        self.pose_std_walk = 0.3 * hip_thigh + 0.6 * calf        # 걸을 때는 느슨하게
        self.ngeom = mjm.ngeom
        self.heights = torch.as_tensor(self.terrain.heights, device=dev)
        self.origins = torch.as_tensor(self.terrain.origins, device=dev, dtype=torch.float32)
        gx, gy = torch.meshgrid(SCAN_X, SCAN_Y, indexing="ij")
        self.scan_pts = torch.stack([gx.ravel(), gy.ravel()], -1).to(dev)          # (135, 2)
        self.num_scan = self.scan_pts.shape[0]
        centered = self.scan_pts - self.scan_pts.mean(0)
        self.fit_x = centered[:, 0] / (centered[:, 0] ** 2).sum()                  # 스캔에 평면을 맞추는 계수
        self.fit_y = centered[:, 1] / (centered[:, 1] ** 2).sum()

        # --- 상태 ---------------------------------------------------------------
        z = lambda *s, **kw: torch.zeros(*s, device=dev, **kw)
        self.actions, self.last_actions = z(n, 12), z(n, 12)
        self.commands = z(n, 3)
        self.heading_mode = z(n, dtype=torch.bool)
        self.heading_target = z(n)
        self.cmd_left = z(n)                    # 다음 명령까지 남은 시간
        self.cmd_disp = z(n, 2)                 # 이번 에피소드에 명령대로라면 움직였을 변위 (세계 좌표)
        self.start_xy = z(n, 2)
        self.curriculum = True                  # 평가할 때는 끈다
        self.episode_length_buf = z(n, dtype=torch.long)
        self.last_contact = z(n, 4, dtype=torch.bool)
        self.air_time, self.last_dof_vel = z(n, 4), z(n, 12)
        self.peak = z(n, 4)                     # 이번 걸음에서 발이 올라간 최고 높이
        self.last_foot_pos = z(n, 4, 3)
        self.level = torch.randint(0, self.cfg.max_init_level + 1, (n,), device=dev)
        self.column = torch.randint(0, len(self.terrain.kinds), (n,), device=dev)
        self.is_stairs = torch.tensor([k.startswith("stairs") for k in self.terrain.kinds], device=dev)
        self.is_up = torch.tensor([k == "stairs_up" for k in self.terrain.kinds], device=dev)
        self.env_origin = z(n, 3)
        self.global_step = 0
        self.force_limit = torch.as_tensor(mjm.actuator_forcerange[tm.leg_act, 1], device=dev, dtype=torch.float32)
        self.health = dict(buffer_overflow=z(n, dtype=torch.bool), torque_saturation=z(()), action_clip=z(()), steps=0)
        self.ep_sums: dict[str, torch.Tensor] = {k: z(n) for k in self.cfg.rewards}
        self.extras: dict = {}

        self._randomize_dynamics(torch.ones(n, dtype=torch.bool, device=dev))
        self._reset_envs(torch.ones(n, dtype=torch.bool, device=dev))
        self._capture()
        self._compute_contacts()
        self.last_foot_pos = self.geom_xpos[:, self.feet].clone()
        self._update_scan()
        self.obs = self._observations()

    # ------------------------------------------------------------------ 물리
    def _capture(self):
        mjw.step(self.m, self.d)                       # 커널을 미리 컴파일
        with wp.ScopedCapture() as cap:
            for _ in range(self.substeps):
                mjw.step(self.m, self.d)
        self._graph = cap.graph

    def _randomize_dynamics(self, mask: torch.Tensor):
        k = int(mask.sum())
        if not k:
            return
        u = lambda lo_hi: torch.empty(k, device=self.device).uniform_(*lo_hi)
        self.friction[mask, :, 0] = u(self.cfg.friction)[:, None]
        kp = tmodel.KP * u(self.cfg.kp_scale)
        idx = mask.nonzero().squeeze(1)
        for a in self.tm.leg_act:
            self.gain[idx, a, 0] = kp
            self.bias[idx, a, 1] = -kp
        self.mass[idx, self.tm.base_body] = self._mass0[idx] + u(self.cfg.added_mass)

    def _resample_commands(self, mask: torch.Tensor):
        k = int(mask.sum())
        if not k:
            return
        c = self.cfg
        u = lambda lo_hi: torch.empty(k, device=self.device).uniform_(*lo_hi)
        rand = lambda p: torch.rand(k, device=self.device) < p
        cmd = torch.stack([u(c.vx), u(c.vy), u(c.wz)], -1)
        small = cmd[:, :2].norm(dim=1) < 0.15
        cmd[small, :2] = 0.0
        forward, heading, still = rand(c.forward_prob), rand(c.heading_prob), rand(c.still_prob)
        cmd[forward, 0] = cmd[forward, 0].abs().clamp(min=0.3)
        cmd[forward, 1:] = 0.0
        cmd[still] = 0.0
        self.commands[mask] = cmd
        self.heading_mode[mask] = heading & ~forward & ~still
        self.heading_target[mask] = u((-math.pi, math.pi))
        self.cmd_left[mask] = u(c.command_s)

    def _heading_command(self):
        """목표 방향을 받은 로봇은 회전 명령을 방향 오차로 정한다."""
        err = torch.remainder(self.heading_target - yaw_of(self.qpos[:, 3:7]) + math.pi, 2 * math.pi) - math.pi
        wz = (0.8 * err).clamp(*self.cfg.wz)
        self.commands[:, 2] = torch.where(self.heading_mode, wz, self.commands[:, 2])

    def _terrain_height(self, xy: torch.Tensor) -> torch.Tensor:
        res = self.terrain.cfg.res
        rows, cols = self.heights.shape
        c = ((xy[..., 0] - self.terrain.x0) / res).round().long().clamp(0, cols - 1)
        r = ((xy[..., 1] - self.terrain.y0) / res).round().long().clamp(0, rows - 1)
        return self.heights[r, c]

    def _update_curriculum(self, mask: torch.Tensor):
        """명령대로라면 갔어야 할 거리의 80% (또는 칸의 절반)를 갔으면 어려운 칸으로, 절반도 못 갔으면 쉬운 칸으로."""
        if self.global_step == 0 or not self.curriculum:
            return
        dist = (self.qpos[mask, :2] - self.start_xy[mask]).norm(dim=1)
        # 일찍 끝난 에피소드는 남은 시간만큼 더 갔어야 한다 (넘어진다고 요구 거리가 줄지 않게)
        left = (self.max_episode_length - self.episode_length_buf[mask]).clamp(min=0) * CONTROL_DT
        commanded = self.cmd_disp[mask].norm(dim=1) + self.commands[mask, :2].norm(dim=1) * left
        up = (dist > (0.8 * commanded).clamp(max=self.terrain.cfg.tile / 2)) & (commanded >= 1.0)
        down = (dist < 0.5 * commanded) & ~up
        lv = self.level[mask] + up.long() - down.long()
        top = self.terrain.cfg.levels
        lv = torch.where(lv >= top, torch.randint_like(lv, 0, top), lv.clamp(min=0))
        self.level[mask] = lv

    def _reset_envs(self, mask: torch.Tensor):
        idx = mask.nonzero().squeeze(1)
        k = len(idx)
        if not k:
            return
        self._update_curriculum(mask)
        self._reset_mask_t.copy_(mask)
        mjw.reset_data(self.m, self.d, self._reset_mask)
        org = self.origins[self.level[idx], self.column[idx]]
        xy = org[:, :2] + torch.empty(k, 2, device=self.device).uniform_(-0.5, 0.5)
        ground = self._terrain_height(xy[:, None, :] + torch.tensor(
            [[0, 0], [0.3, 0.2], [0.3, -0.2], [-0.3, 0.2], [-0.3, -0.2]], device=self.device)).amax(1)
        yaw = torch.empty(k, device=self.device).uniform_(-math.pi, math.pi)
        q = self.q0.expand(k, -1).clone()
        q[:, 0:2] = xy
        q[:, 2] = ground + 0.36
        q[:, 3], q[:, 6] = torch.cos(yaw / 2), torch.sin(yaw / 2)
        q[:, 4:6] = 0
        q[:, self.leg_q] = self.default_leg * torch.empty(k, 12, device=self.device).uniform_(0.9, 1.1)
        self.qpos[idx] = q
        v = torch.zeros(k, self.qvel.shape[1], device=self.device)
        v[:, :6] = torch.empty(k, 6, device=self.device).uniform_(-0.3, 0.3)
        self.qvel[idx] = v
        self.ctrl[idx] = 0.0
        self.ctrl[idx[:, None], self.leg_act] = q[:, self.leg_q]
        self.env_origin[idx] = org
        self.start_xy[idx] = xy
        self.cmd_disp[idx] = 0
        self.actions[idx] = 0
        self.last_actions[idx] = 0
        self.peak[idx] = 0
        self.air_time[idx] = 0
        self.last_dof_vel[idx] = 0
        self.last_contact[idx] = False
        self.episode_length_buf[idx] = 0
        self._resample_commands(mask)
        self._heading_command()
        self._randomize_dynamics(mask)

    # ------------------------------------------------------------------ 관측
    def _compute_contacts(self):
        n_all = self.con_geom.shape[0]
        valid = (torch.arange(n_all, device=self.device) < self.nacon[0]) & (self.con_dist < 0.005)
        hit = torch.zeros(self.num_envs * self.ngeom, dtype=torch.bool, device=self.device)
        w = self.con_world.long().clamp(0, self.num_envs - 1)
        for side in (0, 1):
            g = self.con_geom[:, side].long().clamp(0, self.ngeom - 1)
            hit.index_fill_(0, (w * self.ngeom + g)[valid], True)
        self.touch = hit.view(self.num_envs, self.ngeom)
        self.foot_contact = self.touch[:, self.feet]

    def _base_state(self):
        quat = self.qpos[:, 3:7]
        lin = quat_rotate_inverse(quat, self.qvel[:, 0:3])
        ang = self.qvel[:, 3:6]                                  # 자유 관절의 각속도는 이미 몸 좌표
        grav = quat_rotate_inverse(quat, torch.tensor([0.0, 0.0, -1.0], device=self.device).expand(self.num_envs, 3))
        return quat, lin, ang, grav

    def _update_scan(self):
        """발밑 높이 스캔(관측)과, 스캔에 맞춘 평면의 법선(지형 기울기)을 구해 둔다."""
        yaw = yaw_of(self.qpos[:, 3:7])
        c, s = torch.cos(yaw)[:, None], torch.sin(yaw)[:, None]
        px, py = self.scan_pts[:, 0][None], self.scan_pts[:, 1][None]
        xy = torch.stack([self.qpos[:, 0:1] + c * px - s * py, self.qpos[:, 1:2] + s * px + c * py], -1)
        h = self._terrain_height(xy)
        self.scan = (self.qpos[:, 2:3] - BASE_HEIGHT - h).clamp(-1.0, 1.0)
        sx, sy = (h * self.fit_x).sum(1), (h * self.fit_y).sum(1)      # 몸 앞쪽, 옆쪽 기울기
        normal = torch.stack([-(c[:, 0] * sx - s[:, 0] * sy), -(s[:, 0] * sx + c[:, 0] * sy), torch.ones_like(sx)], -1)
        self.terrain_normal = normal / normal.norm(dim=1, keepdim=True)

    def height_scan(self) -> torch.Tensor:
        self._update_scan()
        return self.scan

    def _observations(self) -> TensorDict:
        quat, lin, ang, grav = self._base_state()
        dq = self.qpos[:, self.leg_q] - self.default_leg
        dqd = self.qvel[:, self.leg_v]
        scan = self.height_scan()
        cmd = self.commands * torch.tensor([2.0, 2.0, 0.25], device=self.device)
        parts = [ang * 0.25, grav, cmd, dq, dqd * 0.05, self.actions, scan]
        noise = [0.2 * 0.25, 0.05, 0.0, 0.01, 1.5 * 0.05, 0.0, 0.05]
        if self.cfg.lin_vel_obs:
            parts, noise = [lin * 2.0] + parts, [0.1 * 2.0] + noise
            privileged = torch.cat(parts + [self.foot_contact.float()], -1)
        else:
            privileged = torch.cat(parts + [lin * 2.0, self.foot_contact.float()], -1)
        if self.cfg.obs_noise:
            parts = [p + nz * (2 * torch.rand_like(p) - 1) if nz else p for p, nz in zip(parts, noise)]
        policy = torch.cat(parts, -1)
        return TensorDict({"policy": policy, "critic": privileged}, batch_size=[self.num_envs])

    def get_observations(self) -> TensorDict:
        return self.obs

    # ------------------------------------------------------------------ 보상
    def _rewards(self, quat, lin, ang) -> dict[str, torch.Tensor]:
        cmd = self.commands
        active = (cmd[:, :2].norm(dim=1) + cmd[:, 2].abs()) > 0.05
        dq = self.qpos[:, self.leg_q]
        # 발: 지면에서의 높이와 수평 속도
        foot = self.geom_xpos[:, self.feet]
        fresh = (self.episode_length_buf <= 1)[:, None]                      # 막 다시 시작한 로봇은 속도를 모른다
        speed = torch.where(fresh, torch.zeros_like(foot[..., 0]),
                            (foot[..., :2] - self.last_foot_pos[..., :2]).norm(dim=-1) / CONTROL_DT)
        self.last_foot_pos = foot.clone()
        height = foot[..., 2] - self.foot_radius - self._terrain_height(foot[..., :2])
        target = self.cfg.foot_height
        contact = self.foot_contact
        first = contact & ~self.last_contact
        self.peak = torch.where(contact, self.peak, torch.maximum(self.peak, height))
        swing = (((self.peak / target - 1.0) ** 2) * first).sum(1)
        self.peak = torch.where(first, torch.zeros_like(self.peak), self.peak)
        self.last_contact = contact.clone()
        self.air_time += CONTROL_DT
        air = ((self.air_time - 0.4) * first).sum(1)
        self.air_time *= ~contact
        dqd = self.qvel[:, self.leg_v]
        cmd_speed = cmd[:, :2].norm(dim=1)
        moving = cmd_speed > 0.1
        along = (lin[:, :2] * cmd[:, :2]).sum(1) / cmd_speed.clamp(min=1e-6)       # 명령한 방향으로 내고 있는 속도
        part = self.part[None]
        # 몸이 지형 기울기에 나란한가
        tilt = quat_rotate_inverse(quat, self.terrain_normal)
        std = torch.where(active[:, None], self.pose_std_walk[None], self.pose_std_stand[None])
        r = dict(
            track_lin_vel=torch.exp(-(((cmd[:, :2] - lin[:, :2]) ** 2).sum(1) + lin[:, 2] ** 2) / 0.25),
            track_ang_vel=torch.exp(-((cmd[:, 2] - ang[:, 2]) ** 2 + (ang[:, :2] ** 2).sum(1)) / 0.5),
            upright=torch.exp(-(tilt[:, :2] ** 2).sum(1) / 0.2),
            pose=torch.exp(-(((dq - self.default_leg) / std) ** 2).mean(1)),
            dof_pos_limits=((self.soft_lo - dq).clamp(min=0) + (dq - self.soft_hi).clamp(min=0)).sum(1),
            action_rate=((self.actions - self.last_actions) ** 2).sum(1),
            foot_clearance=((height - target).abs() * speed).sum(1) * active,
            foot_swing=swing * active,
            foot_slip=((speed ** 2) * contact).sum(1) * active,
            body_contact=(self.touch & (part >= 4)).any(1).float(),     # 몸통, 머리, 물대포
            calf_contact=(self.touch & (part == 2)).any(1).float(),
            # 아래는 "legged" 묶음에서 쓰는 항목
            track_lin_xy=torch.exp(-((cmd[:, :2] - lin[:, :2]) ** 2).sum(1) / 0.25),
            track_yaw=torch.exp(-(cmd[:, 2] - ang[:, 2]) ** 2 / 0.25),
            lin_vel_z=lin[:, 2] ** 2,
            ang_vel_xy=(ang[:, :2] ** 2).sum(1),
            torques=(self.act_force_all[:, self.leg_act] ** 2).sum(1),
            dof_acc=(((dqd - self.last_dof_vel) / CONTROL_DT) ** 2).sum(1),
            feet_air_time=air * moving,
            thigh_contact=(self.touch & (part == 3)).sum(1).float(),
            head_contact=(self.touch & (part == 5)).sum(1).float(),
            stand_still=(dq - self.default_leg).abs().sum(1) * (~moving) * (cmd[:, 2].abs() < 0.1),
            # 명령한 속도의 몇 할을 내고 있는가 (0~1). 속도 오차 보상(track_lin_xy)은 오차의 크기만 보므로 느린 명령일수록
            # 서 있어도 점수가 거의 같다 (0.3 m/s 명령에 서 있으면 70%). 그래서 가파른 계단에서는 느린 명령을 받으면
            # 첫 단 앞에서 서 버리는 쪽으로 배웠다. 이 항은 명령의 크기와 상관없이 서 있으면 0, 다 내면 1 이다.
            progress=(along / cmd_speed.clamp(min=0.1)).clamp(0.0, 1.0) * moving,
        )
        self.last_dof_vel = dqd.clone()
        return {k: r[k] for k in self.cfg.rewards}

    # ------------------------------------------------------------------ 한 걸음
    def step(self, actions: torch.Tensor):
        self.last_actions.copy_(self.actions)
        self.actions = actions.clamp(-10, 10)
        self.ctrl[:, self.leg_act] = self.default_leg + ACTION_SCALE * self.actions
        yaw = yaw_of(self.qpos[:, 3:7])
        c, s = torch.cos(yaw), torch.sin(yaw)
        vx, vy = self.commands[:, 0], self.commands[:, 1]
        self.cmd_disp += torch.stack([c * vx - s * vy, s * vx + c * vy], -1) * CONTROL_DT
        wp.capture_launch(self._graph)
        self.episode_length_buf += 1
        self.global_step += 1
        # 보상에 들어가지 않는 건강 지표: 버퍼 넘침, 토크가 한도에 닿은 비율, 행동이 잘린 비율
        h = self.health
        h["buffer_overflow"] |= (self.overflow & self._buffer_bits) != 0
        h["torque_saturation"] += (self.act_force_all[:, self.leg_act].abs() >= 0.999 * self.force_limit).float().mean()
        h["action_clip"] += (actions.abs() > 10).float().mean()
        h["steps"] += 1

        self._compute_contacts()
        self._update_scan()
        quat, lin, ang, grav = self._base_state()
        terms = self._rewards(quat, lin, ang)

        # 물리가 튄 로봇 (아주 드물다): 그 걸음의 보상은 버리고 넘어진 것으로 친다
        bad = torch.isnan(self.qpos).any(1) | torch.isnan(self.qvel).any(1) | (self.qvel.abs().amax(1) > 100)
        if self.cfg.fall_on == "thigh":
            fell = (self.touch & (self.part[None] == 3)).any(1) | (grav[:, 2] > -0.1) | bad
        else:
            fell = (self.touch & (self.part[None] == 4)).any(1) | (grav[:, 2] > -0.3) | bad
        # 지도 밖으로 걸어 나가 떨어진 로봇: 벌점 없이 끝낸다
        off_map = ~fell & (self.qpos[:, 2] < self._terrain_height(self.qpos[:, :2]) - 0.3)
        timeout = (self.episode_length_buf >= self.max_episode_length) | off_map

        reward = torch.zeros(self.num_envs, device=self.device)
        for k, v in terms.items():
            v = torch.where(bad, torch.zeros_like(v), torch.nan_to_num(v)) * self.cfg.rewards[k] * CONTROL_DT
            reward += v
            self.ep_sums[k] += v
        # 벌점이 보상보다 커도 0 아래로는 내려가지 않게 한다. 음수가 되면 일찍 넘어지는 쪽이 이득이 되어 버린다
        reward = reward.clamp(min=0.0)

        # 명령 바꾸기, 밀기
        self.cmd_left -= CONTROL_DT
        self._resample_commands(self.cmd_left <= 0)
        if self.global_step % int(self.cfg.push_s / CONTROL_DT) == 0:
            self.qvel[:, 0:2] += torch.empty(self.num_envs, 2, device=self.device).uniform_(-1, 1) * self.cfg.push_vel

        self._heading_command()
        done = fell | timeout
        extras = {"time_outs": timeout & ~fell, "log": {}}
        if done.any():
            for k, v in self.ep_sums.items():
                extras["log"][f"Episode_Reward/{k}"] = (v[done].mean() / self.cfg.episode_s).item()
                v[done] = 0
            extras["log"]["Curriculum/terrain_level"] = self.level.float().mean().item()
            extras["log"]["Curriculum/stairs_level"] = self.level[self.is_stairs[self.column]].float().mean().item()
            extras["log"]["Curriculum/stairs_up_level"] = self.level[self.is_up[self.column]].float().mean().item()
            extras["log"]["Episode/fell"] = fell[done].float().mean().item()
            extras["log"]["Episode/sim_blowup"] = bad.float().mean().item()
            h = self.health
            extras["log"]["Sim/buffer_overflow"] = h["buffer_overflow"].float().mean().item()
            extras["log"]["Sim/torque_saturation"] = (h["torque_saturation"] / h["steps"]).item()
            extras["log"]["Sim/action_clip"] = (h["action_clip"] / h["steps"]).item()
            h["buffer_overflow"][:] = False
            h["torque_saturation"].zero_()
            h["action_clip"].zero_()
            h["steps"] = 0
            self._reset_envs(done)
        self.obs = self._observations()
        return self.obs, reward, done.long(), extras

    # ------------------------------------------------------------------ 난이도 상태 저장 (학습을 이어 갈 때)
    def save_levels(self, path) -> None:
        torch.save({"level": self.level.cpu(), "column": self.column.cpu()}, path)

    def load_levels(self, path) -> None:
        state = torch.load(path, map_location=self.device)
        if state["level"].shape == self.level.shape:
            self.level, self.column = state["level"].to(self.device), state["column"].to(self.device)

    def reset(self):
        return self.obs, {}

    def close(self):
        pass
