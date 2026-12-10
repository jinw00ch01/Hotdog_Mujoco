"""Hotdog 보행 학습 환경: MuJoCo Warp 로 GPU 에서 수천 대를 한꺼번에 돌린다 (rsl_rl 의 VecEnv).

정책은 50 Hz 로 관절 목표 각도를 낸다 (기본 자세 + 0.25 x 행동). 목표 각도는 PD(kp 50, kd 0.5)로 토크가 된다.
명령은 몸 기준 (앞 속도, 옆 속도, 회전 속도) 이고 10초마다 바뀐다.

관측 (정책, 모두 로봇에 달린 센서로 얻을 수 있는 것)
  자이로 3, 중력 방향 3, 명령 3, 관절 각도 12, 관절 속도 12, 직전 행동 12, 발밑 높이 스캔 15 x 9 = 135
  높이 스캔은 몸 기준 앞 -0.6~0.8 m, 옆 -0.4~0.4 m 를 10 cm 간격으로 잰 지면 높이다 (건물에서는 광선으로 잰다).
가치 함수는 여기에 몸통 속도(3)와 발 접촉(4)을 더 본다.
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


@dataclass
class EnvConfig:
    num_envs: int = 4096
    episode_s: float = 20.0
    command_s: float = 10.0
    vx: tuple = (-0.8, 1.2)
    vy: tuple = (-0.5, 0.5)
    wz: tuple = (-1.0, 1.0)
    still_prob: float = 0.1             # 가만히 서 있으라는 명령의 비율
    heading_prob: float = 0.5           # 회전 명령 대신 목표 방향을 주는 비율 (곧게 걸어 난이도를 잴 수 있게)
    push_s: float = 8.0
    push_vel: float = 0.5
    friction: tuple = (0.4, 1.25)
    kp_scale: tuple = (0.85, 1.15)
    added_mass: tuple = (-1.0, 3.0)     # 몸통 질량 변화 (kg): 물탱크 물 양 같은 것
    obs_noise: bool = True
    max_init_level: int = 3
    sim_dt: float = tmodel.SIM_DT
    terrain: TerrainConfig = field(default_factory=TerrainConfig)
    rewards: dict = field(default_factory=lambda: dict(
        track_lin_vel=1.5, track_ang_vel=0.75, lin_vel_z=-2.0, ang_vel_xy=-0.05, orientation=0.0,
        torques=-2e-4, dof_acc=-2.5e-7, action_rate=-0.01, feet_air_time=0.25, collision=-1.0, head_contact=-1.0,
        dof_pos_limits=-2.0, stand_still=-0.5, termination=-1.0))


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
        self.qacc = t(self.d.qacc)
        self.con_geom, self.con_world = t(self.d.contact.geom), t(self.d.contact.worldid)
        self.con_dist, self.nacon = t(self.d.contact.dist), t(self.d.nacon)
        self.friction = t(self.m.geom_friction)
        self.gain, self.bias = t(self.m.actuator_gainprm), t(self.m.actuator_biasprm)
        self.mass = t(self.m.body_mass)
        self._mass0 = self.mass[:, tm.base_body].clone()
        self._reset_mask = wp.zeros(n, dtype=bool)
        self._reset_mask_t = t(self._reset_mask)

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
        self.ngeom = mjm.ngeom
        self.heights = torch.as_tensor(self.terrain.heights, device=dev)
        self.origins = torch.as_tensor(self.terrain.origins, device=dev, dtype=torch.float32)
        gx, gy = torch.meshgrid(SCAN_X, SCAN_Y, indexing="ij")
        self.scan_pts = torch.stack([gx.ravel(), gy.ravel()], -1).to(dev)          # (135, 2)
        self.num_scan = self.scan_pts.shape[0]

        # --- 상태 ---------------------------------------------------------------
        z = lambda *s, **kw: torch.zeros(*s, device=dev, **kw)
        self.actions, self.last_actions = z(n, 12), z(n, 12)
        self.last_dof_vel = z(n, 12)
        self.commands = z(n, 3)
        self.heading_mode = z(n, dtype=torch.bool)
        self.heading_target = z(n)
        self._fell = z(n, dtype=torch.bool)
        self.episode_length_buf = z(n, dtype=torch.long)
        self.air_time, self.last_contact = z(n, 4), z(n, 4, dtype=torch.bool)
        self.level = torch.randint(0, self.cfg.max_init_level + 1, (n,), device=dev)
        self.column = torch.randint(0, len(self.terrain.kinds), (n,), device=dev)
        self.is_stairs = torch.tensor([k.startswith("stairs") for k in self.terrain.kinds], device=dev)
        self.is_up = torch.tensor([k == "stairs_up" for k in self.terrain.kinds], device=dev)
        self.env_origin = z(n, 3)
        self.global_step = 0
        self.ep_sums: dict[str, torch.Tensor] = {k: z(n) for k in self.cfg.rewards}
        self.extras: dict = {}

        self._randomize_dynamics(torch.ones(n, dtype=torch.bool, device=dev))
        self._reset_envs(torch.ones(n, dtype=torch.bool, device=dev))
        self._capture()
        self._compute_contacts()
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
        cmd = torch.stack([u(c.vx), u(c.vy), u(c.wz)], -1)
        small = cmd[:, :2].norm(dim=1) < 0.15
        cmd[small, :2] = 0.0
        still = torch.rand(k, device=self.device) < c.still_prob
        cmd[still] = 0.0
        self.commands[mask] = cmd
        self.heading_mode[mask] = (torch.rand(k, device=self.device) < c.heading_prob) & ~still
        self.heading_target[mask] = u((-math.pi, math.pi))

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
        """멀리 걸어갔으면 어려운 칸으로. 넘어졌거나, 곧게 걸으라 했는데 명령의 절반도 못 갔으면 쉬운 칸으로."""
        if self.global_step == 0:
            return
        dist = (self.qpos[mask, :2] - self.env_origin[mask, :2]).norm(dim=1)
        need = self.commands[mask, :2].norm(dim=1) * self.cfg.episode_s * 0.5
        up = dist > self.terrain.cfg.tile / 2
        down = (self._fell[mask] | (self.heading_mode[mask] & (dist < need))) & ~up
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
        self.actions[idx] = 0
        self.last_actions[idx] = 0
        self.last_dof_vel[idx] = 0
        self.air_time[idx] = 0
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

    def height_scan(self) -> torch.Tensor:
        yaw = yaw_of(self.qpos[:, 3:7])
        c, s = torch.cos(yaw)[:, None], torch.sin(yaw)[:, None]
        px, py = self.scan_pts[:, 0][None], self.scan_pts[:, 1][None]
        xy = torch.stack([self.qpos[:, 0:1] + c * px - s * py, self.qpos[:, 1:2] + s * px + c * py], -1)
        h = self._terrain_height(xy)
        return (self.qpos[:, 2:3] - BASE_HEIGHT - h).clamp(-1.0, 1.0)

    def _observations(self) -> TensorDict:
        quat, lin, ang, grav = self._base_state()
        dq = self.qpos[:, self.leg_q] - self.default_leg
        dqd = self.qvel[:, self.leg_v]
        scan = self.height_scan()
        cmd = self.commands * torch.tensor([2.0, 2.0, 0.25], device=self.device)
        parts = [ang * 0.25, grav, cmd, dq, dqd * 0.05, self.actions, scan]
        privileged = torch.cat(parts + [lin * 2.0, self.foot_contact.float()], -1)
        if self.cfg.obs_noise:
            noise = [0.2 * 0.25, 0.05, 0.0, 0.01, 1.5 * 0.05, 0.0, 0.05]
            parts = [p + nz * (2 * torch.rand_like(p) - 1) if nz else p for p, nz in zip(parts, noise)]
        policy = torch.cat(parts, -1)
        return TensorDict({"policy": policy, "critic": privileged}, batch_size=[self.num_envs])

    def get_observations(self) -> TensorDict:
        return self.obs

    # ------------------------------------------------------------------ 보상
    def _rewards(self, lin, ang, grav, dqd) -> dict[str, torch.Tensor]:
        cmd = self.commands
        moving = cmd[:, :2].norm(dim=1) > 0.1
        torques = self.act_force[:, self.leg_act]
        dq = self.qpos[:, self.leg_q]
        first = self.foot_contact & ~self.last_contact
        r = dict(
            track_lin_vel=torch.exp(-((cmd[:, :2] - lin[:, :2]) ** 2).sum(1) / 0.25),
            track_ang_vel=torch.exp(-(cmd[:, 2] - ang[:, 2]) ** 2 / 0.25),
            lin_vel_z=lin[:, 2] ** 2,
            ang_vel_xy=(ang[:, :2] ** 2).sum(1),
            orientation=(grav[:, :2] ** 2).sum(1),
            torques=(torques ** 2).sum(1),
            dof_acc=(((dqd - self.last_dof_vel) / CONTROL_DT) ** 2).sum(1),
            action_rate=((self.actions - self.last_actions) ** 2).sum(1),
            feet_air_time=((self.air_time - 0.4) * first).sum(1) * moving,
            collision=(self.touch & (self.part[None] == 3)).sum(1).float(),   # 허벅지/엉덩이가 땅에 닿음
            head_contact=(self.touch & (self.part[None] == 5)).sum(1).float(),
            dof_pos_limits=((self.soft_lo - dq).clamp(min=0) + (dq - self.soft_hi).clamp(min=0)).sum(1),
            stand_still=(dq - self.default_leg).abs().sum(1) * (~moving) * (cmd[:, 2].abs() < 0.1),
        )
        return r

    # ------------------------------------------------------------------ 한 걸음
    def step(self, actions: torch.Tensor):
        self.last_actions.copy_(self.actions)
        self.actions = actions.clamp(-10, 10)
        self.last_dof_vel = self.qvel[:, self.leg_v].clone()
        self.ctrl[:, self.leg_act] = self.default_leg + ACTION_SCALE * self.actions
        wp.capture_launch(self._graph)
        self.episode_length_buf += 1
        self.global_step += 1

        self._compute_contacts()
        quat, lin, ang, grav = self._base_state()
        dqd = self.qvel[:, self.leg_v]
        self.air_time += CONTROL_DT
        terms = self._rewards(lin, ang, grav, dqd)
        self.air_time *= ~self.foot_contact
        self.last_contact = self.foot_contact.clone()

        # 물리가 튄 로봇 (아주 드물다): 그 걸음의 보상은 버리고 넘어진 것으로 친다
        bad = torch.isnan(self.qpos).any(1) | torch.isnan(self.qvel).any(1) | (self.qvel.abs().amax(1) > 100)
        fell = (self.touch & (self.part[None] == 4)).any(1) | (grav[:, 2] > -0.3) | bad
        # 지도 밖으로 걸어 나가 떨어진 로봇: 벌점 없이 끝낸다
        off_map = ~fell & (self.qpos[:, 2] < self._terrain_height(self.qpos[:, :2]) - 0.3)
        timeout = (self.episode_length_buf >= self.max_episode_length) | off_map
        terms["termination"] = (fell & ~timeout).float()

        reward = torch.zeros(self.num_envs, device=self.device)
        for k, v in terms.items():
            v = torch.nan_to_num(v) * self.cfg.rewards[k] * (CONTROL_DT if k != "termination" else 1.0)
            if k != "termination":
                v = torch.where(bad, torch.zeros_like(v), v)
            reward += v
            self.ep_sums[k] += v

        # 명령 바꾸기, 밀기
        every = int(self.cfg.command_s / CONTROL_DT)
        self._resample_commands((self.episode_length_buf % every) == 0)
        if self.global_step % int(self.cfg.push_s / CONTROL_DT) == 0:
            self.qvel[:, 0:2] += torch.empty(self.num_envs, 2, device=self.device).uniform_(-1, 1) * self.cfg.push_vel

        self._heading_command()
        done = fell | timeout
        self._fell = fell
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
            self._reset_envs(done)
        self.obs = self._observations()
        return self.obs, reward, done.long(), extras

    def reset(self):
        return self.obs, {}

    def close(self):
        pass
