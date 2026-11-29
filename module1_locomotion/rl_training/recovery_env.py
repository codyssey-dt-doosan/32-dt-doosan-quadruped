"""관절 기립 학습 환경(로드맵 5). Go2BoxEnv(같은 PD·지연·DR·관측 45 + privileged 5)를 그대로 쓰고
초기 상태·종료·보상만 바꾼다: 감쇠 안착시킨 넘어진 포즈 풀에서 시작, 6 s 동안 조기 종료 없이 뒤집기 → 일어서기 → Q_NOM 정지."""
import math

import torch

import genesis as gs
from genesis.utils.geom import inv_quat, transform_by_quat

from go2_box_env import Go2BoxEnv

MAX_ROUNDS = 20
# 버킷(안착 후 기울기 [deg]): 0 엎드림·걸침 < 60, 1 옆 누움 60~120, 2 뒤집힘 > 135. 덜 찬 버킷은 이 roll 대역을 집중 샘플링
BUCKET_ROLL = {0: (40.0, 60.0), 1: (60.0, 120.0), 2: (135.0, 180.0)}


def bucket_of(tilt_deg: float):
    if tilt_deg < 60.0:
        return 0
    if tilt_deg <= 120.0:
        return 1
    return 2 if tilt_deg > 135.0 else None


def tilt_of(grav):
    """투영 중력 (n, 3) → 기울기 [deg] (n,) = acos(−g_z) — Gazebo fall_recovery·보행 노드와 같은 식."""
    return torch.rad2deg(torch.acos(torch.clamp(-grav[:, 2], -1.0, 1.0)))


def upright_reward(grav_z):
    """1 − θ/π: 뒤집힌 쪽(135° → 0.25)에서도 신호가 남는다."""
    return 1.0 - torch.acos(torch.clamp(-grav_z, -1.0, 1.0)) / math.pi


def roll_pitch_quat(roll, pitch):
    """Ry(pitch)·Rx(roll) 쿼터니언 (n, 4) wxyz(Genesis)."""
    cr, sr, cp, sp = torch.cos(roll / 2), torch.sin(roll / 2), torch.cos(pitch / 2), torch.sin(pitch / 2)
    return torch.stack((cp * cr, cp * sr, sp * cr, -sp * sr), dim=1)


class RecoveryEnv(Go2BoxEnv):
    def __init__(self, num_envs, env_cfg, obs_cfg, reward_cfg, command_cfg, show_viewer=False):
        self.pose_bank = None  # Go2BoxEnv.__init__ 끝의 reset()은 풀이 없으니 기본 리셋으로
        super().__init__(num_envs, env_cfg, obs_cfg, reward_cfg, command_cfg, show_viewer)
        self.rc = env_cfg["recovery"]
        if self.rc["bank_per_bucket"] > 0:  # 0이면 풀 없이(export처럼 가중치만 쓸 때)
            self.pose_bank = self.build_pose_bank(self.rc["bank_per_bucket"])
            self.reset()

    # ---- 포즈 풀 ----
    def _settle(self, roll_deg):
        """roll (n,) [deg]로 z 0.5에 놓고 kp 0·kd settle_kd 감쇠로 settle_s 안착 → (pos, quat, dof_pos, tilt, 정상 env)."""
        n, rc = self.num_envs, self.rc
        roll_deg = torch.as_tensor(roll_deg, dtype=gs.tc_float, device=gs.device)  # 호출자 장치(CPU 등)와 무관하게
        pitch = math.radians(rc["pitch_max_deg"]) * (2 * torch.rand(n, device=gs.device) - 1)
        quat = roll_pitch_quat(torch.deg2rad(roll_deg), pitch)
        pos = torch.tensor([0.0, 0.0, 0.5], device=gs.device).repeat(n, 1)
        dof = self._sample_dofs(n)
        self.robot.set_pos(pos, zero_velocity=True)
        self.robot.set_quat(quat, zero_velocity=True)
        self.robot.set_dofs_position(dof, self.motors_dof_idx, zero_velocity=True)
        self.robot.set_dofs_kp(torch.zeros((n, self.num_actions), device=gs.device), self.motors_dof_idx)
        self.robot.set_dofs_kv(torch.full((n, self.num_actions), rc["settle_kd"], device=gs.device), self.motors_dof_idx)
        self.robot.control_dofs_position(dof, self.motors_dof_idx)
        for _ in range(round(rc["settle_s"] / self.env_cfg["sim_dt"])):
            self.scene.step()
        q = self.robot.get_quat()
        grav = transform_by_quat(self.global_gravity.expand(n, 3), inv_quat(q))
        ok = ~self.scene.get_error_envs_mask()
        return self.robot.get_pos(), q, self.robot.get_dofs_position(self.motors_dof_idx), tilt_of(grav), ok

    def _sample_dofs(self, n):
        """안착 시작 관절: Q_NOM ± joint_spread 균등을 관절 한계로 자른다(한계 안 균등이면 다리가 등 위로 접힌 자세가 대부분)."""
        s = self.rc["joint_spread"]
        q = self.default_dof_pos + s * (2 * torch.rand((n, self.num_actions), device=gs.device) - 1)
        return torch.clamp(q, self.dof_lower, self.dof_upper)

    def build_pose_bank(self, n_per_bucket):
        """안착 후 기울기로 버킷을 고르게 채운 넘어진 포즈 풀. 덜 찬 버킷은 그 roll 대역을 집중 샘플링, 모자라면 복제(경고)."""
        rc, n = self.rc, self.num_envs
        got = {b: [] for b in BUCKET_ROLL}
        for r in range(MAX_ROUNDS):
            short = [b for b in BUCKET_ROLL if len(got[b]) < n_per_bucket]
            if not short:
                break
            if r == 0:
                lo, hi = torch.full((n,), rc["roll_min_deg"]), torch.full((n,), rc["roll_max_deg"])
            else:  # env를 덜 찬 버킷 대역에 고르게
                bands = torch.tensor([BUCKET_ROLL[short[i % len(short)]] for i in range(n)])
                lo, hi = bands[:, 0].clamp(rc["roll_min_deg"], rc["roll_max_deg"]), bands[:, 1].clamp(rc["roll_min_deg"], rc["roll_max_deg"])
            sign = torch.where(torch.rand(n) < 0.5, -1.0, 1.0)
            roll = (sign * (lo + (hi - lo) * torch.rand(n))).to(gs.device)
            pos, quat, dof, tilt, ok = self._settle(roll)
            for i in range(n):
                b = bucket_of(float(tilt[i]))
                if ok[i] and b is not None and len(got[b]) < n_per_bucket:
                    got[b].append((pos[i].clone(), quat[i].clone(), dof[i].clone()))
        self.bank_counts = {b: len(v) for b, v in got.items()}
        for b, v in got.items():
            if len(v) < max(1, math.ceil(0.1 * n_per_bucket)):
                raise RuntimeError(f"포즈 풀 버킷 {b}: {len(v)}/{n_per_bucket} — 안착 조건 확인 필요")
            if len(v) < n_per_bucket:
                print(f"[RecoveryEnv] 경고: 버킷 {b} {len(v)}/{n_per_bucket}, 복제로 채움")
                v += [v[i % len(v)] for i in range(n_per_bucket - len(v))]
        print(f"[RecoveryEnv] 포즈 풀 버킷 {self.bank_counts}")
        self._randomize(None)  # 안착용 kp 0·kd를 DR 게인으로 되돌린다
        rows = [s for v in got.values() for s in v]
        return {k: torch.stack([s[j] for s in rows]) for j, k in enumerate(("base_pos", "base_quat", "dof_pos"))}

    def _reset_idx(self, envs_idx=None):
        super()._reset_idx(envs_idx)
        if self.pose_bank is None:
            return
        idx = torch.arange(self.num_envs, device=gs.device) if envs_idx is None else envs_idx.nonzero()[:, 0]
        if len(idx) == 0:
            return
        j = torch.randint(len(self.pose_bank["base_pos"]), (len(idx),), device=gs.device)
        self._place(idx, *(self.pose_bank[k][j] for k in ("base_pos", "base_quat", "dof_pos")))

    def _place(self, idx, pos, quat, dof):
        """env idx에 포즈를 놓고(속도 0) 상태 버퍼를 맞춘다. 관측은 호출자가 _update_observation으로."""
        self.robot.set_pos(pos, envs_idx=idx, zero_velocity=True)
        self.robot.set_quat(quat, envs_idx=idx, zero_velocity=True)
        self.robot.set_dofs_position(dof, self.motors_dof_idx, envs_idx=idx, zero_velocity=True)
        self.base_pos[idx], self.base_quat[idx], self.dof_pos[idx] = pos, quat, dof
        self.projected_gravity[idx] = transform_by_quat(self.global_gravity.expand(len(idx), 3), inv_quat(quat))

    # ---- 보상(단계별 게이트) ----
    def _tilt(self):
        return tilt_of(self.projected_gravity)

    def _nominal_gate(self):
        return (self._tilt() < self.reward_cfg["nominal_gate_deg"]) & (self.base_pos[:, 2] > self.reward_cfg["nominal_gate_z"])

    def _reward_upright(self):
        return upright_reward(self.projected_gravity[:, 2])

    def _reward_height(self):  # 바로 누운 뒤에만(뒤집힌 채 튀어 오르는 꼼수 차단)
        h = torch.exp(-torch.square(self.base_pos[:, 2] - self.reward_cfg["height_target"]) / self.reward_cfg["height_sigma2"])
        return h * (self._tilt() < self.reward_cfg["height_gate_deg"])

    def _reward_nominal(self):
        return torch.exp(-torch.sum(torch.square(self.dof_pos - self.default_dof_pos), dim=1) / 0.25) * self._nominal_gate()

    def _reward_still(self):
        v2 = torch.sum(torch.square(self.base_lin_vel), dim=1) + torch.sum(torch.square(self.base_ang_vel), dim=1)
        return torch.exp(-v2) * self._nominal_gate()

    def _reward_dof_vel(self):
        return torch.sum(torch.square(self.dof_vel), dim=1)

    def _reward_dof_acc(self):
        return torch.sum(torch.square((self.dof_vel - self.last_dof_vel) / self.dt), dim=1)
