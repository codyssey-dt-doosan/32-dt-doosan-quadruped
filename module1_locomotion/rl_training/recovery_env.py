"""관절 기립 학습 환경(로드맵 5). Go2BoxEnv(같은 PD·지연·DR·관측 45 + privileged 5)를 그대로 쓰고
초기 상태·종료·보상만 바꾼다: env별 난이도 커리큘럼의 포즈 풀에서 시작, 6 s 동안 조기 종료 없이 뒤집기 → 일어서기 → Q_NOM 정지.

레벨: 0 넓게 웅크림(발 딛고 tilt < 25°) · 1 엎드림·걸침(< 60°) · 2 옆 누움(60~120°) · 3 뒤집힘(> 135°).
에피소드 끝에 서 있으면 승급, 아니면 강등. 최고 레벨 성공은 무작위 레벨(앞 단계를 잊지 않게). 좌우는 ±roll 50:50."""
import math

import torch

import genesis as gs
from genesis.utils.geom import inv_quat, transform_by_quat

from go2_box_env import Go2BoxEnv

MAX_ROUNDS = 20
# 버킷(안착 후 기울기 [deg]): 0 엎드림·걸침 < 60, 1 옆 누움 60~120, 2 뒤집힘 > 135 → 레벨 1·2·3. 덜 찬 버킷은 이 roll 대역을 집중 샘플링
BUCKET_ROLL = {0: (40.0, 60.0), 1: (60.0, 120.0), 2: (135.0, 180.0)}
LIE_Z = 0.06  # 몸통(두께 0.12)이 바닥에 누운 원점 높이
HIP_OUT = (1.0, -1.0, 1.0, -1.0)  # FL·FR·RL·RR hip 바깥 벌림 부호(왼쪽 +)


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


def height_linear(z, tilt, z_stand=0.335, gate_deg=75.0):
    """바닥(LIE_Z)부터 선 높이까지 선형 0~1, 뒤집힌 쪽(tilt ≥ gate)은 0 — 누운 자리에서도 기울기가 살아 있다."""
    return torch.clamp((z - LIE_Z) / (z_stand - LIE_Z), 0.0, 1.0) * (tilt < gate_deg)


def next_level(level, success, max_level: int):
    """성공 +1·실패 −1(0 아래 없음). 최고 레벨에서 성공하면 무작위 레벨."""
    up = torch.clamp(level + 1, max=max_level)
    top = success & (level >= max_level)
    rand = torch.randint(0, max_level + 1, level.shape, device=level.device)
    return torch.where(top, rand, torch.where(success, up, torch.clamp(level - 1, min=0)))


def roll_pitch_quat(roll, pitch):
    """Ry(pitch)·Rx(roll) 쿼터니언 (n, 4) wxyz(Genesis)."""
    cr, sr, cp, sp = torch.cos(roll / 2), torch.sin(roll / 2), torch.cos(pitch / 2), torch.sin(pitch / 2)
    return torch.stack((cp * cr, cp * sr, sp * cr, -sp * sr), dim=1)


class RecoveryEnv(Go2BoxEnv):
    def __init__(self, num_envs, env_cfg, obs_cfg, reward_cfg, command_cfg, show_viewer=False):
        self.pose_bank = None  # Go2BoxEnv.__init__ 끝의 reset()은 풀이 없으니 기본 리셋으로
        super().__init__(num_envs, env_cfg, obs_cfg, reward_cfg, command_cfg, show_viewer)
        self.rc = env_cfg["recovery"]
        self.level = torch.zeros(num_envs, dtype=gs.tc_int, device=gs.device)
        self.prev_upright = upright_reward(self.projected_gravity[:, 2]).clone()
        self.prev_tilt = tilt_of(self.projected_gravity).clone()
        if self.rc["bank_per_bucket"] > 0:  # 0이면 풀 없이(export·eval처럼)
            self.pose_bank = self.build_pose_bank(self.rc["bank_per_bucket"])
            self.reset()

    # ---- 포즈 풀 ----
    def _settle(self, roll_deg, hold_q=None, z0=0.5):
        """roll (n,) [deg]로 z0에 놓고 settle_s 안착 → (pos, quat, dof_pos, tilt, 정상 env).
        hold_q 없음: kp 0·kd settle_kd 감쇠(Gazebo fallen과 같은 조건). hold_q 있음: 그 관절각을 기립 게인으로 잡은 채(웅크림)."""
        n, rc = self.num_envs, self.rc
        roll_deg = torch.as_tensor(roll_deg, dtype=gs.tc_float, device=gs.device)  # 호출자 장치(CPU 등)와 무관하게
        pitch_max = rc["pitch_max_deg"] if hold_q is None else 5.0
        pitch = math.radians(pitch_max) * (2 * torch.rand(n, device=gs.device) - 1)
        quat = roll_pitch_quat(torch.deg2rad(roll_deg), pitch)
        pos = torch.tensor([0.0, 0.0, z0], device=gs.device).repeat(n, 1)
        dof = self._sample_dofs(n) if hold_q is None else hold_q
        kp = 0.0 if hold_q is None else self.env_cfg["kp"]
        kd = rc["settle_kd"] if hold_q is None else self.env_cfg["kd"]
        self.robot.set_pos(pos, zero_velocity=True)
        self.robot.set_quat(quat, zero_velocity=True)
        self.robot.set_dofs_position(dof, self.motors_dof_idx, zero_velocity=True)
        self.robot.set_dofs_kp(torch.full((n, self.num_actions), kp, device=gs.device), self.motors_dof_idx)
        self.robot.set_dofs_kv(torch.full((n, self.num_actions), kd, device=gs.device), self.motors_dof_idx)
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

    def _crouch_dofs(self, n):
        """Lv 0 웅크림: 절반은 와이드 푸시업(hip 바깥 0.7~0.9, thigh 0.6~1.0, calf −1.57~−1.45), 절반은 Q_NOM 근처 낮은 자세."""
        u = lambda lo, hi: lo + (hi - lo) * torch.rand((n, 4), device=gs.device)  # noqa: E731
        out = torch.tensor(HIP_OUT, device=gs.device)
        wide = torch.stack((out * u(0.7, 0.9), u(0.6, 1.0), u(-1.57, -1.45)), dim=2)
        q_nom = self.default_dof_pos.view(4, 3)
        low = torch.stack((u(-0.1, 0.1), q_nom[:, 1] + u(0.1, 0.5), u(-1.57, -1.35)), dim=2)
        q = torch.where((torch.arange(n, device=gs.device) % 2 == 0)[:, None, None], wide, low).reshape(n, 12)
        return torch.clamp(q, self.dof_lower, self.dof_upper)

    def build_pose_bank(self, n_per_bucket):
        """레벨별 포즈 풀 {lv: {base_pos, base_quat, dof_pos}}. Lv 1~3은 감쇠 안착 뒤 기울기 버킷으로 고르게(덜 찬 버킷 집중 샘플링),
        Lv 0은 웅크림 관절을 잡은 채 바로 세워 안착(tilt < 25°). 모자라면 복제(경고), 10% 미만이면 RuntimeError."""
        rc, n = self.rc, self.num_envs
        got = {lv: [] for lv in range(4)}
        for r in range(MAX_ROUNDS):
            short = [b for b in BUCKET_ROLL if len(got[b + 1]) < n_per_bucket]
            if not short:
                break
            if r == 0:
                lo, hi = torch.full((n,), rc["roll_min_deg"]), torch.full((n,), rc["roll_max_deg"])
            else:  # env를 덜 찬 버킷 대역에 고르게
                bands = torch.tensor([BUCKET_ROLL[short[i % len(short)]] for i in range(n)])
                lo, hi = bands[:, 0].clamp(rc["roll_min_deg"], rc["roll_max_deg"]), bands[:, 1].clamp(rc["roll_min_deg"], rc["roll_max_deg"])
            sign = torch.where(torch.rand(n) < 0.5, -1.0, 1.0)
            pos, quat, dof, tilt, ok = self._settle((sign * (lo + (hi - lo) * torch.rand(n))).to(gs.device))
            for i in range(n):
                b = bucket_of(float(tilt[i]))
                if ok[i] and b is not None and len(got[b + 1]) < n_per_bucket:
                    got[b + 1].append((pos[i].clone(), quat[i].clone(), dof[i].clone()))
        for _ in range(MAX_ROUNDS):
            if len(got[0]) >= n_per_bucket:
                break
            roll = 10.0 * (2 * torch.rand(n, device=gs.device) - 1)
            pos, quat, dof, tilt, ok = self._settle(roll, hold_q=self._crouch_dofs(n), z0=0.3)
            for i in range(n):
                if ok[i] and float(tilt[i]) < 25.0 and len(got[0]) < n_per_bucket:
                    got[0].append((pos[i].clone(), quat[i].clone(), dof[i].clone()))
        self.bank_counts = {lv: len(v) for lv, v in got.items()}
        for lv, v in got.items():
            if len(v) < max(1, math.ceil(0.1 * n_per_bucket)):
                raise RuntimeError(f"포즈 풀 레벨 {lv}: {len(v)}/{n_per_bucket} — 안착 조건 확인 필요")
            if len(v) < n_per_bucket:
                print(f"[RecoveryEnv] 경고: 레벨 {lv} {len(v)}/{n_per_bucket}, 복제로 채움")
                v += [v[i % len(v)] for i in range(n_per_bucket - len(v))]
        print(f"[RecoveryEnv] 포즈 풀 레벨 {self.bank_counts}")
        self._randomize(None)  # 안착용 게인을 DR 게인으로 되돌린다
        keys = ("base_pos", "base_quat", "dof_pos")
        return {lv: {k: torch.stack([s[j] for s in v]) for j, k in enumerate(keys)} for lv, v in got.items()}

    def _standing(self):
        """Gazebo recovered와 같은 조건(순간값): 기울기 < 20°, max|q − q_nom| ≤ pose_tol, z > 0.28."""
        err = (self.dof_pos - self.default_dof_pos).abs().max(dim=1).values
        return (self._tilt() < 20.0) & (err <= self.rc["pose_tol"]) & (self.base_pos[:, 2] > 0.28)

    def _reset_idx(self, envs_idx=None):
        if self.pose_bank is not None and envs_idx is not None:  # 에피소드 끝 상태로 승급·강등(시뮬 오류 env는 실패)
            ok = self._standing() & ~self.scene.get_error_envs_mask()
            self.level = torch.where(envs_idx, next_level(self.level, ok, self.rc["max_level"]), self.level)
        super()._reset_idx(envs_idx)
        if self.pose_bank is None:
            return
        idx = torch.arange(self.num_envs, device=gs.device) if envs_idx is None else envs_idx.nonzero()[:, 0]
        for lv in range(4):
            sel = idx[self.level[idx] == lv]
            if len(sel) == 0:
                continue
            bank = self.pose_bank[lv]
            j = torch.randint(len(bank["base_pos"]), (len(sel),), device=gs.device)
            self._place(sel, bank["base_pos"][j], bank["base_quat"][j], bank["dof_pos"][j])
        self.prev_upright[idx] = upright_reward(self.projected_gravity[idx, 2])
        self.prev_tilt[idx] = tilt_of(self.projected_gravity[idx])
        self.extras["episode"]["level_mean"] = self.level.to(gs.tc_float).mean()
        self.extras["episode"]["level3_frac"] = (self.level == self.rc["max_level"]).to(gs.tc_float).mean()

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
        return height_linear(self.base_pos[:, 2], self._tilt(), self.env_cfg["base_init_pos"][2], self.reward_cfg["height_gate_deg"])

    def _reward_feet(self):  # 발 구 접지 비율(바로 누운 쪽에서만)
        touch = (self._feet_height() < self.env_cfg["foot_r"] + 0.005).to(gs.tc_float).mean(dim=1)
        return touch * (self._tilt() < self.reward_cfg["feet_gate_deg"])

    def _reward_roll_progress(self):
        """뒤집힌 구간(직전 기울기 > roll_gate)에서 upright 개선 속도 [1/s] — 180° 정지 사점을 깨게. 직전 값을 여기서 갱신한다."""
        up, tilt = upright_reward(self.projected_gravity[:, 2]), self._tilt()
        r = (up - self.prev_upright) / self.dt * (self.prev_tilt > self.reward_cfg["roll_gate_deg"])
        self.prev_upright, self.prev_tilt = up.clone(), tilt.clone()
        return r

    def _reward_nominal(self):
        return torch.exp(-torch.sum(torch.square(self.dof_pos - self.default_dof_pos), dim=1) / 0.25) * self._nominal_gate()

    def _reward_still(self):
        v2 = torch.sum(torch.square(self.base_lin_vel), dim=1) + torch.sum(torch.square(self.base_ang_vel), dim=1)
        return torch.exp(-v2) * self._nominal_gate()

    def _reward_dof_vel(self):
        return torch.sum(torch.square(self.dof_vel), dim=1)

    def _reward_dof_acc(self):
        return torch.sum(torch.square((self.dof_vel - self.last_dof_vel) / self.dt), dim=1)
