"""mode:=joint 관절 기립 부품(numpy만, ROS 없음): 기립 정책 실행, 감쇠 명령, 보행 노드로 넘기는 핸드오버.
관측·행동 식과 서보 명령 형식은 mpc_controller(rl_obs·joint_servo)를 그대로 쓴다."""
import numpy as np

from mpc_controller import rl_policy, sim2sim
from mpc_controller.joint_servo import pack_cmd
from mpc_controller.rl_obs import Q_NOM12, action_to_q, build_obs

KD_DAMP = 2.0
GAIN_KEYS = ("kp", "kd", "action_scale")  # 기립 정책만 다르게 학습할 수 있는 계약 키(보행 sim2sim.json은 그대로)


def load_recovery(path, installed_cfg: dict):
    """(정책, 정책에 박힌 sim2sim 사본). kp·kd·action_scale 밖의 배포 계약이 설치 JSON과 다르면 ValueError."""
    policy, cfg = rl_policy.load(path)
    contract, _ = sim2sim.split_diff(cfg, installed_cfg)
    bad = [k for k in contract if k not in GAIN_KEYS]
    if bad:
        raise ValueError(f"기립 정책의 배포 계약이 설치 sim2sim.json과 다름: {', '.join(bad)} — {path}")
    return policy, cfg


def damp_cmd(now: float) -> list:
    """순수 감쇠(kp 0): 걸친 로봇이 다리 힘을 빼고 눕는다."""
    return pack_cmd(now, Q_NOM12, 0.0, KD_DAMP, 0.0)


class RecoveryRunner:
    """IMU 틱마다 step. 첫 호출과 그 뒤 imu_hz/policy_hz번째마다 추론, 사이엔 직전 명령. 명령은 (0, 0)."""

    def __init__(self, policy, cfg: dict) -> None:
        self.policy, self.cfg = policy, cfg
        self.every = cfg["imu_hz"] // cfg["policy_hz"]
        self.reset()

    def reset(self) -> None:
        self.k = 0
        self.last_action = np.zeros(len(self.cfg["joint_names"]))
        self.out = None

    def step(self, w_B, grav, q, qd):
        if not all(np.isfinite(np.asarray(x, float)).all() for x in (w_B, grav, q, qd)):
            return None
        infer = self.k % self.every == 0 or self.out is None
        self.k += 1
        if not infer:
            return self.out
        a = self.policy.act(build_obs(self.cfg, w_B, grav, (0.0, 0.0), q, qd, self.last_action))
        if not np.isfinite(a).all():
            return None
        c = self.cfg["clip_actions"]
        self.last_action = np.clip(a, -c, c)  # rl_node._control과 같은 식
        self.out = (action_to_q(self.cfg, a), float(self.cfg["kp"]), float(self.cfg["kd"]))
        return self.out


def is_walker_cmd(data, own_kp: float) -> bool:
    """/walk/joint_cmd가 보행 노드 것인가 — 타임스탬프는 같은 sim 시각이라 겹칠 수 있어 kp[0]으로 가린다(감쇠 0, 기립 own_kp)."""
    kp0 = float(data[13])
    return abs(kp0) > 1e-9 and abs(kp0 - own_kp) > 1e-9


class Handover:
    """recovered 뒤 보행 노드의 첫 명령이 보일 때까지(상한 cap_s) 마지막 기립 명령을 이어 낸다 — servo stale 공백 방지."""

    def __init__(self, cap_s: float = 0.2) -> None:
        self.cap_s = cap_s
        self.t0 = None
        self._seen = False

    def start(self, t: float) -> None:
        self.t0, self._seen = t, False

    def seen(self) -> None:
        self._seen = True

    def active(self, t: float) -> bool:
        return self.t0 is not None and not self._seen and t - self.t0 <= self.cap_s
