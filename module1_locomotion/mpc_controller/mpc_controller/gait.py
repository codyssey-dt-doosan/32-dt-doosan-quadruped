"""trot·crawl 보행 스케줄·착지·스윙(C안 ④). 순수 함수 + 위상 상태 하나. 접촉은 스케줄로 판정(센서 없음).

ponytail: 조기 접지·헛디딤 감지 없음(Cheetah도 스케줄). 원심항 없음. 20° 경사 기준 못 맞추면 그때.
"""
import math

import numpy as np

from mpc_controller.gait_node import DIAGONAL_PHASE
from mpc_controller.legged_model import LEGS
from mpc_controller.srb_mpc import rotz

OFFSETS = np.array([DIAGONAL_PHASE[leg] for leg in LEGS])
# crawl(lateral-sequence walk, duty 0.75): 스윙 순서 RL → FL → RR → FR, 전 구간 3발 지지. 1/4 경계마다 한 발 착지·다른 한 발 이륙
CRAWL_OFFSETS = np.array([{"FL": 0.5, "FR": 0.0, "RL": 0.75, "RR": 0.25}[leg] for leg in LEGS])


def contact_at(phase: float, duty: float, offsets=OFFSETS) -> np.ndarray:
    return ((phase + offsets) % 1.0) < duty


def swing_s(leg_phase: float, duty: float):
    """스윙 진행 0~1, 지지 중이면 None."""
    return None if leg_phase < duty else (leg_phase - duty) / (1.0 - duty)


def crossed_half(prev: float, cur: float) -> bool:
    """위상이 0 또는 0.5를 지났나(스윙 쌍 착지 시점)."""
    return int(prev * 2) != int(cur * 2) or cur < prev


def crossed_boundary(prev: float, cur: float, k: int) -> bool:
    """위상이 i/k 경계를 지났나(k=2 trot 쌍 착지, k=4 crawl 한 발 착지)."""
    return int(prev * k) != int(cur * k) or cur < prev


def _leg_phases(b: float, offsets) -> np.ndarray:
    lp = (b + np.asarray(offsets)) % 1.0
    return np.where(lp > 1.0 - 1e-9, 0.0, lp)


def enter_phase(b_old: float, off_old, off_new, duty_new: float, k_new: int) -> float:
    """모드 전환 시 새 모드 시작 위상: 경계 b_old에서 방금 착지한 발(다리 위상 0)이 새 모드에서 다시 들리기까지
    남은 지지(사이클)의 최솟값이 가장 큰 경계 i/k_new. 동점은 작은 값."""
    landed = _leg_phases(b_old, off_old) < 1e-6
    best, best_score = 0.0, -1.0
    for i in range(k_new):
        b = i / k_new
        lp = _leg_phases(b, off_new)
        score = float(np.min(np.where(lp < duty_new, duty_new - lp, 0.0)[landed])) if landed.any() else 0.0
        if score > best_score + 1e-9:
            best, best_score = b, score
    return best


def auto_flags(slope_on: bool, slow_on: bool, slope_deg: float, v: float, w: float, slope_enter: float = 6.0, slope_exit: float = 3.5,
               slow_enter: float = 0.15, slow_exit: float = 0.22, w_weight: float = 0.4) -> tuple:
    """auto 전환 판정(히스테리시스 2개): 경사 플래그는 slope_deg > enter에서 켜고 < exit에서 끈다. 저속 플래그는 원시 명령
    max(|v|, w_weight·|w|) < enter에서 켜고 > exit에서 끈다 — 명령 0(정지)이면 바꾸지 않는다(출발·정지마다 저속을 스치지 않게)."""
    slope_on = slope_deg > slope_enter if not slope_on else slope_deg >= slope_exit
    speed = max(abs(v), w_weight * abs(w))
    if speed > 1e-3:
        slow_on = speed < slow_enter if not slow_on else speed <= slow_exit
    return slope_on, slow_on


def slope_signal(direction: str, n, pitch_f: float, v_sign: float) -> float:
    """auto 경사 판정 입력 °. any: max(지형 법선 각, |몸체 pitch_f|) — 오르막·내리막 모두. 롤은 뺀다: 옆 밀기(40 N)의 롤 7.5°가
    경사로 읽혀 외란 중 crawl로 바뀌고 넘어졌다(통합 실측 3/3, 그때 법선 ≈ 0°·pitch 0.2~0.8°). 옆 경사는 법선이 맡는다.
    down: 진행 방향 내리막 각 = max(법선 atan2(n_x, n_z), 몸체 pitch_f(코 숙임 +)) × 진행 부호 — 오르막은 음수라 crawl로 안 간다
    (20° 실측: trot은 오르막 0.30·내리막 과속, crawl은 내리막 0.35·오르막 0.12 < 0.15). n은 G 프레임(yaw 제거), 없으면 법선 0."""
    if direction == "any":
        n_deg = math.degrees(math.acos(max(-1.0, min(1.0, float(n[2]))))) if n is not None else 0.0
        return max(n_deg, abs(pitch_f))
    n_desc = math.degrees(math.atan2(float(n[0]), float(n[2]))) if n is not None else 0.0
    return max(n_desc * v_sign, pitch_f * v_sign) if n is not None else 0.0


def auto_mode(slope_on: bool, slow_on: bool) -> str:
    return "crawl" if slope_on or slow_on else "trot"


class Gait:
    """위상 하나 + 모드(trot|crawl). 보행 중 모드 전환 요청은 현재 모드의 다음 착지 경계(발이 막 착지한 순간)까지 보류한다 —
    경계 전에 바꾸면 스윙 중인 발에 지지력이 배정된다."""

    def __init__(self, hz: float, duty: float, crawl_hz: float = 1.5, crawl_duty: float = 0.75, mode: str = "trot") -> None:
        self.modes = {"trot": (float(hz), float(duty), OFFSETS, 2), "crawl": (float(crawl_hz), float(crawl_duty), CRAWL_OFFSETS, 4)}
        if mode not in self.modes:
            raise ValueError(f"gait 모드는 trot|crawl: {mode!r}")
        self.mode, self.pending, self.switches = mode, None, 0
        self.phase, self.active = 0.0, False

    @property
    def hz(self) -> float:
        return self.modes[self.mode][0]

    @property
    def duty(self) -> float:
        return self.modes[self.mode][1]

    @property
    def offsets(self) -> np.ndarray:
        return self.modes[self.mode][2]

    @property
    def t_stance(self) -> float:
        return self.duty / self.hz

    def _switch(self, b: float) -> None:
        _, duty, off, k = self.modes[self.pending]
        self.phase = enter_phase(b, self.offsets, off, duty, k)
        self.mode, self.pending = self.pending, None
        self.switches += 1

    def request(self, mode: str) -> None:
        """모드 전환 요청 — 정지 중이면 즉시, 보행 중이면 다음 경계에서."""
        if mode not in self.modes:
            raise ValueError(f"gait 모드는 trot|crawl: {mode!r}")
        if mode == self.mode:
            self.pending = None
            return
        self.pending = mode
        if not self.active:
            self._switch(self.phase)

    def tick(self, dt: float, want_active: bool) -> None:
        if want_active:
            self.active = True
        if not self.active:
            return
        prev = self.phase
        self.phase = (self.phase + self.hz * dt) % 1.0
        k = self.modes[self.mode][3]
        if crossed_boundary(prev, self.phase, k) and (self.pending or not want_active):
            self.phase = (math.floor(self.phase * k) / k) % 1.0  # 방금 지난 경계로 스냅 → 4발 지지
            if self.pending:
                self._switch(self.phase)
            if not want_active:
                self.active = False

    def leg_phase(self, i: int) -> float:
        return (self.phase + self.offsets[i]) % 1.0

    def contact(self) -> np.ndarray:
        return contact_at(self.phase, self.duty, self.offsets) if self.active else np.ones(4, bool)

    def schedule(self, N: int, dt: float) -> np.ndarray:
        """지평 접촉 스케줄 — 보류 중인 전환은 다음 경계 이후 칸부터 새 모드로 예측(MPC 충격 완화)."""
        if not self.active:
            return np.ones((N, 4), bool)
        hz, duty, off = self.hz, self.duty, self.offsets
        if self.pending is None:
            return np.array([contact_at(self.phase + j * dt * hz, duty, off) for j in range(N)])
        k = self.modes[self.mode][3]
        b = (math.floor(self.phase * k) + 1) / k
        t_b = (b - self.phase) / hz
        hz2, duty2, off2, k2 = self.modes[self.pending]
        b2 = enter_phase(b % 1.0, off, off2, duty2, k2)
        return np.array([
            contact_at(self.phase + j * dt * hz, duty, off) if j * dt < t_b else contact_at(b2 + (j * dt - t_b) * hz2, duty2, off2)
            for j in range(N)
        ])

    def t_remaining(self, i: int) -> float:
        s = swing_s(self.leg_phase(i), self.duty)
        return 0.0 if s is None else (1.0 - s) * (1.0 - self.duty) / self.hz

    def trusted(self, lo: float = 0.15, hi: float = 0.85) -> np.ndarray:
        """속도 추정에 믿을 발: 지지 위상 진행이 [lo, hi]인 발(접지 직후·이륙 직전 충격 제외). 비활성이면 전부."""
        if not self.active:
            return np.ones(4, bool)
        prog = np.array([self.leg_phase(i) / self.duty for i in range(4)])
        return (prog >= lo) & (prog <= hi)


def raibert(hip_G, o_G, n_G, v_est, v_ref, w_ref: float, t_rem: float, t_stance: float, k_r: float, step_max: float, anchor=None) -> np.ndarray:
    """착지점(G, 몸체 원점 기준): 착지 시각 hip 예측 + v_est·T_st/2 + k_r(v_est − v_ref), 평면 투영, hip 반경 클램프.

    투영 평면은 법선 n이 지나는 점 anchor(밟은 자리 기록, ⑤-1) — 없으면 o(발 기억 4점 평균).
    """
    hip, o, n = (np.asarray(a, float) for a in (hip_G, o_G, n_G))
    v_est, v_ref = np.asarray(v_est, float), np.asarray(v_ref, float)
    hip_pred = rotz(w_ref * t_rem) @ hip + v_ref * t_rem
    p = hip_pred + v_est * (t_stance / 2.0) + k_r * (v_est - v_ref)
    d = p[:2] - hip_pred[:2]
    dist = float(np.hypot(*d))
    if dist > step_max:
        p[:2] = hip_pred[:2] + d * (step_max / dist)
    base = o if anchor is None else np.asarray(anchor, float)
    return p - ((p - base) @ n) * n


def swing_foot(p_lift, p_land, s: float, lift: float, n, land_at: float = 0.85, push: float = 0.01) -> np.ndarray:
    """xy·높이 진행은 land_at(기본 0.85)에서 끝낸다(u = min(1, s/land_at)) — 남는 스윙 구간(land_at~1)은 관절 PD가
    167 ms 스윙을 못 따라가 지연 착지될 때를 대비해 push(기본 1 cm)만큼 더 눌러 접촉을 보장한다. 지연 착지되면
    스케줄대로 공중 발에 힘이 배정돼 대각 한 발 지지 → 몸체 기움 → 평면 법선 급변 → 연쇄 전도(덤프 실측)."""
    p_lift, p_land, n = (np.asarray(a, float) for a in (p_lift, p_land, n))
    u = min(1.0, s / land_at)
    p = p_lift + (p_land - p_lift) * u + lift * math.sin(math.pi * u) * n
    if s > land_at:
        p = p - push * (s - land_at) / (1.0 - land_at) * n
    return p


def debounce_off(on_prev: bool, on_raw: bool, t_below: float, dt: float, hold_s: float) -> tuple:
    """켜짐 → 꺼짐만 hold_s 지연: 판정(on_raw)이 hold_s 동안 계속 꺼져 있어야 끈다. 반환 (on, t_below).
    계단 crawl 중 지형 법선이 ~10 ms 동안 이탈 문턱 3.5° 아래(3.49°)로 출렁여 crawl→trot→crawl(0.17 s)이 생기고,
    trot 대각 스윙이 다음 단 앞면 착지와 겹쳐 전도했다(통합 재실측 j_st05 r1)."""
    if on_raw or not on_prev:
        return on_raw, 0.0
    t_below += dt
    return t_below < hold_s, t_below
