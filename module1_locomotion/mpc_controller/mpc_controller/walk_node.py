"""SRB 지평 MPC 보행(C안 ④, 옵트인). /cmd_vel (v,w) → trot 스케줄 + Raibert 스윙 + 지평 QP 접지력 → τ. walk.launch.py 전용.

기동은 balance_node와 동일(0~2 s 관절 PD 램프 → 2~3 s 블렌딩) 후 MPC 주도. cmd 없으면 4발 지지(stand),
있으면 trot(walk). IMU 콜백(200 Hz)이 추정→gait→(4번에 1번) MPC→τ_ff, joint_states 콜백(1 kHz)이
지지=τ_ff−Kd q̇ / 스윙=관절 PD로 발행. 프레임: B 몸체, G 중력 정렬(현재 yaw 제거), 위치는 몸체 원점 기준.
"""
import csv
import math
import threading
import time
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from ros_gz_interfaces.msg import Contacts
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Imu, JointState, PointCloud2
from sensor_msgs_py.point_cloud2 import read_points_numpy
from std_msgs.msg import Float64MultiArray, String

from mpc_controller.balance_node import STANDUP_S, blend, gains, gz_unpause, q_startup, supervise
from mpc_controller.body_estimate import FootMemory, StepHistory, com_target, estimate, slope_vz, terrain_frame, transport, yaw_aligned
from mpc_controller.fall_link import SelfRelease, fall_resume, yields
from mpc_controller.gait import Gait, auto_flags, auto_mode, debounce_off, raibert, slope_signal, swing_foot, swing_s
from mpc_controller.joint_servo import pack_cmd
from mpc_controller.foothold import FOOT, NEAR, PLANE_XY, CellMap, anchor_residual, lateral_error, plane_stats, select_foothold, slope_bypass, swing_lift
from mpc_controller.leg_kinematics import HIP, HIP_Y, LIMITS, Q_NOM, R_MAX, SIDE, contact_jacobian, foot_pos, ik_clamped, reach, reach_excess, set_calf_min
from mpc_controller.legged_model import JOINTS, LEGS, SLOPE_ENTRY, contact_ros_topic, course_height
from mpc_controller.srb_mpc import G, Q_DEFAULT, SrbMpc, reference, state

MPC_EVERY = 4  # IMU 200 Hz / 4 = 50 Hz
IK_FAIL_HOLD = 20  # 연속 IK 실패 틱(0.1 s) → hold
Q_NOM12 = np.array(Q_NOM * 4)


def walk_hold_cause(fail_s, tilt_deg, imu_age, joint_age, ik_fail_run):
    """hold 원인(_check_mode와 같은 조건): QP·IK 실패 "solver" → 센서 끊김 "sensor" → 기울기 "tilt", 정상 None."""
    if supervise(fail_s, 0.0, 0.0, 0.0) == "hold" or ik_fail_run > IK_FAIL_HOLD:
        return "solver"
    if supervise(0.0, 0.0, imu_age, joint_age) == "hold":
        return "sensor"
    return "tilt" if supervise(0.0, tilt_deg, 0.0, 0.0) == "hold" else None


def gait_from_params(p: dict) -> Gait:
    """노드 파라미터 → Gait(생성·전도 재개 공용). auto는 trot에서 시작해 판정으로 바뀐다."""
    return Gait(p["stride_hz"], p["duty"], p["crawl_hz"], p["crawl_duty"], mode="crawl" if p["gait_mode"] == "crawl" else "trot")


def sensor_touching(stamps, now: float, hold: float) -> np.ndarray:
    """발별 마지막 '접촉 있음' 수신 시각 → 지금 닿아 있나. gz contact 센서는 접촉이 있을 때만 발행하므로 신선도로 판정."""
    return np.array([t is not None and now - t <= hold for t in stamps])


def touchdown_delay(leg_phase: float, duty: float, hz: float):
    """센서 착지 순간 → 스케줄 지지 시작 대비 지연 s(+ 늦음, − 이름). 스윙 전반(s < 0.5) 접촉은 긁힘이라 None."""
    if leg_phase < duty:
        return leg_phase / hz
    return None if swing_s(leg_phase, duty) < 0.5 else (leg_phase - 1.0) / hz


def td_summary(td: list) -> str:
    """착지 지연 목록(s) → 'med/p10/p90/n' ms."""
    if not td:
        return "-"
    a = np.sort(np.asarray(td)) * 1000
    return f"{np.median(a):.0f}/{np.percentile(a, 10):.0f}/{np.percentile(a, 90):.0f}/{len(a)}"


def swing_targets(gait: Gait, est, R, v_ref_G, w_cmd, p, foot_r, lift, k_r, step_max, q_prev, contact, r_max: float = R_MAX, history=None, r_anchor: float = 0.06, fh=None):
    """스윙 발의 관절 목표 (12,)와 착지점 (4,3)·IK 실패 수·클램프 수·마지막 실패 상세(dict, 없으면 None)·기록 기준점 높이 (4,).
    지지 발은 q_prev 유지, 착지점은 메모리 값.

    contact: 운동학 조기 착지가 반영된 접촉 마스크 — 접촉 발은 지지로 취급(q_prev 유지).
    history: StepHistory — 착지 xy r_anchor 안에 밟은 자리가 있으면 그 높이 평면에 투영(⑤-1). anc는 그 점의 평면 o 기준
    높이 (c−o)·n, 기록 미사용·지지 발은 nan.
    fh: 발 디딤(로드맵 6) 훅 fh(i, leg, p_lift, p_nom, s, r_max) → (p_land, lift, r_max) — Raibert 점을 지도로 바꾼다.
    """
    q_sw, p_land, fails, clamps, detail = q_prev.copy(), p.copy(), 0, 0, None
    o = p.mean(axis=0)
    anc = np.full(4, np.nan)
    for i, leg in enumerate(LEGS):
        s = swing_s(gait.leg_phase(i), gait.duty) if gait.active else None
        if s is None:
            continue
        hip_G = R @ np.array([HIP[leg][0], HIP[leg][1] + SIDE[leg] * HIP_Y, 0.0])  # 착지 기준 = 중립 발 위치(hip 롤 축이 아님 — 축에 두면 4 cm 안쪽 착지로 무릎이 한계까지 굽음, 실측)
        args = (hip_G, o, est.n, est.v, v_ref_G, w_cmd, gait.t_remaining(i), gait.t_stance, k_r, step_max)
        p_land[i] = raibert(*args)
        c = history.nearest(p_land[i][:2], r_anchor) if history is not None else None
        if c is not None:
            p_land[i] = raibert(*args, anchor=c)
            anc[i] = (c - o) @ est.n
        lift_i, r_max_i = lift, r_max
        if fh is not None:
            p_land[i], lift_i, r_max_i = fh(i, leg, p[i], p_land[i], s, r_max)
        foot_G = swing_foot(p[i], p_land[i], s, lift_i, est.n)
        center_B = R.T @ (foot_G + foot_r * est.n)
        q_i, clamped = ik_clamped(leg, center_B, r_max_i)
        if q_i is None:
            fails += 1
            detail = {
                "leg": leg, "s": s, "p_lift": p[i].round(3).tolist(), "p_land": p_land[i].round(3).tolist(),
                "center_B": center_B.round(3).tolist(), "n": est.n.round(3).tolist(),
            }
        else:
            q_sw[3 * i : 3 * i + 3] = q_i
            clamps += int(clamped)
    return q_sw, p_land, fails, clamps, detail, anc


def joint_command(mode: str, lam: float, t: float, stance, q_sw, tau_ff, kp_swing: float, kd_swing: float, kd_stance: float):
    """관절별 서보 명령 (q_des, kp, kd, τ_ff) — 서보가 τ = kp(q_des−q) − kd·q̇ + τ_ff로 적용(⑤-3 이전 _joint_cb 토크 분기와 동일 식).

    기동·블렌딩·hold: balance와 같은 관절 PD(q_startup/Q_NOM, gains(λ), λ·τ_ff). 주행: 지지 = τ_ff − kd_stance·q̇, 스윙 = 관절 PD.
    """
    if lam < 1.0 or mode != "run":
        kp, kd = gains(lam)
        q_des = q_startup(t) if mode == "run" else Q_NOM12
        return np.asarray(q_des, float), np.full(12, kp), np.full(12, kd), lam * np.asarray(tau_ff, float)
    st = np.repeat(np.asarray(stance, bool), 3)
    return (np.where(st, 0.0, q_sw), np.where(st, 0.0, kp_swing), np.where(st, kd_stance, kd_swing), np.where(st, tau_ff, 0.0))


class WalkNode(Node):
    def __init__(self) -> None:
        super().__init__("walk")
        p = self.declare_parameters(
            "",
            [
                ("world", "corridor"),
                ("start_delay", 3.0),
                ("foot_r", 0.02),
                ("mass", 13.2),
                ("inertia", [0.22, 0.48, 0.58]),
                ("com_offset", [0.0, 0.0, -0.04]),
                ("height", 0.30),  # 정지 0.30: 0.32는 다리 도달 93%로 특이점 근처라 정지 중 좌굴·전도(실측)
                ("height_walk", 0.30),  # 보행도 0.30: 0.32는 실제 몸체가 7 mm 더 떠 착지점에서 다리가 다 펴져 착지가 17 ms 늦음(센서 실측) → 공중 발에 힘 → 전도
                ("com_shift", 1.0),
                ("mu", 0.5),
                ("f_min", 2.0),
                ("f_max", 120.0),
                ("horizon", 10),
                ("mpc_dt", 0.03),
                ("q_weights", list(Q_DEFAULT)),
                ("q_weights_walk", [50.0, 50.0, 10.0, 20.0, 20.0, 50.0, 1.0, 1.0, 1.0, 8.0, 8.0, 1.0, 0.0]),  # 보행 v_xy 8: 4면 89%, 8이면 v_gain 1.12와 함께 100%(실측). p_z 50: 20으로 낮추면 착지 시 높이 요동이 커져 복합 명령에서 전도(실측)
                ("alpha", 1e-5),
                ("stride_hz", 3.0),
                ("duty", 0.5),
                # 보행 모드(로드맵 4): trot(기본) | crawl(3발 지지, duty 0.75) | auto(경사 OR 저속이면 crawl, 히스테리시스)
                ("gait_mode", "trot"),
                ("crawl_hz", 1.5),  # 스윙 (1−0.75)/1.5 = 167 ms = trot 3 Hz 스윙 — 3 Hz면 83 ms라 관절 PD가 못 따라감
                ("crawl_duty", 0.75),
                ("crawl_v_max", 0.20),  # crawl 중 목표 선속도 상한(반보폭 step_max 0.08·경사 내리막 과속)
                ("gait_slope_enter_deg", 6.0),  # 평지 보행 흔들림 2.4° 위
                ("gait_slope_exit_deg", 3.5),
                ("gait_slope_exit_hold_s", 0.3),  # 경사 판정이 이만큼 계속 이탈 문턱 아래여야 crawl을 끔 — 계단 위 법선 ~10 ms 출렁임으로 crawl→trot→crawl 깜빡임 방지
                # any: 오르막·내리막 모두 crawl | down: 진행 방향 내리막만 crawl — 20° 실측에서 crawl 오르막 0.12 m/s < 기준 0.15, trot 내리막 과속
                ("gait_slope_dir", "any"),
                ("gait_slow_enter", 0.15),  # 원시 명령 max(|v|, 0.4|w|) m/s
                ("gait_slow_exit", 0.22),
                ("lift", 0.025),
                ("k_raibert", 0.03),
                ("step_max", 0.08),
                ("kp_swing", 120.0),
                ("kd_swing", 2.0),
                ("kd_stance", 1.0),
                ("v_max", 0.6),
                ("w_max", 1.2),
                ("cmd_timeout", 0.5),
                ("odom_timeout", 0.1),
                ("v_gain", 1.12),  # 전진 보정 손잡이 — MPC 추종이 89%로 일관(실측), gait_node의 v_gain과 같은 역할
                ("touch_h", 0.008),
                ("contact_source", "kinematic"),  # sensor: 조기 착지를 gz 발 contact 센서로 판정(walk.launch 기본). 노드 단독 기본은 센서 없어도 되는 kinematic
                ("contact_hold", 0.01),
                # 스윙 목표 무릎 최소 굽힘 rad: 늦은 발이 '1 cm 누르기'를 도달 한계까지 따라가 펴진 채 착지하면 무릎 토크 없이 하중을 받쳐
                # 몸체가 3.6 cm 높게 고착, MPC Σf_z ≈ mg/2(센서 판정 실측). 정상 높이에선 스윙 목표가 −0.90까지라 0.7은 평상시 무영향
                ("swing_knee_min", 0.7),
                # 밟은 자리 기록(⑤-1): 스윙 착지 높이를 앞발이 밟은 자리로 보정 + 보행 중 발 기억을 경사 따라 이동. sensor 판정에서만 동작
                # 기본 off(2026-10-20 실측: 15°·20°에서 off 대비 이득 없음, 20° 횡 드리프트 증가) — 옵트인 실험용
                ("step_anchor", False),
                # 발 디딤(로드맵 6, 옵트인): 오라클 지도(코스 기하 + /odom xy·yaw, 높이는 발 기억에 앵커)로 착지점·착지 z·lift·몸체 높이를 지형에 맞춤
                ("foothold", False),
                ("fh_map", "oracle"),  # oracle(코스 기하) | lidar(/foothold_map — elevation_map foothold_map:=true, odom_3d)
                ("fh_map_res", 0.025),  # elevation_map foothold_res와 같게
                ("fh_map_timeout", 0.5),  # 라이다 지도가 이보다 낡으면 블라인드로 s
                ("fh_margin", 0.02),  # 스윙 경로 지형 위 여유 m
                ("fh_lift_max", 0.07),  # 지형 lift 상한 m — 무릎 −1.57 기구학 한계(fh_lift_cap 6.5 cm) 근처. 0.10이면 kp_swing 120에서 못 드는 높이를 쫓다 토크 포화만 쌓임
                ("fh_lift_cap", 0.065),  # 실제로 들 수 있는 높이 m(무릎 −1.57: dx 0 4.8 cm·dx 0.10 7.2 cm) — 넘는 착지 후보는 큰 비용(calf_min을 넓히면 R_MIN 감소분만큼 자동 가산)
                ("fh_lock_s", 0.35),  # 이 스윙 진행 뒤로는 착지점·lift 고정(중반 목표 점프 → hjump 방지)
                ("fh_dz_max", 0.05),  # 몸체 기준 높이 지형 보정 한계 m
                ("fh_reach_tol", 0.01),  # 착지 후보 도달 검사에서 허용하는 IK 클램프 거리 m
                ("fh_apex_check", True),  # 착지 후보의 계획 스윙 경로(u 0.3~0.7)도 무릎 쪽 도달(R_MIN) 검사 — calf −1.57에서 hip 밑 구 바닥 천장 54 mm ≈ 단 윗면이라 IK가 꼭짓점을 잘라 단 앞면을 스침(네이티브 라이다·오라클 계단)
                ("fh_apex_tol", 0.008),  # 꼭짓점 무릎 쪽 클램프 허용 m — fh_margin 2 cm 안. 2 mm면 앞보기 10~15 mm에서 단 위 후보 0~1개(도훈 검산)
                ("fh_apex_n", 8),  # 스윙 경로 검사 후보 수 상한 — 전부 탈락하면 후보 69개 × 경로 검사로 한 번에 8 ms(제어 틱 5 ms)
                ("fh_unlock_y", 0.02),  # 잠근 착지점의 착지 시각 측방 오차 예측이 이보다 크면 그 스윙 y만 Raibert를 따라감 m — 정상 최대 ≈ 1.6 cm
                ("fh_unlock_vy", 0.25),  # 또는 몸체 측방 속도 |vy| m/s — 밀기 첫 스윙 쌍을 잡음. 정상 최대 ≈ 0.24(파이프 0.06)
                ("fh_unlock_step", 0.005),  # 측방 재조정 틱당 이동 상한 m(직전 틱 G 목표 기준) — 목표 점프 방지
                ("fh_anchor_tol", 0.15),  # 라이다 지도: |발 기억 지면 − 지도 지면| 이보다 크면 지도 오염으로 보고 블라인드 m — 정상 수 cm, 기립 뒤 오염 ≈ 1 m
                ("fh_dz_ahead", 0.012),  # 몸체 높이 앞보기: hip 앞 est.v·0.3 s 지형이 더 높으면 기준 높이에 최대 이만큼 미리 더함 m(오름만) — 15 mm면 같은 높이 착지 후퇴 후보의 도달 클램프가 fh_reach_tol에 붙음
                ("stairs_h", 0.0), ("stairs_n", 3), ("pipes_d", 0.0), ("pipes_n", 5),  # 오라클 코스(walk.launch와 같은 값)
                ("calf_min", LIMITS[2][0]),  # calf 하한 rad(옵트인 대조 — 모델 변환 calf_min과 같이)
                ("dump_dir", "/tmp"),
                ("fall_mode", "set_pose"),  # joint: 전도 중 /walk/joint_cmd를 fall_recovery(관절 기립)에 양보, 기울기 hold 자체 해제
            ],
        )
        self.p = {d.name: d.value for d in p}
        if self.p["calf_min"] != LIMITS[2][0]:
            set_calf_min(self.p["calf_min"])
            # 무릎을 더 굽힐 수 있으면 R_MIN이 준 만큼 더 들 수 있다(−2.0이면 ≈ +4 cm) — 상한을 −1.57 값에 묶어 두면 대조가 무의미
            dr = max(0.0, reach(LIMITS[2][0]) - reach(self.p["calf_min"]))
            self.p["fh_lift_cap"] += dr
            self.p["fh_lift_max"] += dr
        self.fh_on = bool(self.p["foothold"])
        self.odom_pose = None  # (x, y, yaw) — 발 디딤만 씀
        self.odom_z = 0.0  # 라이다 지도 앵커 검사(odom_3d)
        self.fh_lidar = self.fh_on and self.p["fh_map"] == "lidar"
        if self.fh_on and self.p["fh_map"] not in ("oracle", "lidar"):
            raise ValueError(f"fh_map는 oracle|lidar: {self.p['fh_map']}")
        self.fh_cells, self.fh_map_stamp = None, None
        self.fh_x0 = None  # 오라클 코스 시작 x(odom 프레임, 첫 odom에서)
        self.fh_sel = [None] * 4  # 발별 고른 착지점 (odom x, y, 코스 높이, lift, 측방 선택 이동 dy0) — 지지 들어가면 None
        self.fh_iy, self.fh_trk, self.fh_yg = np.zeros(4), [False] * 4, [0.0] * 4  # 잠금 뒤 측방: ∫vy dt, 재조정 중, 직전 틱 G 목표 y
        self.ctrl_dt = 0.005
        self.fh_dz = self.fh_dz_tgt = 0.0
        self.fh_dbg = (0.0, 0.0, 0.0)
        self.fh_bypass = False  # gait_mode:=auto 연속 경사면 → 발 디딤 우회(블라인드), 히스테리시스
        self.fh_slope_on = False  # 우회용 지형 경사 판정 — gait_slope_dir과 무관하게 any 신호(법선·|pitch|) 히스테리시스
        self.fh_stats = {"shift": deque(maxlen=400), "lift": 0.0, "n": 0, "d": [], "apex_miss": 0, "bypass": 0, "ticks": 0, "anchor_bad": 0, "unlock": 0, "unlock_vy": 0.0}
        self.mpc = SrbMpc(self.p["mass"], self.p["inertia"], self.p["horizon"], self.p["mpc_dt"], self.p["q_weights"], self.p["alpha"], self.p["mu"], self.p["f_min"], self.p["f_max"])
        if self.p["gait_mode"] not in ("trot", "crawl", "auto"):
            raise ValueError(f"gait_mode는 trot|crawl|auto: {self.p['gait_mode']}")
        if self.p["gait_slope_dir"] not in ("any", "down"):
            raise ValueError(f"gait_slope_dir는 any|down: {self.p['gait_slope_dir']}")
        if not 0.75 <= self.p["crawl_duty"] < 1.0:
            raise ValueError(f"crawl_duty는 [0.75, 1) — 0.75 미만이면 2발 지지 구간이 생겨 3발 지지가 깨짐: {self.p['crawl_duty']}")
        self.gait = gait_from_params(self.p)
        self.slope_on = self.slow_on = False
        self.slope_below = 0.0  # 경사 판정이 이탈 문턱 아래인 시간 s(gait_slope_exit_hold_s 디바운스)
        self.tilt_f = 0.0  # auto 경사 판정용 기울기 저역통과(τ 0.3 s, n_f와 같음) — hold 감시는 원시 tilt_deg
        self.pitch_f = 0.0  # gait_slope_dir:=down용 몸체 pitch 저역통과 ° (코 숙임 +)
        self.v_sign = 1.0  # 진행 방향 부호 — 명령 0이면 마지막 값 유지
        self.memory = FootMemory()
        self.history = StepHistory()
        self.anchor_on = bool(self.p["step_anchor"]) and self.p["contact_source"] == "sensor"
        self.land_tgt = None  # 발별 마지막 스윙 착지 목표(G, 몸체 원점 기준, 매 틱 이동) — 착지 높이 오차 계측
        self.land_err = deque(maxlen=2000)  # 센서 착지 순간 (실제 − 목표)·n m
        self.anc = np.full(4, np.nan)  # 직전 틱 기록 기준점 높이(덤프용)
        self.q = self.qd = None
        self.t0 = self.joint_stamp = self.imu_stamp = self.last_imu = self.cmd_stamp = None
        self.dbg = deque(maxlen=400)  # hold 진입 시 덤프할 직전 프레임(≈2 s @ 200 Hz)
        self.odom_v_B = np.zeros(3)
        self.odom_stamp = None
        self.vz_f = 0.0
        self.n_f = None
        self.h_ref = self.p["height"]
        self.tau_ff = np.zeros(12)
        self.q_sw = Q_NOM12.copy()
        self.stance = np.ones(4, bool)
        self.cmd = (0.0, 0.0)
        self.v_cmd = self.w_cmd = 0.0
        self.mpc_fail_since = None
        self.ik_fail_run = 0
        self.tilt_deg = 0.0
        self.mode = "run"
        self.fall_mode = self.p["fall_mode"]
        self.fall_seen = False  # hold 뒤 fall_recovery가 fallen·recovering·failed를 냈는가
        self.yielding = False
        self.hold_cause = None
        self.release = SelfRelease()
        self.imu_count = 0
        self.stats = {"qp_ms": [], "fail": 0, "sum_fz": 0.0, "ik_fail": 0, "ik_clamp": 0, "v_est_max": 0.0, "plane_reset": 0, "early": 0, "mpc_extra": 0, "scuff": 0, "hjump": 0, "late": 0, "anchor_try": 0, "anchor_hit": 0}
        # 스윙 발 튐 진단: IMU 틱 사이 관절 콜백의 최대 지연(sim)·간격(벽시계)·스윙 토크, 직전 틱 발 높이·목표 높이
        self.jlat_max = self.jgap_max = self.tau_sw_max = 0.0
        self.j_wall = None
        self.jlat_all = []  # status 주기마다 비움
        self.h_prev = self.h_tgt_prev = None
        self.td = deque(maxlen=2000)  # 센서 착지 지연 s(계측 전용 — walk.launch contact_sensors:=true)
        self.prev_touch = np.zeros(4, bool)
        self.cmd_pub = self.create_publisher(Float64MultiArray, "/walk/joint_cmd", QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.servo = None  # /joint_servo/status [sat, stale, reject, gap_p50, gap_p99, gap_max, lat_p99]
        self.servo_stamp = None
        self.create_subscription(Float64MultiArray, "/joint_servo/status", self._servo_cb, 10)
        self.create_subscription(JointState, "/joint_states", self._joint_cb, 1)  # 최신만: 깊이 10이면 MPC 풀이 동안 쌓인 1 kHz 메시지를 하나씩 처리해 스윙 PD가 최대 10 ms 낡은 상태로 돌고 진동(hjump 실측)
        self.create_subscription(Imu, "/imu", self._imu_cb, 10)
        self.create_subscription(Twist, "/cmd_vel", self._cmd_cb, 10)
        self.create_subscription(Odometry, "/odom", self._odom_cb, 10)
        self.create_subscription(String, "/fall_recovery/status", self._fall_cb, 10)
        if self.fh_lidar:
            self.create_subscription(PointCloud2, "/foothold_map", self._fh_map_cb, 1)
        if self.p["contact_source"] not in ("kinematic", "sensor"):
            raise ValueError(f"contact_source는 kinematic|sensor: {self.p['contact_source']}")
        # 발 contact 센서(변환본에 있을 때만 발행) — 판정(contact_source:=sensor)과 계측(착지 지연·긁힘) 공용
        self.touch_stamp = [None] * 4
        for i, leg in enumerate(LEGS):
            self.create_subscription(Contacts, contact_ros_topic(leg), lambda m, i=i: self._touch_cb(i, m), 10)
        self.create_timer(1.0, self._status)
        threading.Timer(self.p["start_delay"], self._unpause).start()
        self.get_logger().info("walk started (도훈, C안 지평 MPC 보행)")

    def _unpause(self) -> None:
        err = gz_unpause(self.p["world"])
        self.get_logger().error(f"gz 재개 실패: {err}") if err else self.get_logger().info("gz 재개")

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _age(self, stamp) -> float:
        return 0.0 if stamp is None else self._now() - stamp

    def _cmd_cb(self, msg: Twist) -> None:
        self.cmd = (msg.linear.x, msg.angular.z)
        self.cmd_stamp = self._now()

    def _fall_cb(self, msg: String) -> None:
        """hold 원인과 무관하게 fallen·recovering·failed 뒤 recovered면 재개(fall_mode 무관). joint면 전도 중 발행 양보."""
        if yields(self.fall_mode, msg.data):
            self.mode, self.yielding = "hold", True
        if self.mode != "hold" or self.t0 is None:
            return
        resume, self.fall_seen = fall_resume(msg.data, self.fall_seen)
        if resume:
            self._resume("fall_recovery recovered")

    def _resume(self, reason: str) -> None:
        """전도 직전에 무너진 지면 추정·gait·명령·실패 카운터를 버리고 블렌드부터 다시 시작."""
        self.memory, self.history = FootMemory(), StepHistory()
        self.n_f, self.vz_f = None, 0.0
        self.gait = gait_from_params(self.p)
        self.slope_on = self.slow_on = False
        self.slope_below = 0.0
        self.tilt_f = self.pitch_f = 0.0
        self.v_cmd = self.w_cmd = 0.0
        self.mpc_fail_since, self.ik_fail_run, self.f_prev = None, 0, None
        self.tau_ff, self.q_sw, self.stance = np.zeros(12), Q_NOM12.copy(), np.ones(4, bool)
        self.h_ref = self.p["height"]
        self.h_prev = self.h_tgt_prev = self.land_tgt = None
        self.fh_sel = [None] * 4  # 발 디딤: 전도 전 고른 착지점·몸체 높이 보정을 버림(재개 자세와 안 맞음)
        self.fh_iy, self.fh_trk, self.fh_yg = np.zeros(4), [False] * 4, [0.0] * 4
        self.fh_dz = self.fh_dz_tgt = 0.0
        self.fh_bypass = self.fh_slope_on = False
        self.fh_cells, self.fh_map_stamp = None, None  # 전도·기립 중 받은 지도는 버리고 새 /foothold_map부터(그때까지 블라인드)
        self.mode, self.fall_seen, self.yielding = "run", False, False
        self.dbg.clear()  # 다음 hold 덤프에 이전 사건 프레임이 섞이지 않게
        self.t0 = self._now() - STANDUP_S
        self.release.reset()
        self.get_logger().info(f"resume: {reason}, tilt={self.tilt_deg:.1f}")

    def _hold_tick(self, now: float, joint_age: float) -> None:
        """fall_mode:=joint, 기울기·센서 끊김 hold인데 fall_recovery가 전도로 보지 않았으면 스스로 돌아왔을 때 재개(IMU 콜백 안이라 IMU는 신선).
        센서 hold는 선 채로 걸리면 fall_recovery가 돌지 않아 여기서 풀지 않으면 영구 정지한다."""
        if self.fall_mode != "joint" or self.fall_seen or self.hold_cause not in ("tilt", "sensor"):
            return
        fresh = walk_hold_cause(0.0, 0.0, 0.0, joint_age, 0) is None
        if self.release.update(now, self.tilt_deg, fresh):
            self._resume("self (tilt hold 해제)")

    def _touch_cb(self, i: int, msg) -> None:
        if msg.contacts:
            self.touch_stamp[i] = self._now()

    def _odom_cb(self, msg: Odometry) -> None:
        self.odom_v_B = np.array([msg.twist.twist.linear.x, msg.twist.twist.linear.y, 0.0])
        self.odom_stamp = self._now()
        if self.fh_on:
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            self.odom_z = p.z
            self.odom_pose = (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
            if self.fh_x0 is None:
                self.fh_x0 = p.x + SLOPE_ENTRY  # 코스는 스폰 x + SLOPE_ENTRY(make_legged_world), 스폰 yaw 0

    # ---- 발 디딤(로드맵 6, 옵트인): 오라클 지도 ----
    def _fh_map_cb(self, msg: PointCloud2) -> None:
        self.fh_cells = CellMap(read_points_numpy(msg, field_names=("x", "y", "z"), skip_nans=True), self.p["fh_map_res"])
        self.fh_map_stamp = self._now()

    def _fh_frame(self, now: float):
        """odom 프레임의 몸체 원점 b(50 Hz odom을 twist로 현재까지 외삽 — 안 하면 착지 목표가 20 ms마다 6 mm 톱니)·yaw.
        준비 전(오라클: 코스 원점 없음, 라이다: 지도 없음·fh_map_timeout보다 낡음)이면 None → 블라인드."""
        if self.odom_pose is None or (self.fh_x0 is None if not self.fh_lidar else self.fh_map_stamp is None or now - self.fh_map_stamp > self.p["fh_map_timeout"]):
            return None
        x, y, psi = self.odom_pose
        age = min(0.05, max(0.0, now - self.odom_stamp))
        c, s = math.cos(psi), math.sin(psi)
        vx, vy = self.odom_v_B[0], self.odom_v_B[1]
        return np.array([x + (c * vx - s * vy) * age, y + (s * vx + c * vy) * age]), psi

    def _fh_height(self, b, psi):
        """G(몸체 원점, yaw 정렬) xy (N,2) → 지도 높이(오라클: 코스 지면 0 기준, 라이다: odom z, 미관측 NaN). G z로 쓰려면 앵커 e를 더한다."""
        c, s = math.cos(psi), math.sin(psi)
        kw = {k: self.p[k] for k in ("stairs_h", "stairs_n", "pipes_d", "pipes_n")}
        cells = self.fh_cells

        def h(xy):
            xy = np.asarray(xy, float)
            xw = b[0] + c * xy[:, 0] - s * xy[:, 1]
            if cells is not None:
                return cells(np.column_stack([xw, b[1] + s * xy[:, 0] + c * xy[:, 1]]))
            return course_height(xw, self.fh_x0, **kw)

        return h

    def _foothold(self, i, leg, p_lift, p_nom, s, r_max, R, est, hfn, b, psi, e, unk_z=None):
        """swing_targets 훅: 스윙 s < fh_lock_s 동안 착지점·lift를 고르고(직전 선택 히스테리시스), 이후 고정.
        저장은 odom xy + 코스 높이(앵커 e 뺀 값) — 몸체가 오르내려도 매 틱 현재 앵커로 G z를 다시 만든다."""
        c, sn = math.cos(psi), math.sin(psi)
        sel = self.fh_sel[i]
        if sel is None or s < self.p["fh_lock_s"]:
            self.fh_iy[i], self.fh_trk[i] = 0.0, False
            t_rem = self.gait.t_remaining(i)
            ahead = est.v * t_rem  # 착지 시각까지 몸체 이동 — 도달 검사는 착지 때 몸체 기준
            # 착지 때까지 몸체 높이 보정(τ 0.3 s 저역통과)이 더 따라갈 높이 — 없으면 아직 안 오른 몸체로 단 위 후보를 검사해 4.8 cm
            # 한계에서 후보 69개 중 24~28개가 떨어지고 lift 100 mm 후보만 남음(Docker 진단)
            ahead = ahead + np.array([0.0, 0.0, (self.fh_dz_tgt - self.fh_dz) * (1.0 - math.exp(-t_rem / 0.3))])

            calls = [0]

            def ok(xy, z):  # 클램프 fh_reach_tol 이내는 통과 — 블라인드도 평지 Raibert 점을 늘 조금 잘라 쓰는데, 0 허용이면 평지에서도 기본점이 떨어짐(Docker 진단 평균 2.1개)
                calls[0] += 1
                pB = R.T @ (np.array([xy[0], xy[1], z]) - ahead + self.p["foot_r"] * est.n)
                rm = R_MAX if z < p_lift[2] - 0.005 else r_max
                return reach_excess(leg, pB, rm) <= self.p["fh_reach_tol"] and ik_clamped(leg, pB, rm)[0] is not None

            def excess(xy, z):  # 전원 탈락 폴백용 도달 초과(IK 불가면 ∞) — 먼 기본점 대신 가장 가까운 후보
                pB = R.T @ (np.array([xy[0], xy[1], z]) - ahead + self.p["foot_r"] * est.n)
                rm = R_MAX if z < p_lift[2] - 0.005 else r_max
                return reach_excess(leg, pB, rm) if ik_clamped(leg, pB, rm)[0] is not None else math.inf

            def ok_apex(xy, z):  # + 계획 경로 u 0.3~0.7(지난 점 제외)이 그 시각 몸체에서 무릎 쪽 도달 안 — 넘으면 IK가 꼭짓점을 잘라 실제 발이 계획보다 낮음
                if apex[1] >= self.p["fh_apex_n"]:
                    if apex[0] is None and ok(xy, z):  # 상한 뒤: 착지 검사만 통과한 첫 후보를 찾을 때까지만
                        apex[0] = (np.array(xy), z)
                    return False
                if not ok(xy, z):
                    return False
                if apex[0] is None:
                    apex[0] = (np.array(xy), z)  # 착지만 되는 첫 후보 = 착지 검사만 했을 때의 선택(같은 비용 순서)
                apex[1] += 1
                P = np.array([xy[0], xy[1], z])
                lf = swing_lift(p_lift, P, hfn, self.p["lift"], self.p["fh_lift_max"], self.p["fh_margin"])
                for su in (0.255, 0.34, 0.425, 0.51, 0.595):  # u = su / 0.85(swing_foot land_at)
                    if su <= s:
                        continue
                    t = (su - s) / max(1e-3, 1.0 - s) * t_rem
                    body = est.v * t + np.array([0.0, 0.0, (self.fh_dz_tgt - self.fh_dz) * (1.0 - math.exp(-t / 0.3))])
                    pB = R.T @ (swing_foot(p_lift, P, su, lf, est.n) - body + self.p["foot_r"] * est.n)
                    if reach_excess(leg, pB, R_MAX) > self.p["fh_apex_tol"]:
                        return False
                hit[0] = True
                return True

            prev = None if sel is None else np.array([c * (sel[0] - b[0]) + sn * (sel[1] - b[1]), -sn * (sel[0] - b[0]) + c * (sel[1] - b[1])])
            kw = dict(side=SIDE[leg], prev_xy=prev, p_lift=p_lift, lift0=self.p["lift"], lift_cap=self.p["fh_lift_cap"], margin=self.p["fh_margin"], unknown_z=unk_z,
                      excess=excess, z_hi=p_lift[2] + self.p["fh_lift_cap"])
            hit, apex = [False], [None, 0]  # apex: (착지만 되는 첫 후보, 경로 검사한 후보 수)
            xy, z = select_foothold(p_nom[:2], hfn, ok_apex if self.p["fh_apex_check"] else ok, fallback_z=p_nom[2], **kw)
            if self.p["fh_apex_check"] and not hit[0]:
                self.fh_stats["apex_miss"] += 1
                if apex[0] is not None:  # 경로까지 되는 후보 없음 → 착지만 되는 후보(블라인드 기본점보다 나음), 다시 훑지 않음
                    xy, z = apex[0]
            lift = swing_lift(p_lift, np.array([xy[0], xy[1], z]), hfn, self.p["lift"], self.p["fh_lift_max"], self.p["fh_margin"])
            sel = self.fh_sel[i] = (b[0] + c * xy[0] - sn * xy[1], b[1] + sn * xy[0] + c * xy[1], z - e, lift, float(xy[1] - p_nom[1]))
            self.fh_stats["shift"].append(float(np.hypot(*(xy - p_nom[:2]))))
            unk = float(np.isnan(hfn(xy + FOOT)).mean())
            self.fh_stats["d"].append((*(xy - p_nom[:2]), calls[0] - 1, unk))  # 진단: 앞뒤·좌우 이동(부호), 도달 검사 탈락 수, 착지 원판 미관측 비율
            self.fh_stats["lift"] = max(self.fh_stats["lift"], lift)
        dx, dy = sel[0] - b[0], sel[1] - b[1]
        p_land = np.array([c * dx + sn * dy, -sn * dx + c * dy, sel[2] + e])
        if s >= self.p["fh_lock_s"]:
            self._fh_lateral(i, leg, p_land, p_nom, sel, s, r_max, R, est, hfn, p_lift)
        return p_land, sel[3], (R_MAX if p_land[2] < p_lift[2] - 0.005 else r_max)  # 내림 착지는 다리 끝까지(아래로 0.8 → 2.4 cm)

    def _fh_lateral(self, i, leg, p_land, p_nom, sel, s, r_max, R, est, hfn, p_lift) -> None:
        """잠근 뒤 측방만 조건부 재조정(p_land[1]을 제자리에서 바꿈): 착지 시각 측방 오차 예측(lateral_error) > fh_unlock_y 또는
        |vy| > fh_unlock_vy면 그 스윙의 y만 Raibert(p_nom y + 잠금 때 선택 이동)를 틱당 fh_unlock_step씩 따라간다. x·z·lift는 잠근 값
        (계단 단 앞 후퇴·lift 유지). 옮길 자리의 관측 지형이 잠근 착지 z와 fh_reach_tol 넘게 다르거나 착지 시각 몸체에서 도달 못 하면 그 틱은 보류."""
        vy = float(est.v[1])
        self.fh_iy[i] += vy * self.ctrl_dt
        if not self.fh_trk[i]:
            t_sw = (1.0 - self.gait.duty) / self.gait.hz
            if abs(lateral_error(self.fh_iy[i], vy, s, t_sw)) <= self.p["fh_unlock_y"] and abs(vy) <= self.p["fh_unlock_vy"]:
                return
            self.fh_trk[i], self.fh_yg[i] = True, float(p_land[1])
            self.fh_stats["unlock"] += 1
            self.fh_stats["unlock_vy"] = max(self.fh_stats["unlock_vy"], abs(vy))
        step = self.p["fh_unlock_step"]
        y_new = self.fh_yg[i] + float(np.clip(p_nom[1] + sel[4] - self.fh_yg[i], -step, step))
        zf = hfn(np.array([p_land[0], y_new]) + FOOT)
        terrain_ok = not np.isfinite(zf).any() or abs(float(np.nanmax(zf)) - p_land[2]) <= self.p["fh_reach_tol"]
        t_rem = self.gait.t_remaining(i)  # 착지 시각 몸체 — 선택 때 ok()와 같은 ahead(높이 보정 앞보기 포함)
        ahead = est.v * t_rem + np.array([0.0, 0.0, (self.fh_dz_tgt - self.fh_dz) * (1.0 - math.exp(-t_rem / 0.3))])
        pB = R.T @ (np.array([p_land[0], y_new, p_land[2]]) - ahead + self.p["foot_r"] * est.n)
        rm = R_MAX if p_land[2] < p_lift[2] - 0.005 else r_max
        if terrain_ok and reach_excess(leg, pB, rm) <= self.p["fh_reach_tol"] and ik_clamped(leg, pB, rm)[0] is not None:
            self.fh_yg[i] = y_new
        else:
            self.fh_yg[i] -= vy * self.ctrl_dt  # 보류 = 그 자리(월드) 유지 — G 목표는 몸체가 간 만큼 반대로
        p_land[1] = self.fh_yg[i]

    def _fh_diag(self) -> str:
        """status 진단: 직전 1 s 착지점 선택의 평균 앞뒤/좌우 이동 mm·도달 탈락 수, 몸체 x(스폰 기준)/y m·yaw°."""
        d = np.array(self.fh_stats["d"]) if self.fh_stats["d"] else np.zeros((1, 4))
        x, y, psi = self.odom_pose if self.odom_pose is not None else (0.0, 0.0, 0.0)
        x0 = (self.fh_x0 or SLOPE_ENTRY) - SLOPE_ENTRY
        out = f"{d[:, 0].mean() * 1000:+.0f}/{d[:, 1].mean() * 1000:+.0f}/{d[:, 2].mean():.1f}/{d[:, 3].mean():.2f} pose={x - x0:.2f}/{y:.2f}/{math.degrees(psi):+.0f}"
        if self.fh_lidar:  # 라이다 지도 셀 수 / 나이 s
            n = int(np.isfinite(self.fh_cells.g).sum()) if self.fh_cells is not None else 0
            out += f" map={n}/{self._now() - self.fh_map_stamp if self.fh_map_stamp is not None else -1:.2f}"
        return out

    # ---- 1 kHz: 관절 상태 저장(토크는 joint_servo) ----
    def _joint_cb(self, msg: JointState) -> None:
        pos, vel = dict(zip(msg.name, msg.position)), dict(zip(msg.name, msg.velocity))
        if any(j not in pos for j in JOINTS):
            return
        self.q = np.array([pos[j] for j in JOINTS])
        self.qd = np.array([vel.get(j, 0.0) for j in JOINTS])
        now = self._now()
        self.joint_stamp = now
        wall = time.monotonic()
        if self.j_wall is not None:
            self.jgap_max = max(self.jgap_max, wall - self.j_wall)
        self.j_wall = wall
        lat = now - (msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
        self.jlat_max = max(self.jlat_max, lat)
        self.jlat_all.append(lat)
        if self.t0 is None:
            self.t0 = now
        self._check_mode()

    # ---- 200 Hz: 추정 → gait → (50 Hz) MPC → τ_ff ----
    def _imu_cb(self, msg: Imu) -> None:
        self._imu_step(msg)
        self._send_cmd()

    def _send_cmd(self) -> None:
        """서보 명령 발행(200 Hz, 기동·hold·주행 모든 모드). 진단용 스윙 PD 요구 토크(tau_sw)도 같은 식으로 추정."""
        if self.q is None or self.t0 is None or self.yielding:
            return  # yielding: fall_mode:=joint 전도 중 /walk/joint_cmd는 fall_recovery 차례
        now = self._now()
        t = now - self.t0
        lam = blend(t) if self.mode == "run" else 0.0
        q_des, kp, kd, tau_ff = joint_command(
            self.mode, lam, t, self.stance, self.q_sw, self.tau_ff, self.p["kp_swing"], self.p["kd_swing"], self.p["kd_stance"]
        )
        self.cmd_pub.publish(Float64MultiArray(data=pack_cmd(now, q_des, kp, kd, tau_ff)))
        sw = (kp > 0) & ~np.repeat(self.stance, 3) if lam >= 1.0 and self.mode == "run" else np.zeros(12, bool)
        if sw.any():
            self.tau_sw_max = max(self.tau_sw_max, float(np.abs(kp[sw] * (q_des[sw] - self.q[sw]) - kd[sw] * self.qd[sw]).max()))

    def _servo_cb(self, msg: Float64MultiArray) -> None:
        self.servo, self.servo_stamp = list(msg.data), self._now()

    def _imu_step(self, msg: Imu) -> None:
        now = self._now()
        self.imu_stamp = now
        if self.q is None or self.t0 is None:
            return
        dt = 0.005 if self.last_imu is None else min(0.02, max(1e-4, now - self.last_imu))
        self.ctrl_dt = dt
        self.last_imu = now
        o = msg.orientation
        R = yaw_aligned(Rotation.from_quat([o.x, o.y, o.z, o.w]).as_matrix())
        self.tilt_deg = math.degrees(math.acos(max(-1.0, min(1.0, R[2, 2]))))
        self.tilt_f += (self.tilt_deg - self.tilt_f) * dt / 0.3
        self.pitch_f += (math.degrees(math.asin(max(-1.0, min(1.0, -R[2, 0])))) - self.pitch_f) * dt / 0.3
        w_B = np.array([msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z])
        if self.mode == "hold":
            self._hold_tick(now, self._age(self.joint_stamp))
        if self.mode != "run" or now - self.t0 < STANDUP_S:
            self._check_mode()
            return
        # 명령 램프(0.3 s) — 블렌딩 끝나기 전엔 0
        fresh = self.cmd_stamp is not None and now - self.cmd_stamp <= self.p["cmd_timeout"]
        want_v, want_w = self.cmd if fresh and blend(now - self.t0) >= 1.0 else (0.0, 0.0)
        mode_before, sw_before = self.gait.mode, self.gait.switches  # 정지 중 request()의 즉시 전환도 로그에 남게 여기서 잡음
        if self.p["gait_mode"] == "auto":  # 판정은 클램프·램프 전 명령 — 램프 중 v_cmd면 출발·정지마다 저속을 스침
            if abs(want_v) > 1e-3:
                self.v_sign = math.copysign(1.0, want_v)
            slope = slope_signal(self.p["gait_slope_dir"], self.n_f, self.pitch_f, self.v_sign)
            # 발 디딤 우회는 지형 성질 — down이어도 오르막 연속 경사면에서 켜지게 any 신호로 따로(any면 slope_on과 같음)
            self.fh_slope_on = auto_flags(self.fh_slope_on, False, slope_signal("any", self.n_f, self.pitch_f, self.v_sign), 0.0, 0.0,
                                          self.p["gait_slope_enter_deg"], self.p["gait_slope_exit_deg"])[0]
            raw_on, self.slow_on = auto_flags(
                self.slope_on, self.slow_on, slope, want_v, want_w,
                self.p["gait_slope_enter_deg"], self.p["gait_slope_exit_deg"], self.p["gait_slow_enter"], self.p["gait_slow_exit"],
            )
            self.slope_on, self.slope_below = debounce_off(self.slope_on, raw_on, self.slope_below, dt, self.p["gait_slope_exit_hold_s"])
            self.gait.request(auto_mode(self.slope_on, self.slow_on))
        want_v = max(-self.p["v_max"], min(self.p["v_max"], want_v))
        if "crawl" in (self.gait.mode, self.gait.pending):
            want_v = max(-self.p["crawl_v_max"], min(self.p["crawl_v_max"], want_v))
        want_w = max(-self.p["w_max"], min(self.p["w_max"], want_w))
        self.v_cmd += (want_v - self.v_cmd) * dt / 0.3
        self.w_cmd += (want_w - self.w_cmd) * dt / 0.3
        want_active = abs(want_v) + abs(want_w) > 1e-3 or abs(self.v_cmd) + abs(self.w_cmd) > 0.02
        self.gait.tick(dt, want_active)
        if self.gait.switches != sw_before or self.gait.mode != mode_before:
            self.get_logger().info(
                f"gait {mode_before}→{self.gait.mode} sw={self.gait.switches} v_cmd={self.v_cmd:.2f} want_v={want_v:.2f} "
                f"slope={self.slope_on} slow={self.slow_on} tilt_f={self.tilt_f:.1f} pitch_f={self.pitch_f:.1f}",
                throttle_duration_sec=0.2,
            )
        target = self.p["height_walk"] if self.gait.active else self.p["height"]
        self.h_ref += (target - self.h_ref) * dt / 0.3  # 0.3 s 램프 — 정지/보행 목표 높이가 달라 급변하면 점프
        contact = self.gait.contact()
        trust = self.gait.trusted()
        trust = trust if trust.any() else contact
        # 첫 틱은 plane_pts 없이 접촉점 ≥3개가 필요해 trust로 좁히면 안 됨(memory.p is None일 때만 contact)
        mask = trust if self.memory.p is not None else contact
        f = None
        try:
            est = estimate(self.q, self.qd, R, w_B, mask, self.p["foot_r"], self.p["com_offset"], plane_pts=self.memory.p)
            if est is not None:
                # 속도는 /odom(시뮬 오도메트리) — 다리 오도메트리는 스케줄 접촉≠실제 접촉일 때 1 m/s까지 튀어 발 메모리 평면을 무너뜨린다(실측). 실기면 상태 추정기로 대체.
                if self.odom_stamp is not None and now - self.odom_stamp <= self.p["odom_timeout"]:
                    v_G = R @ self.odom_v_B
                    # v_z: 정지(gait 비활성)는 다리 오도메트리 클립+저역통과(τ 50 ms) — 높이 감쇠 없으면 정지 중 진동이 자라 점프(실측).
                    # 보행 중은 0 — 발 교대 틱 스파이크(≈1 m/s)가 저역통과를 거쳐도 50 ms짜리 '상승'으로 남아 QP가 지지력을 끊음(실측 2/4 전도)
                    self.vz_f += (float(np.clip(est.v[2], -0.5, 0.5)) - self.vz_f) * dt / 0.05
                    v_G[2] = 0.0 if self.gait.active else self.vz_f
                    est = est._replace(v=v_G)
                if est.n[2] < 0.87:  # 법선이 중력에서 30°+ 이탈 → 발 메모리 평면 붕괴(실측). 판정은 저역통과 전 원시 n 기준
                    self.memory.reset(est.p)
                    self.history.clear()
                    self.stats["plane_reset"] += 1
                    self.get_logger().warning(f"발 메모리 평면 리셋: n={est.n.round(3).tolist()}", throttle_duration_sec=1.0)
                # 법선 저역통과 τ 0.3 s — 불량 발 점 하나로 평면이 10~20° 꺾이면 rpy 가중 50이 몸체를 실제로 굴려
                # 전도(덤프 실측); 경사 전이는 0.3 s면 충분
                self.n_f = est.n if self.n_f is None else (self.n_f + (est.n - self.n_f) * dt / 0.3)
                self.n_f = self.n_f / np.linalg.norm(self.n_f)
                est = est._replace(n=self.n_f, R_des=terrain_frame(self.n_f))
                # 운동학 접촉 판정: 조기 착지만 본다. 공중 판정은 하지 않는다 — 평면이 같은 발들로 추정돼 몸체가 기울면
                # 실제로 닿은 발이 h>15 mm로 보여 힘이 끊기고 붕괴(실측)
                h = np.zeros(4)
                sensor = self.p["contact_source"] == "sensor"
                touching = sensor_touching(self.touch_stamp, now, self.p["contact_hold"])
                touch_before = self.prev_touch
                if self.gait.active:  # 계측: 센서 착지 순간의 스케줄 대비 지연·스윙 전반 긁힘
                    for i in np.flatnonzero(touching & ~self.prev_touch):
                        d = touchdown_delay(self.gait.leg_phase(i), self.gait.duty, self.gait.hz)
                        if d is None:
                            self.stats["scuff"] += 1
                        else:
                            self.td.append(d)
                            if self.land_tgt is not None:
                                self.land_err.append(float((est.p[i] - self.land_tgt[i]) @ est.n))
                    if sensor:  # 지지 시작 30 ms 지나도 센서 미접촉(늦은 착지 — 힘 토크가 허공 발을 내리는 중)
                        for i in range(4):
                            t_st = self.gait.leg_phase(i) / self.gait.hz
                            if self.gait.leg_phase(i) < self.gait.duty and 0.03 <= t_st < 0.03 + dt and not touching[i]:
                                self.stats["late"] += 1
                self.prev_touch = touching
                if self.memory.p is not None:
                    o = self.memory.p.mean(axis=0)
                    h = (est.p - o) @ est.n
                    for i in range(4):
                        s = swing_s(self.gait.leg_phase(i), self.gait.duty) if self.gait.active else None
                        if not contact[i] and s is not None and s > 0.5 and (touching[i] if sensor else h[i] < self.p["touch_h"]):
                            contact[i] = True  # 조기 착지: 스윙 PD가 지면을 밀지 않게 즉시 지지로
                            self.stats["early"] += 1
                # jgap = walk_node 관절 콜백 간격(서보 아님), tau_sw = _send_cmd 추정치(덤프 열 이름 유지)
                # 스윙 발 튐 진단: 현재 관절 목표 q_sw의 발 높이(평면 기준)·추종 오차, 한 틱(5 ms) 6 mm 넘는 높이 변화는 이벤트로 기록(정상 스윙 ≈1.8 mm)
                o_d = self.memory.p.mean(axis=0) if self.memory.p is not None else np.zeros(3)
                h_tgt = np.array([(R @ foot_pos(leg, self.q_sw[3 * i : 3 * i + 3]) - self.p["foot_r"] * est.n - o_d) @ est.n for i, leg in enumerate(LEGS)])
                swing = ~contact if self.gait.active else np.zeros(4, bool)
                qerr = float(max((np.abs(self.q_sw[3 * i : 3 * i + 3] - self.q[3 * i : 3 * i + 3]).max() for i in np.flatnonzero(swing)), default=0.0))
                diag = (round(self.jlat_max * 1000, 1), round(self.jgap_max * 1000, 1), round(self.tau_sw_max, 1), round(qerr, 3))
                if self.h_prev is not None:
                    for i in np.flatnonzero(swing & (np.abs(h - self.h_prev) > 0.006)):
                        self.stats["hjump"] += 1
                        self.get_logger().warning(
                            f"hjump {LEGS[i]} s={swing_s(self.gait.leg_phase(i), self.gait.duty) or -1:.2f} dh={(h[i] - self.h_prev[i]) * 1000:+.0f}mm "
                            f"dh_tgt={(h_tgt[i] - self.h_tgt_prev[i]) * 1000:+.0f}mm qerr={qerr:.3f} jlat={diag[0]}ms jgap={diag[1]}ms tau_sw={diag[2]}"
                        )
                self.h_prev, self.h_tgt_prev = h.copy(), h_tgt
                self.jlat_max = self.jgap_max = self.tau_sw_max = 0.0
                # 진단 덤프용 프레임 기록(hold 진입 시에만 파일로 씀) — est·contact·h 확정 직후
                self.dbg.append((
                    now - self.t0, self.gait.phase, int(self.gait.active), *contact.astype(int), *self.gait.contact().astype(int),
                    *np.round(h, 4),
                    *[(-1.0 if (s := swing_s(self.gait.leg_phase(i), self.gait.duty)) is None else round(s, 3)) for i in range(4)],
                    round(self.tilt_deg, 2), round(float(self.stats["sum_fz"]), 1), *np.round(est.v[:2], 3),
                    round(float(np.abs(self.tau_ff).max()), 2), *np.round(est.n, 3),
                    *np.round(h_tgt, 4), *diag, *np.round(self.anc, 4),
                ))
                # 발 메모리 입력 클립: 스케줄 접촉 발이 실제론 공중일 때 다리 오도메트리 v_est가 튀어 메모리를 오염시킴(실측)
                v_clip = np.clip(est.v, -(self.p["v_max"] + 0.3), self.p["v_max"] + 0.3)
                wz_clip = float(np.clip((R @ w_B)[2], -(self.p["w_max"] + 0.5), self.p["w_max"] + 0.5))
                self.stats["v_est_max"] = max(self.stats["v_est_max"], float(np.linalg.norm(est.v[:2])))
                v_mem = v_clip.copy()
                if self.anchor_on and self.gait.active:
                    v_mem[2] = slope_vz(est.n, v_mem)  # 경사 추종 이동(⑤-1): 보행 중 v_z 0이면 20°·0.3 m/s에서 1.3 s에 14 cm 어긋남
                p_mem = self.memory.update(est.p, contact, v_mem, wz_clip, dt)
                if self.anchor_on:
                    self.history.update(v_mem, wz_clip, dt)
                    lifted = self.stance & ~contact & (touch_before | touching)  # 센서로 닿아 있던 발의 이륙만(허공 착지점 오염 방지)
                    if lifted.any():
                        self.history.push(p_mem[lifted])
                if self.land_tgt is not None:
                    self.land_tgt = transport(self.land_tgt, v_mem, wz_clip, dt)
                v_ref = self.p["v_gain"] * self.v_cmd
                v_ref_G = v_ref * est.R_des[:, 0]
                fh = None
                if self.fh_on:
                    fr = self._fh_frame(now)
                    if fr is not None:
                        b, psi = fr
                        h_course = self._fh_height(b, psi)
                        # 앵커: 지도를 발 기억 평균에 맞춰 올리고 내림 → 지도는 상대 높이만 준다. 절대 높이(odom z)를 쓰면 발 기억과
                        # 1~5 cm 어긋나 평지에서도 몸체 보정이 −33 mm까지 감(Docker 스모크). 평지면 착지 z·몸체 높이가 블라인드와 같다
                        # 미관측 셀(라이다)은 발 밑 지도 평균 = 지금 발 높이의 평지로 본다(그 셀에선 블라인드와 같음)
                        h_feet = h_course(p_mem[:, :2])
                        known = np.isfinite(h_feet)
                        fr = fr if known.any() else None
                        if fr is not None and self.fh_lidar and abs(anchor_residual(p_mem[known, 2], h_feet[known], self.odom_z)) > self.p["fh_anchor_tol"]:
                            fr = None  # 지도 오염(전도·기립 중 셀) — 블라인드. 지도가 새로 쌓이면 돌아온다
                            self.fh_stats["anchor_bad"] += 1
                    if fr is not None and self.p["gait_mode"] == "auto":  # 연속 경사면이면 블라인드(지형 평면 투영 + crawl)에 맡김
                        self.fh_bypass = slope_bypass(self.fh_bypass, self.fh_slope_on, plane_stats(PLANE_XY, h_course(PLANE_XY)))
                        self.fh_stats["ticks"] += 1
                        self.fh_stats["bypass"] += int(self.fh_bypass)
                        fr = None if self.fh_bypass else fr
                    if fr is not None:
                        e = float((p_mem[known, 2] - h_feet[known]).mean())
                        fill = float(h_feet[known].mean())
                        hfn = lambda xy: h_course(xy) + e  # noqa: E731  미관측 NaN 유지 — 착지 후보는 미관측 비율만큼 비용
                        unk_z = fill + e
                        fh = lambda i, leg, pl, pn, s, rm: self._foothold(i, leg, pl, pn, s, rm, R, est, hfn, b, psi, e, unk_z)  # noqa: E731
                        # 몸체 기준 높이: 4 hip 밑 지형 평균 − 발 밑 지형 평균(τ 0.3 s) — 내림에서 다리가 아래 단에 닿게(R_MAX 여유 2.4 cm뿐)
                        hips = np.array([[HIP[lg][0], HIP[lg][1] + SIDE[lg] * HIP_Y, 0.0] for lg in LEGS]) @ R.T
                        # 4 hip 평균 유지, 미관측 hip은 NEAR(0.25 m) 안 관측 최솟값(없으면 그 발 기억 z) — unk_z(뒷발 윗단 평균)로 채우면 내림
                        # fh_dz +16 mm(네이티브 I r1), 미관측 hip을 빼면 앞 hip이 그림자일 때 뒷 hip 높이로 고정돼 내림 중 몸체를 +27 mm 듦(L r1)
                        zh = hfn(hips[:, :2])
                        for k in np.flatnonzero(~np.isfinite(zh)):
                            zn = hfn(hips[k, :2] + NEAR)
                            zh[k] = float(zn[np.isfinite(zn)].min()) if np.isfinite(zn).any() else float(p_mem[k, 2])
                        z_hips = float(zh.mean())
                        # 앞보기(오름만): τ 0.3 s 필터가 늦어 앞발이 단 앞면을 지날 때 몸체가 아직 안 올라 있음 → 무릎 천장(몸체 높이와 1:1)에 걸림
                        # 관측 셀만(앞·지금 둘 다 유한한 hip) — 그림자를 unk_z(뒷발 윗단 평균)로 채우면 내림에서도 몸체를 올림
                        dz_a = hfn(hips[:, :2] + est.v[:2] * 0.3) - hfn(hips[:, :2])
                        dz_a = dz_a[np.isfinite(dz_a)]
                        z_hips += float(np.clip(dz_a.mean(), 0.0, self.p["fh_dz_ahead"])) if len(dz_a) else 0.0
                        self.fh_dbg = (e, z_hips, float(p_mem[:, 2].mean()))
                        self.fh_dz_tgt = float(np.clip(z_hips - p_mem[:, 2].mean(), -self.p["fh_dz_max"], self.p["fh_dz_max"]))
                    else:
                        self.fh_dz_tgt = 0.0  # 지도 없음·낡음 → 블라인드, 몸체 보정도 0으로
                    self.fh_dz += (self.fh_dz_tgt - self.fh_dz) * dt / 0.3
                self.q_sw, p_land, fails, clamps, detail, self.anc = swing_targets(
                    self.gait, est, R, v_ref_G, self.w_cmd, p_mem, self.p["foot_r"], self.p["lift"], self.p["k_raibert"], self.p["step_max"], self.q_sw, contact,
                    r_max=reach(self.p["swing_knee_min"]), history=self.history if self.anchor_on else None, fh=fh,
                )
                swinging = np.array([self.gait.active and swing_s(self.gait.leg_phase(i), self.gait.duty) is not None for i in range(4)])
                self.fh_sel = [sel if sw else None for sel, sw in zip(self.fh_sel, swinging & ~contact)]
                self.stats["anchor_try"] += int(swinging.sum())
                self.stats["anchor_hit"] += int((~np.isnan(self.anc)).sum())
                self.land_tgt = np.where(swinging[:, None], p_land, p_land if self.land_tgt is None else self.land_tgt)
                if fails:
                    self.get_logger().warning(f"IK 실패: {detail}", throttle_duration_sec=0.5)
                self.ik_fail_run = self.ik_fail_run + 1 if fails else 0
                self.stats["ik_fail"] += fails
                self.stats["ik_clamp"] += clamps
                # 접촉이 바뀐 틱은 즉시 풀어 새 지지 발에 τ_ff를 준다 — 주기 대기(≤20 ms) 동안 4발 피드포워드 0 지지 공백이 생겨 간헐 전도(덤프 실측)
                changed = not np.array_equal(contact, self.stance)
                # 이륙한 발의 τ_ff는 즉시 0 (다음 MPC까지 기다리지 않음)
                self.stance = contact
                self.tau_ff = self.tau_ff * np.repeat(contact, 3)
                self.imu_count += 1
                if self.imu_count % MPC_EVERY == 0 or changed:
                    if changed and self.imu_count % MPC_EVERY != 0:
                        self.stats["mpc_extra"] += 1
                    f = self._solve(est, R, w_B, p_mem, p_land, contact)
                else:
                    f = self.f_prev
        except Exception as e:
            self.get_logger().warning(f"MPC 경로 예외: {e}", throttle_duration_sec=1.0)
        if f is None:
            # 실패 해를 이어 써야 QP 연속 실패가 50 ms hold로 이어진다(이전엔 f_prev가 실패를 덮음)
            self.f_prev = None
            self.stats["fail"] += 1
            self.mpc_fail_since = self.mpc_fail_since or now
        else:
            self.mpc_fail_since = None
            self.f_prev = f
        self._check_mode()

    f_prev = None

    def _solve(self, est, R, w_B, p_mem, p_land, contact):
        N, dt = self.p["horizon"], self.p["mpc_dt"]
        self.mpc.set_weights(self.p["q_weights_walk"] if self.gait.active else self.p["q_weights"])
        x0 = state(R, est.x, w_B, est.v)
        # 정지: 발 중심 앵커(크리프 방지, 실측 3 mm/s) / 보행: 현재 CoM(순수 속도 추종 — 발 중심 앵커는 o가 몸체 뒤에 있어 22 N 뒤로 당겨 속도 60%에서 평형, 실측)
        h = self.h_ref + self.fh_dz  # fh_dz: 발 디딤 지형 보정(꺼져 있으면 0)
        p0 = est.x if self.gait.active else com_target(est.n, h, self.p["com_shift"])
        v_ref = self.p["v_gain"] * self.v_cmd
        X_ref = reference(p0, v_ref, self.w_cmd, est.R_des, est.n, h, N, dt)
        sched = self.gait.schedule(N, dt)
        sched[0] = contact  # k=0는 실제(운동학) 접촉 — 스케줄과 어긋나면 지지 발에 힘이 안 가고(τ_ff는 접촉 발에만) 전환 틱마다 지지 공백(덤프 실측)
        c_com = R @ np.asarray(self.p["com_offset"], float)
        feet = np.where(contact[:, None], p_mem, p_land)  # ponytail: 지평 안 발 위치는 현재 접촉점 또는 착지점 하나로 고정
        disp = np.cumsum(X_ref[:, 9:12] * dt, axis=0)  # 실제 CoM에서 참조 속도로 예측한 k스텝 변위 — 참조 '위치' 오차를 레버암에 넣으면 그 오차×Σf_z만큼 가짜 모멘트가 생겨 몸체가 기운다(실측 8 cm → 7.6°)
        r = np.array([feet - c_com - disp[k] for k in range(N)])
        f = self.mpc.solve(x0, X_ref, r, sched, est.n, R)
        self.stats["qp_ms"].append(self.mpc.last_ms)
        del self.stats["qp_ms"][:-200]
        if f is None:
            return None
        self.stats["sum_fz"] = float(f[2::3].sum())
        f_B = (R.T @ f.reshape(4, 3).T).T
        n_B = R.T @ est.n
        tau = np.zeros(12)
        for i, leg in enumerate(LEGS):
            if contact[i]:
                tau[3 * i : 3 * i + 3] = -contact_jacobian(leg, self.q[3 * i : 3 * i + 3], self.p["foot_r"], n_B).T @ f_B[i]
        self.tau_ff = tau
        return f

    def _check_mode(self) -> None:
        if self.mode == "hold":
            return
        fail_s = 0.0 if self.mpc_fail_since is None else self._now() - self.mpc_fail_since
        if supervise(fail_s, self.tilt_deg, self._age(self.imu_stamp), self._age(self.joint_stamp)) == "hold" or self.ik_fail_run > IK_FAIL_HOLD:
            self.mode = "hold"
            self.hold_cause = walk_hold_cause(fail_s, self.tilt_deg, self._age(self.imu_stamp), self._age(self.joint_stamp), self.ik_fail_run)
            self.release.reset()
            self.tau_ff = np.zeros(12)
            self.get_logger().warning(
                f"hold: mpc_fail_s={fail_s:.2f} tilt={self.tilt_deg:.1f} imu_age={self._age(self.imu_stamp):.2f} "
                f"joint_age={self._age(self.joint_stamp):.2f} ik_fail_run={self.ik_fail_run}"
            )
            path = f"{self.p['dump_dir']}/walk_dump_{int(self._now())}.csv"
            with open(path, "w", newline="") as f:
                w = csv.writer(f)
                w.writerow(
                    ["t", "phase", "active", "c_FL", "c_FR", "c_RL", "c_RR", "s_FL", "s_FR", "s_RL", "s_RR",
                     "h_FL", "h_FR", "h_RL", "h_RR", "sw_FL", "sw_FR", "sw_RL", "sw_RR", "tilt", "sum_fz",
                     "vx", "vy", "tau_max", "nx", "ny", "nz",
                     "ht_FL", "ht_FR", "ht_RL", "ht_RR", "jlat_ms", "jgap_ms", "tau_sw", "qerr", "anc_FL", "anc_FR", "anc_RL", "anc_RR"]
                )
                w.writerows(self.dbg)
            self.get_logger().warning(f"덤프: {path}")

    def _status(self) -> None:
        s = self.servo or [0.0] * 7
        if self.t0 is not None and self._now() - self.t0 > 3.0 and (self.servo_stamp is None or self._now() - self.servo_stamp > 1.5):
            self.get_logger().warning("joint_servo status 없음 — 서보가 떠 있는지 확인(토크 없음)", throttle_duration_sec=5.0)
        ms = self.stats["qp_ms"][-200:]
        self.get_logger().info(
            f"status mode={self.mode} qp_ms={np.mean(ms) if ms else 0:.2f}/{np.percentile(ms, 99) if ms else 0:.2f} "
            f"fail={self.stats['fail']} sat={int(self.servo[0]) if self.servo else 0} sum_fz={self.stats['sum_fz']:.1f} sum_fn=0.0 sum_ft=0.0 "
            f"calf_min={min(self.q[2::3]) if self.q is not None else 0:.3f} tilt={self.tilt_deg:.2f} "
            f"ik_fail={self.stats['ik_fail']} ik_clamp={self.stats['ik_clamp']} phase={self.gait.phase:.2f} active={int(self.gait.active)} "
            f"v_cmd={self.v_cmd:.2f} w_cmd={self.w_cmd:.2f} v_est_max={self.stats['v_est_max']:.2f} plane_reset={self.stats['plane_reset']} "
            f"early={self.stats['early']} mpc_extra={self.stats['mpc_extra']} "
            f"touch={''.join(str(int(b)) for b in sensor_touching(self.touch_stamp, self._now(), 1.0))} "
            f"td_ms={td_summary(self.td)} scuff={self.stats['scuff']} hjump={self.stats['hjump']} "
            f"late={self.stats['late']} anchor_hit={self.stats['anchor_hit'] / max(1, self.stats['anchor_try']):.2f} "
            f"land_err_mm={td_summary(self.land_err)} "  # td_summary는 ×1000 — m → mm
            f"jlat_ms={np.median(self.jlat_all or [0]) * 1000:.1f}/{np.percentile(self.jlat_all or [0], 99) * 1000:.1f}"
            f" servo_gap_ms={s[3]:.1f}/{s[4]:.1f}/{s[5]:.1f} servo_stale={int(s[1])} servo_reject={int(s[2])} servo_lat_ms={s[6]:.1f}"
            f" gait={self.gait.mode} gait_sw={self.gait.switches}"
            + (f" fh={np.median(self.fh_stats['shift'] or [0]) * 1000:.0f}/{self.fh_stats['lift'] * 1000:.0f}/{self.fh_dz * 1000:+.0f}"
               f" fh_z={'/'.join(f'{v * 1000:.0f}' for v in self.fh_dbg)}"
               f" fh_d={self._fh_diag()} apex_miss={self.fh_stats['apex_miss']} fh_byp={self.fh_stats['bypass'] / max(1, self.fh_stats['ticks']):.2f} fh_anchor_bad={self.fh_stats['anchor_bad']} fh_unlock={self.fh_stats['unlock']}/{self.fh_stats['unlock_vy']:.2f}"
               if self.fh_on else "")  # 선택 이동 중앙값 mm / lift 최대 mm / 몸체 보정 mm, fh_z = 앵커 / hip 밑 지형(G) / 발 기억 평균(G) mm
        )
        self.fh_stats["lift"] = 0.0
        self.fh_stats["d"] = []
        self.fh_stats["bypass"] = self.fh_stats["ticks"] = 0
        self.stats["v_est_max"] = 0.0
        self.jlat_all = []


def main(args=None) -> None:
    rclpy.init(args=args)
    node = WalkNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
