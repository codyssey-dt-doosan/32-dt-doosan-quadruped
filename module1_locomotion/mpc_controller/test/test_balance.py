import math
import sys
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("osqp")

from mpc_controller.balance_node import KD_RUN, KD_START, KP_START, blend, gains, joint_torque, q_startup, supervise
from mpc_controller.leg_kinematics import Q_NOM

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))


def test_blend_is_zero_then_smooth_then_one():
    assert blend(0.0) == 0.0 and blend(1.99) == 0.0 and blend(3.0) == 1.0 and blend(10.0) == 1.0
    assert blend(2.5) == pytest.approx(0.5)
    ts = np.linspace(1.9, 3.1, 200)
    assert np.all(np.diff([blend(t) for t in ts]) >= -1e-12)  # 단조


def test_gains_go_from_start_to_run():
    assert gains(0.0) == (KP_START, KD_START) and gains(1.0) == (0.0, KD_RUN)
    assert gains(0.5) == pytest.approx((KP_START / 2, (KD_START + KD_RUN) / 2))


def test_q_startup_ramps_straight_to_nominal():
    assert np.allclose(q_startup(0.0), 0.0)
    assert np.allclose(q_startup(1.0), np.array(Q_NOM * 4) / 2)
    assert np.allclose(q_startup(2.0), Q_NOM * 4) and np.allclose(q_startup(50.0), Q_NOM * 4)


def test_torque_blend_is_continuous_and_clipped():
    q, qd = np.array(Q_NOM * 4), np.zeros(12)
    tau_ff = np.full(12, 5.0)
    t0 = joint_torque(0.0, *gains(0.0), q, q, qd, tau_ff)
    t1 = joint_torque(1e-6, *gains(1e-6), q, q, qd, tau_ff)
    assert np.allclose(t0, 0.0) and np.allclose(t1, 0.0, atol=1e-3)
    assert np.allclose(joint_torque(1.0, *gains(1.0), q, q, qd, tau_ff), 5.0)
    assert np.all(np.abs(joint_torque(1.0, 0.0, 0.0, q, q, qd, np.full(12, 99.0))) <= 30.0)


def test_feedforward_torque_virtual_work_sign():
    """τ_ff = −Jᵀf: 지면힘의 가상일 + 관절 토크의 가상일 = 0 (스파이크 실측 부호와 같은 규약)."""
    from mpc_controller.leg_kinematics import jacobian

    rng = np.random.default_rng(2)
    J = jacobian("FL", Q_NOM)
    f, dq = rng.normal(size=3), rng.normal(size=3) * 1e-3
    tau_ff = -J.T @ f
    assert abs(f @ (J @ dq) + tau_ff @ dq) < 1e-12
    assert np.allclose(-J.T @ np.zeros(3), 0.0)
    up = -J.T @ np.array([0.0, 0.0, 32.3])
    assert up[2] > 0 and abs(up[1]) < 0.1  # 기립: calf +2.5 N·m, thigh ≈ 0 (스파이크)


def test_log_stats_parses_status_line(tmp_path):
    from balance_metrics import log_stats  # scripts/ 경로는 conftest 없이 sys.path에 추가

    p = tmp_path / "x.log"
    p.write_text(
        "[INFO] status mode=run qp_ms=0.31/0.80 fail=0 sat=0 sum_fz=129.1 sum_fn=125.0 sum_ft=-33.5 calf_min=-1.351 "
        "tilt=15.02\n"
    )
    st = log_stats(str(p))
    assert st["mode"] == "run" and st["qp_ms"] == 0.31 and st["sum_fn"] == 125.0 and st["hold"] == 0
    assert st["calf_min"] == -1.351


def test_supervise():
    assert supervise(0.0, 1.0, 0.01, 0.001) == "run"
    assert supervise(0.04, 1.0, 0.01, 0.001) == "run"  # 50 ms까지는 직전 f 유지
    assert supervise(0.06, 1.0, 0.01, 0.001) == "hold"
    assert supervise(0.0, 46.0, 0.01, 0.001) == "hold"
    assert supervise(0.0, 1.0, 0.2, 0.001) == "hold"
    assert supervise(0.0, 1.0, 0.01, 0.2) == "hold"


def test_gz_unpause_returns_error_string_when_gz_missing(monkeypatch):
    from mpc_controller import balance_node

    monkeypatch.setattr(balance_node.subprocess, "run", lambda *a, **k: (_ for _ in ()).throw(OSError("no gz")))
    assert "no gz" in balance_node.gz_unpause("corridor")


def test_walk_metrics_velocity_track_and_log(tmp_path):
    from walk_metrics import log_stats, velocity_track

    rows = [(0.3 * t, 0.0, 0.3, 1.0, 0.0, 0.0, {}, t) for t in np.arange(0, 10, 0.1)]  # +x 0.3 m/s, yaw 0
    m = velocity_track(rows, 0.3, 0.0, after=2.0)
    assert m["v_meas"] == pytest.approx(0.3, abs=1e-6) and m["w_meas"] == pytest.approx(0.0, abs=1e-6)
    # z_std: 80개 동일값 0.3의 분산 계산도 이 환경(파이썬 3.11) 부동소수 누적합이 정확히 24.0이 아니어서(24.000000000000036)
    # 결과가 정확히 0.0이 아니라 ~4.4e-16으로 나온다 — 브리프의 `== 0.0`은 부동소수 노이즈를 못 견뎌 근사로 고침(진짜 결함 시엔 여전히 실패)
    assert m["err_v"] == pytest.approx(0.0, abs=1e-6) and m["tilt_max"] == 1.0 and m["z_std"] == pytest.approx(0.0, abs=1e-9)
    rows = [(0.0, 0.0, 0.3, 0.0, 0.0, math.degrees(0.5 * t), {}, t) for t in np.arange(0, 10, 0.1)]
    assert velocity_track(rows, 0.0, 0.5, after=2.0)["w_meas"] == pytest.approx(0.5, abs=1e-6)

    p = tmp_path / "walk.log"
    p.write_text(
        "[INFO] status mode=run qp_ms=1.7/2.3 fail=3 sat=0 sum_fz=134.8 sum_fn=0.0 sum_ft=0.0 calf_min=-1.124 "
        "tilt=0.24 ik_fail=0 ik_clamp=5 phase=0.96 active=1 v_cmd=0.30 w_cmd=0.00 v_est_max=0.41\n"
    )
    st = log_stats(str(p))
    assert st["ik_fail"] == 0 and st["ik_clamp"] == 5 and st["active"] == 1 and st["hold"] == 0


def test_walk_metrics_push_track():
    """걷는 중 밀기: 밀기 시점 y 대비 최대 횡 이탈·전체 최대 기울기·clear 후 settle초 뒤 속도 오차."""
    from walk_metrics import push_ok, push_track

    rows = [(0.3 * t, 0.05 if t >= 5.0 else 0.0, 0.3, 8.0 if 5.4 < t < 5.6 else 1.0, 0.0, 0.0, {}, t) for t in np.arange(0, 15, 0.1)]
    m = push_track(rows, 0.3, t_push=5.0, push_s=0.5)
    assert m["y_exc"] == pytest.approx(0.05, abs=1e-9) and m["tilt_all"] == 8.0
    assert m["err_v_after"] == pytest.approx(0.0, abs=1e-6)
    assert push_ok(m) and not push_ok({**m, "tilt_all": 12.0}) and not push_ok({**m, "err_v_after": 0.2})


def test_swing_targets_reachable_on_slope():
    """스펙 §7: 15° 오르막·v 0.3·height 0.32에서 스윙 발 IK 목표가 관절 한계 안(실패 0). 보행 중 접촉 침투로 1.5 cm 가라앉아도(z −0.325) 도달."""
    from scipy.spatial.transform import Rotation

    from mpc_controller.body_estimate import estimate
    from mpc_controller.gait import Gait
    from mpc_controller.leg_kinematics import HIP, HIP_Y, SIDE
    from mpc_controller.leg_kinematics import ik as leg_ik
    from mpc_controller.legged_model import LEGS
    from mpc_controller.walk_node import swing_targets

    zero12 = np.zeros(12)
    q12 = np.concatenate([leg_ik(leg, [HIP[leg][0], HIP[leg][1] + SIDE[leg] * HIP_Y, -0.34]) for leg in LEGS])
    R = Rotation.from_euler("y", -math.radians(15)).as_matrix()  # 오르막 지형 평행(코 들기)
    e = estimate(q12, zero12, R, np.zeros(3), (True,) * 4, 0.02, [0.0, 0.0, -0.04])
    g = Gait(3.0, 0.5)
    g.tick(0.25, True)  # 위상 0.75 → FL·RR 스윙 중간
    q_sw, p_land, fails, _, _, _ = swing_targets(g, e, R, 0.3 * e.R_des[:, 0], 0.0, e.p, 0.02, 0.025, 0.03, 0.08, q12, g.contact())
    assert fails == 0 and not np.allclose(q_sw[:3], q12[:3]) and np.allclose(q_sw[3:6], q12[3:6])
    assert p_land[0][0] > e.p[0][0]  # 전진 → 앞 착지

    q12_sunk = np.concatenate([leg_ik(leg, [HIP[leg][0], HIP[leg][1] + SIDE[leg] * HIP_Y, -0.325]) for leg in LEGS])
    e_sunk = estimate(q12_sunk, zero12, R, np.zeros(3), (True,) * 4, 0.02, [0.0, 0.0, -0.04])
    _, _, fails_sunk, _, _, _ = swing_targets(g, e_sunk, R, 0.3 * e_sunk.R_des[:, 0], 0.0, e_sunk.p, 0.02, 0.025, 0.03, 0.08, q12_sunk, g.contact())
    assert fails_sunk == 0

    # 5차 실측 진단: lift 0.15(도달 불가)는 이제 hold 대신 ik_clamped가 흡수 — fails 0·clamps > 0이어야 한다
    _, _, fails_bad, clamps_bad, _, _ = swing_targets(g, e, R, 0.3 * e.R_des[:, 0], 0.0, e.p, 0.02, 0.15, 0.03, 0.08, q12, g.contact())
    assert fails_bad == 0 and clamps_bad > 0


def test_swing_targets_reachable_flat_fast():
    """평지·빠른 이동(v 0.5·w 1.0)에서도 스윙 발 IK 목표가 관절 한계 안(실패 0). 1.5 cm 가라앉아도(z −0.325) 도달."""
    from mpc_controller.body_estimate import estimate
    from mpc_controller.gait import Gait
    from mpc_controller.leg_kinematics import HIP, HIP_Y, SIDE
    from mpc_controller.leg_kinematics import ik as leg_ik
    from mpc_controller.legged_model import LEGS
    from mpc_controller.walk_node import swing_targets

    zero12 = np.zeros(12)
    q12 = np.concatenate([leg_ik(leg, [HIP[leg][0], HIP[leg][1] + SIDE[leg] * HIP_Y, -0.34]) for leg in LEGS])
    R = np.eye(3)
    e = estimate(q12, zero12, R, np.zeros(3), (True,) * 4, 0.02, [0.0, 0.0, -0.04])
    g = Gait(3.0, 0.5)
    g.tick(0.25, True)  # 위상 0.75 → FL·RR 스윙 중간
    _, _, fails, _, _, _ = swing_targets(g, e, R, 0.5 * e.R_des[:, 0], 1.0, e.p, 0.02, 0.025, 0.03, 0.08, q12, g.contact())
    assert fails == 0

    q12_sunk = np.concatenate([leg_ik(leg, [HIP[leg][0], HIP[leg][1] + SIDE[leg] * HIP_Y, -0.325]) for leg in LEGS])
    e_sunk = estimate(q12_sunk, zero12, R, np.zeros(3), (True,) * 4, 0.02, [0.0, 0.0, -0.04])
    _, _, fails_sunk, _, _, _ = swing_targets(g, e_sunk, R, 0.5 * e_sunk.R_des[:, 0], 1.0, e_sunk.p, 0.02, 0.025, 0.03, 0.08, q12_sunk, g.contact())
    assert fails_sunk == 0


def test_swing_targets_land_at_neutral_y_when_still():
    """실측 결함: 착지 기준이 hip 롤 축(y ±0.10)이면 중립 발 위치(y ±0.14)보다 4 cm 안쪽에 착지 → 무릎 과굴곡. 정지(v=w=0)면 착지점이 곧 기준점이어야 한다."""
    from mpc_controller.body_estimate import estimate
    from mpc_controller.gait import Gait
    from mpc_controller.leg_kinematics import HIP, HIP_Y, SIDE
    from mpc_controller.leg_kinematics import ik as leg_ik
    from mpc_controller.legged_model import LEGS
    from mpc_controller.walk_node import swing_targets

    zero12 = np.zeros(12)
    q12 = np.concatenate([leg_ik(leg, [HIP[leg][0], HIP[leg][1] + SIDE[leg] * HIP_Y, -0.34]) for leg in LEGS])
    R = np.eye(3)
    e = estimate(q12, zero12, R, np.zeros(3), (True,) * 4, 0.02, [0.0, 0.0, -0.04])
    g = Gait(3.0, 0.5)
    g.tick(0.25, True)  # 위상 0.75 → FL·RR 스윙 중간
    _, p_land, _, _, _, _ = swing_targets(g, e, R, np.zeros(3), 0.0, e.p, 0.02, 0.025, 0.03, 0.08, q12, g.contact())
    assert p_land[0][1] == pytest.approx(0.14, abs=1e-6)
    assert p_land[0][0] == pytest.approx(0.19, abs=1e-6)
    assert p_land[3][1] == pytest.approx(-0.14, abs=1e-6)


def _still_setup():
    from mpc_controller.body_estimate import estimate
    from mpc_controller.gait import Gait
    from mpc_controller.leg_kinematics import HIP, HIP_Y, SIDE
    from mpc_controller.leg_kinematics import ik as leg_ik
    from mpc_controller.legged_model import LEGS

    q12 = np.concatenate([leg_ik(leg, [HIP[leg][0], HIP[leg][1] + SIDE[leg] * HIP_Y, -0.34]) for leg in LEGS])
    e = estimate(q12, np.zeros(12), np.eye(3), np.zeros(3), (True,) * 4, 0.02, [0.0, 0.0, -0.04])
    g = Gait(3.0, 0.5)
    return q12, e, g


def test_swing_targets_uses_history_anchor():
    """⑤-1: 착지 예정 xy 6 cm 안에 밟은 자리 기록이 있으면 그 높이로, 반경 밖이면 현행(평면 o) 그대로."""
    from mpc_controller.body_estimate import StepHistory
    from mpc_controller.walk_node import swing_targets

    q12, e, g = _still_setup()
    g.tick(0.25, True)  # 위상 0.75 → FL(0)·RR(3) 스윙 중간
    o = e.p.mean(axis=0)
    _, base, _, _, _, anc0 = swing_targets(g, e, np.eye(3), np.zeros(3), 0.0, e.p, 0.02, 0.025, 0.03, 0.08, q12, g.contact())
    assert np.isnan(anc0).all()
    h = StepHistory()
    h.push([[0.21, 0.14, o[2] + 0.05]])  # FL 착지점(0.19, 0.14) 2 cm 앞, 5 cm 높음
    _, p_land, _, _, _, anc = swing_targets(g, e, np.eye(3), np.zeros(3), 0.0, e.p, 0.02, 0.025, 0.03, 0.08, q12, g.contact(), history=h)
    assert p_land[0][2] == pytest.approx(o[2] + 0.05) and anc[0] == pytest.approx(0.05)
    assert np.allclose(p_land[3], base[3]) and np.isnan(anc[3])  # RR 근처엔 기록 없음 → 현행
    assert np.isnan(anc[1]) and np.isnan(anc[2])  # 지지 발

    far = StepHistory()
    far.push([[0.30, 0.14, o[2] + 0.05]])  # 11 cm 밖
    _, p_far, _, _, _, anc_far = swing_targets(g, e, np.eye(3), np.zeros(3), 0.0, e.p, 0.02, 0.025, 0.03, 0.08, q12, g.contact(), history=far)
    assert np.allclose(p_far, base) and np.isnan(anc_far).all()


def test_swing_targets_anchor_ignored_when_inactive():
    from mpc_controller.body_estimate import StepHistory
    from mpc_controller.walk_node import swing_targets

    q12, e, g = _still_setup()  # tick 안 함 → 비활성(4발 지지)
    h = StepHistory()
    h.push([[0.19, 0.14, -0.2]])
    q_sw, _, _, _, _, anc = swing_targets(g, e, np.eye(3), np.zeros(3), 0.0, e.p, 0.02, 0.025, 0.03, 0.08, q12, g.contact(), history=h)
    assert np.isnan(anc).all() and np.allclose(q_sw, q12)


def test_window_rows_slices_and_rezeroes():
    """--replay-window: s ≤ t < s+d만 골라 t -= s로 재영점, v·w 값은 보존."""
    from walk_metrics import window_rows

    rows = [(float(t), t * 0.1, t * 0.01) for t in range(6)]  # t=0..5
    out = window_rows(rows, 2.0, 3.0)
    assert len(out) == 3
    for i, (t, v, w) in enumerate(out):
        assert t == pytest.approx(i)
        assert v == pytest.approx((i + 2) * 0.1)
        assert w == pytest.approx((i + 2) * 0.01)


def test_slope_segments_y_drift_only_on_course():
    """기준 3 횡 드리프트: 코스(x0~x3) 안에서 진입 y 대비로만 잰다 — 코스 뒤 계속 걷다 옆으로 간 것은 제외."""
    import math

    from walk_metrics import SPAWN_X, slope_segments

    deg, L = 20.0, 3.0
    x0 = SPAWN_X + 2.0
    x3 = x0 + 2 * L * math.cos(math.radians(deg)) + 2.0
    rows = []
    t = 0.0
    x = SPAWN_X
    while x < x3 + 3.0:  # 코스 뒤 3 m 더
        y = 0.05 + (0.1 if x0 <= x <= x3 else 0.0) * (x - x0) / (x3 - x0)  # 진입 y 0.05, 코스 안 최대 +0.1
        if x > x3:
            y = 1.2  # 코스 뒤 크게 옆으로
        rows.append((x, y, 0.0, 1.0, 0.0, 0.0, 0.0, t))
        x += 0.01
        t += 0.033
    s = slope_segments(rows, deg, L)
    assert s["y_max"] == pytest.approx(1.2)
    assert s["y_drift"] == pytest.approx(0.1, abs=2e-3)
    assert slope_segments(rows[:5], deg, L)["y_drift"] is None  # 코스 도달 전


def test_slope_ok_downhill_threshold_follows_angle():
    """내리막 최대 기울기 문턱 = 지형각 + 5° — 20° 내리막은 지형과 평행해도 ≈20°라 고정 20° 문턱은 통과 불가."""
    from walk_metrics import slope_ok

    def s(down_tilt):
        return {"completed": True, "y_drift": 0.1, "up": {"v": 0.2, "pitch_err": 1.0},
                "down": {"tilt_max": down_tilt, "v_max": 0.3, "pitch_err": -1.0}}

    assert not slope_ok(s(22.0), 15.0) and slope_ok(s(22.0), 20.0)
    assert slope_ok(s(19.0), 15.0)  # 15°는 지금과 같은 20° 문턱


def _course_rows(x_end):
    """x −20 → x_end를 0.01 m·0.033 s 간격으로. 진입 y 0.05, 코스(−18 ~ −14.8) 안 최대 +0.1."""
    rows, t, x = [], 0.0, -20.0
    while x <= x_end:
        y = 0.05 + (0.1 * (x + 18.0) / 3.2 if -18.0 <= x <= -14.8 else 0.0)
        rows.append((x, y, 0.3, 2.0, 0.0, 0.0, {}, t))
        x += 0.01
        t += 0.033
    return rows


def test_course_segments_complete():
    from walk_metrics import course_segments

    c = course_segments(_course_rows(-14.0), 3.2)
    assert c["completed"] is True
    assert c["y_drift"] == pytest.approx(0.1, abs=2e-3)
    assert c["t_course"] == pytest.approx(3.2 / 0.01 * 0.033, rel=0.01) and c["t_course"] > 0
    assert c["v_course"] == pytest.approx(0.01 / 0.033, rel=0.01)


def test_course_segments_incomplete_fails():
    """코스 중간에서 멈춘 실행(전도·hold)은 완주 아님 — PASS 조건 completed가 False, 통과 시간 없음."""
    from walk_metrics import course_segments

    c = course_segments(_course_rows(-16.0), 3.2)
    assert c["completed"] is False and c["t_course"] is None and c["v_course"] is None


def test_course_len():
    from walk_metrics import course_len

    assert course_len("stairs", 3) == pytest.approx(3.2)
    assert course_len("pipes", 5) == pytest.approx(3.4)
    assert course_len("plate", None) == pytest.approx(3.0)
    assert course_len("stairs", None) == course_len("stairs", 3)


def test_replay_errors_stride_window_ignores_trot_sway_and_accel(tmp_path):
    """기준 2: 3 Hz 전후 흔들림은 보폭 창 평균에서 사라지고, 명령 변화 후 0.5 s 창은 채점 안 함."""
    import math

    from walk_metrics import replay_errors

    cmd = tmp_path / "c.csv"
    cmd.write_text("".join(f"{i / 10:.1f},{0.3 if i < 30 else 0.0},0.0\n" for i in range(60)))  # 3 s 전진 → 3 s 정지
    rows = []
    for k in range(1201):  # 200 Hz 6 s, 명령 변화 즉시 반응 + 진폭 1 cm 3 Hz 흔들림
        t = k / 200
        x = 0.3 * min(t, 3.0) + 0.01 * math.sin(2 * math.pi * 3 * t)
        rows.append((x, 0.0, 0.3, 0.0, 0.0, 0.0, None, 100.0 + t))
    e = replay_errors(rows, str(cmd), 100.0)
    assert e["rms_v"] < 0.01 and e["rms_w"] < 1e-9
    assert 10 <= e["n_win"] < 18  # 18창 중 시작·정지 직후 창 제외
    assert e["path_len"] == pytest.approx(0.9, abs=1e-6)


def test_replay_errors_ignores_capture_tail_after_last_command(tmp_path):
    """캡처는 마지막 명령 뒤 여유(로봇은 cmd_timeout으로 정지)까지 이어짐 — 그 구간을 마지막 명령으로 채점하면 안 됨."""
    from walk_metrics import replay_errors

    cmd = tmp_path / "c.csv"
    cmd.write_text("".join(f"{i / 10:.1f},0.3,0.0\n" for i in range(30)))  # 0~2.9 s v 0.3, 이후 명령 없음
    rows = [(0.3 * min(k / 200, 3.0), 0.0, 0.3, 0.0, 0.0, 0.0, None, 100.0 + k / 200) for k in range(1001)]  # 3 s 뒤 정지, 5 s까지
    e = replay_errors(rows, str(cmd), 100.0)
    assert e["rms_v"] < 0.01


def test_sensor_touching_uses_freshness():
    """gz contact 센서는 닿아 있을 때만 발행 — 마지막 수신이 hold 안이면 접촉, None이면 공중."""
    from mpc_controller.walk_node import sensor_touching

    out = sensor_touching([None, 10.0, 9.995, 9.98], 10.0, 0.01)
    assert out.tolist() == [False, True, True, False]



def test_touchdown_delay_sign_and_scuff():
    """지지 구간 착지 = +지연, 스윙 후반 착지 = −(이름), 스윙 전반 접촉 = 긁힘(None). 3 Hz·duty 0.5."""
    from mpc_controller.walk_node import td_summary, touchdown_delay

    assert touchdown_delay(0.069, 0.5, 3.0) == pytest.approx(0.023)
    assert touchdown_delay(0.97, 0.5, 3.0) == pytest.approx(-0.01)
    assert touchdown_delay(0.6, 0.5, 3.0) is None  # s 0.2
    assert td_summary([]) == "-"
    assert td_summary([0.02, 0.023, 0.026]).endswith("/3") and td_summary([0.02, 0.023, 0.026]).startswith("23/")



def test_ik_clamped_respects_knee_margin():
    """r_max = reach(knee)면 도달 밖 목표에서 calf가 −knee로 멈춤(완전히 펴지지 않음). 안쪽 목표는 그대로."""
    from mpc_controller.leg_kinematics import HIP, HIP_Y, L1, L2, SIDE, ik_clamped, reach

    assert reach(0.0) == pytest.approx(L1 + L2)
    far = [HIP["FL"][0], HIP["FL"][1] + SIDE["FL"] * HIP_Y, -0.45]  # 다리 길이 밖, 바로 아래
    q_full, c_full = ik_clamped("FL", far)
    q_marg, c_marg = ik_clamped("FL", far, reach(0.7))
    assert c_full and c_marg
    assert q_full[2] > -0.2  # 기본 상한: 거의 다 펴짐
    assert q_marg[2] == pytest.approx(-0.7, abs=1e-6)
    near = [HIP["FL"][0], HIP["FL"][1] + SIDE["FL"] * HIP_Y, -0.30]
    assert ik_clamped("FL", near, reach(0.7)) == ik_clamped("FL", near)


def _old_joint_tau(mode, t, stance, q_sw, tau_ff, q, qd, kp_sw=120.0, kd_sw=2.0, kd_st=1.0):
    """⑤-3 이전 walk_node._joint_cb 토크 분기(대조 기준)."""
    from mpc_controller.balance_node import TAU_MAX

    lam = blend(t) if mode == "run" else 0.0
    if lam < 1.0 or mode != "run":
        kp, kd = gains(lam)
        q_des = q_startup(t) if mode == "run" else np.array(Q_NOM * 4)
        return joint_torque(lam, kp, kd, q_des, q, qd, tau_ff)
    tau = np.empty(12)
    for i in range(4):
        s = slice(3 * i, 3 * i + 3)
        tau[s] = tau_ff[s] - kd_st * qd[s] if stance[i] else kp_sw * (q_sw[s] - q[s]) - kd_sw * qd[s]
    return np.clip(tau, -TAU_MAX, TAU_MAX)


@pytest.mark.parametrize("mode,t", [("run", 1.0), ("run", 2.5), ("run", 4.0), ("hold", 4.0)])
def test_joint_command_matches_old_torque(mode, t):
    """⑤-3: 서보 명령(joint_command → pack → unpack → servo_torque)이 옛 _joint_cb 토크와 수치 동일."""
    from mpc_controller.joint_servo import pack_cmd, servo_torque, unpack_cmd
    from mpc_controller.walk_node import joint_command

    rng = np.random.default_rng(0)
    q, qd = np.array(Q_NOM * 4) + rng.normal(0, 0.1, 12), rng.normal(0, 1.0, 12)
    q_sw, tau_ff = np.array(Q_NOM * 4) + rng.normal(0, 0.2, 12), rng.normal(0, 8.0, 12)
    stance = np.array([True, False, False, True])
    lam = blend(t) if mode == "run" else 0.0
    cmd = unpack_cmd(pack_cmd(t, *joint_command(mode, lam, t, stance, q_sw, tau_ff, 120.0, 2.0, 1.0)))
    assert np.allclose(servo_torque(cmd, q, qd), _old_joint_tau(mode, t, stance, q_sw, tau_ff, q, qd))


def test_servo_stats_parses_status_lines():
    from walk_metrics import servo_stats

    def line(p99, stale):
        return f"status mode=run qp_ms=1.0/2.0 fail=0 sat=0 servo_gap_ms=1.0/{p99}/9.0 servo_stale={stale} servo_reject=0 servo_lat_ms=0.4"

    lines = [line(50.0, 0)] * 3 + [line(1.2, 0), line(2.6, 0), line(1.9, 1)]
    st = servo_stats(lines)
    assert st == {"servo_gap_p99_max": 2.6, "servo_stale": 1, "servo_reject": 0}
    assert servo_stats(["status mode=run qp_ms=1.0/2.0 fail=0 sat=0"]) == {}
