import numpy as np
import pytest

from mpc_controller.gait import (
    CRAWL_OFFSETS, Gait, OFFSETS, auto_flags, auto_mode, debounce_off, contact_at, crossed_boundary, crossed_half, enter_phase, raibert, slope_signal, swing_foot,
    swing_s,
)

Z = np.array([0.0, 0.0, 1.0])
O = np.array([0.0, 0.0, -0.3])


def test_contact_at_diagonal_pairs():
    assert np.array_equal(OFFSETS, [0.0, 0.5, 0.5, 0.0])  # FL FR RL RR
    assert np.array_equal(contact_at(0.1, 0.5), [True, False, False, True])
    assert np.array_equal(contact_at(0.6, 0.5), [False, True, True, False])
    assert contact_at(0.3, 1.0).all()


def test_swing_s():
    assert swing_s(0.2, 0.5) is None and swing_s(0.5, 0.5) == 0.0 and swing_s(0.75, 0.5) == pytest.approx(0.5)


def test_crossed_half():
    assert crossed_half(0.45, 0.55) and crossed_half(0.95, 0.02) and not crossed_half(0.1, 0.2) and not crossed_half(0.6, 0.9)


def test_gait_inactive_is_all_stance_and_stops_only_at_boundary():
    g = Gait(3.0, 0.5)
    assert g.contact().all() and g.schedule(5, 0.03).all() and not g.active
    g.tick(0.005, True)
    assert g.active and g.phase == pytest.approx(0.015)
    g.tick(0.1, False)  # 0.015 → 0.315: 경계 안 지남 → 계속
    assert g.active
    g.tick(0.1, False)  # 0.315 → 0.615: 0.5 지남 → 정지, 위상 0.5로 스냅
    assert not g.active and g.phase == pytest.approx(0.5) and g.contact().all()
    g.tick(0.01, True)
    assert g.active and g.phase == pytest.approx(0.53)


def test_trusted_excludes_stance_edges():
    g = Gait(3.0, 0.5)
    assert g.trusted().all() and not g.active  # 비활성 → 전부 True

    g.tick(0.02, True)  # 위상 0.06 → FL·RR 진행 0.12(<0.15), FR·RL 스윙(진행 >1)
    assert not g.trusted().any()

    g.tick(0.08, True)  # 위상 0.30 → FL·RR 진행 0.6(지지 중간), FR·RL 여전히 스윙
    assert np.array_equal(g.trusted(), [True, False, False, True])


def test_schedule_and_timing():
    g = Gait(3.0, 0.5)
    g.tick(0.1, True)  # phase 0.3
    s = g.schedule(10, 0.03)
    assert s.shape == (10, 4) and np.array_equal(s[0], contact_at(0.3, 0.5))
    assert np.array_equal(s[3], contact_at(0.3 + 3 * 0.09, 0.5))
    assert g.t_stance == pytest.approx(0.5 / 3.0)
    assert g.t_remaining(1) == pytest.approx((1.0 - 0.8) / 3.0)  # FR 위상 0.8 스윙
    assert g.t_remaining(0) == 0.0  # FL 지지


def test_raibert_under_hip_when_still_and_forward_when_moving():
    hip = np.array([0.19, 0.10, 0.0])
    p = raibert(hip, O, Z, np.zeros(3), np.zeros(3), 0.0, 0.05, 0.167, 0.03, 0.12)
    assert np.allclose(p[:2], hip[:2]) and p[2] == pytest.approx(-0.3)
    v = np.array([0.3, 0.0, 0.0])
    p = raibert(hip, O, Z, v, v, 0.0, 0.05, 0.167, 0.03, 0.12)
    assert p[0] == pytest.approx(0.19 + 0.3 * 0.05 + 0.3 * 0.167 / 2) and p[2] == pytest.approx(-0.3)
    p = raibert(hip, O, Z, np.zeros(3), v, 0.0, 0.05, 0.167, 0.03, 0.12)
    assert p[0] < 0.19 + 0.3 * 0.05  # v_est < v_ref → 뒤로 당김


def test_raibert_clamps_and_projects_on_slope():
    hip = np.array([0.19, 0.10, 0.0])
    v = np.array([3.0, 0.0, 0.0])
    p = raibert(hip, O, Z, v, v, 0.0, 0.05, 0.167, 0.03, 0.12)
    assert np.hypot(*(p[:2] - (hip[:2] + v[:2] * 0.05))) == pytest.approx(0.12)
    n = np.array([-np.sin(0.3), 0, np.cos(0.3)])
    p = raibert(hip, O, n, np.zeros(3), np.zeros(3), 0.0, 0.0, 0.167, 0.03, 0.12)
    assert (p - O) @ n == pytest.approx(0.0, abs=1e-12)


def test_raibert_turning_rotates_hip():
    hip = np.array([0.19, 0.10, 0.0])
    p = raibert(hip, O, Z, np.zeros(3), np.zeros(3), 1.0, 0.1, 0.167, 0.03, 0.12)
    exp = np.array([[np.cos(0.1), -np.sin(0.1)], [np.sin(0.1), np.cos(0.1)]]) @ hip[:2]
    assert np.allclose(p[:2], exp)


def test_swing_foot_endpoints_and_apex():
    a, b = np.array([0.0, 0.0, -0.3]), np.array([0.1, 0.0, -0.3])
    assert np.allclose(swing_foot(a, b, 0.0, 0.06, Z), a)
    assert np.allclose(swing_foot(a, b, 0.85, 0.06, Z), b)  # land_at: 정확히 착지
    assert np.allclose(swing_foot(a, b, 1.0, 0.06, Z), b - 0.01 * Z)  # 착지 후 push만큼 눌러 내림
    mid = swing_foot(a, b, 0.425, 0.06, Z)  # land_at의 절반 위상 → 궤적 중간(정점)
    assert mid[0] == pytest.approx(0.05) and mid[2] == pytest.approx(-0.3 + 0.06)
    assert swing_foot(a, b, 0.95, 0.06, Z)[2] < b[2]


def test_raibert_anchor_sets_plane_height():
    hip = np.array([0.19, 0.10, 0.0])
    a = np.array([0.30, 0.0, -0.25])  # 앞발이 5 cm 높은 곳을 밟은 기록
    p = raibert(hip, O, Z, np.zeros(3), np.zeros(3), 0.0, 0.0, 0.167, 0.03, 0.12, anchor=a)
    assert np.allclose(p[:2], hip[:2]) and p[2] == pytest.approx(-0.25)
    n = np.array([-np.sin(0.3), 0, np.cos(0.3)])
    p = raibert(hip, O, n, np.zeros(3), np.zeros(3), 0.0, 0.0, 0.167, 0.03, 0.12, anchor=a)
    assert (p - a) @ n == pytest.approx(0.0, abs=1e-12)
    assert np.allclose(raibert(hip, O, n, np.zeros(3), np.zeros(3), 0.0, 0.0, 0.167, 0.03, 0.12, anchor=None),
                       raibert(hip, O, n, np.zeros(3), np.zeros(3), 0.0, 0.0, 0.167, 0.03, 0.12))


def test_crawl_offsets_lateral_sequence_three_leg_support():
    assert np.array_equal(CRAWL_OFFSETS, [0.5, 0.0, 0.75, 0.25])
    order = [int(np.flatnonzero(~contact_at(p, 0.75, CRAWL_OFFSETS))[0]) for p in (0.1, 0.35, 0.6, 0.85)]
    assert order == [2, 0, 3, 1]  # RL FL RR FR
    assert all(contact_at(p, 0.75, CRAWL_OFFSETS).sum() == 3 for p in np.linspace(0.01, 0.99, 50))


def test_crawl_timing():
    g = Gait(3.0, 0.5, mode="crawl")
    assert g.hz == 1.5 and g.duty == 0.75 and g.t_stance == pytest.approx(0.5)
    assert (1 - g.duty) / g.hz == pytest.approx((1 - 0.5) / 3.0)  # 스윙 167 ms = trot


def test_crossed_boundary_quarter():
    assert crossed_boundary(0.24, 0.26, 4) and crossed_boundary(0.99, 0.01, 4) and not crossed_boundary(0.26, 0.49, 4)


def test_enter_phase_trot_to_crawl_and_back():
    assert enter_phase(0.0, OFFSETS, CRAWL_OFFSETS, 0.75, 4) == pytest.approx(0.75)
    assert enter_phase(0.5, OFFSETS, CRAWL_OFFSETS, 0.75, 4) == pytest.approx(0.25)
    # crawl 0.25 경계: 방금 착지 RL → RL이 즉시 드는 trot 0.0(FR·RL 스윙)을 피해 0.5
    assert enter_phase(0.25, CRAWL_OFFSETS, OFFSETS, 0.5, 2) == pytest.approx(0.5)


def test_request_when_stopped_applies_now():
    g = Gait(3.0, 0.5)
    g.request("crawl")
    assert g.mode == "crawl" and g.pending is None and g.switches == 1


def test_switch_waits_for_boundary():
    g = Gait(3.0, 0.5)
    g.tick(0.05, True)  # phase 0.15
    g.request("crawl")
    assert g.mode == "trot" and g.pending == "crawl"
    g.tick(0.1, True)  # 0.45: 경계 전 → 보류
    assert g.mode == "trot"
    g.tick(0.02, True)  # 0.51: 0.5 경계 지남 → crawl 0.25에서 시작
    assert g.mode == "crawl" and g.pending is None and g.phase == pytest.approx(0.25) and g.active and g.switches == 1


def test_request_same_mode_cancels_pending():
    g = Gait(3.0, 0.5)
    g.tick(0.05, True)
    g.request("crawl")
    g.request("trot")
    assert g.pending is None and g.mode == "trot"


def test_stop_and_switch_same_boundary():
    g = Gait(3.0, 0.5)
    g.tick(0.05, True)
    g.request("crawl")
    g.tick(0.12, False)  # 0.15 → 0.51: 경계에서 전환 + 정지
    assert not g.active and g.mode == "crawl" and g.phase == pytest.approx(0.25) and g.contact().all()


def test_crawl_stops_at_quarter():
    g = Gait(3.0, 0.5, mode="crawl")
    g.tick(0.1, True)  # 0.15
    g.tick(0.1, False)  # 0.30: 0.25 지남 → 정지 스냅
    assert not g.active and g.phase == pytest.approx(0.25)


def test_schedule_predicts_pending_switch():
    g = Gait(3.0, 0.5)
    g.tick(0.15, True)  # 0.45, 경계까지 0.05/3 s
    g.request("crawl")
    s = g.schedule(10, 0.03)
    assert np.array_equal(s[0], contact_at(0.45, 0.5))
    t = 0.09 - 0.05 / 3.0  # k=3 시각의 경계 이후 경과
    assert np.array_equal(s[3], contact_at(0.25 + t * 1.5, 0.75, CRAWL_OFFSETS))


def test_auto_flags_hysteresis():
    assert auto_flags(False, False, 6.5, 0.3, 0.0) == (True, False)
    assert auto_flags(True, False, 4.0, 0.3, 0.0) == (True, False)  # exit 3.5 위 → 유지
    assert auto_flags(True, False, 3.0, 0.3, 0.0) == (False, False)
    assert auto_flags(False, False, 0.0, 0.12, 0.0) == (False, True)
    assert auto_flags(False, True, 0.0, 0.20, 0.0) == (False, True)  # exit 0.22 밑 → 유지
    assert auto_flags(False, True, 0.0, 0.25, 0.0) == (False, False)
    assert auto_flags(False, False, 0.0, 0.0, 0.5) == (False, False)  # 회전 0.4·0.5 = 0.2 ≥ 0.15
    assert auto_mode(False, True) == "crawl" and auto_mode(False, False) == "trot"


def test_auto_flags_zero_holds_slow():
    assert auto_flags(False, True, 0.0, 0.0, 0.0) == (False, True)
    assert auto_flags(False, False, 0.0, 0.0, 0.0) == (False, False)


def test_slope_signal_any_is_unsigned_max():
    n = np.array([np.sin(np.radians(20)), 0.0, np.cos(np.radians(20))])
    assert slope_signal("any", n, -15.0, 1.0) == pytest.approx(20.0)
    assert slope_signal("any", -n * [1, 1, -1], 0.0, -1.0) == pytest.approx(20.0)  # 오르막도 20
    assert slope_signal("any", None, -7.0, 1.0) == pytest.approx(7.0)  # 법선 없으면 |pitch|
    assert slope_signal("any", np.array([0.0, 0.0, 1.0]), 0.5, 1.0) == pytest.approx(0.5)  # 평지 옆 밀기: 롤은 입력이 아님


def test_slope_signal_down_is_descent_along_travel():
    down = np.array([np.sin(np.radians(20)), 0.0, np.cos(np.radians(20))])  # G 프레임 n_x > 0 = 전진 방향 내리막
    up = down * [-1, 1, 1]
    assert slope_signal("down", down, 0.0, 1.0) == pytest.approx(20.0)
    assert slope_signal("down", up, -18.0, 1.0) == pytest.approx(-18.0)  # 오르막: 법선·몸체 모두 음수
    assert slope_signal("down", up, 0.0, -1.0) == pytest.approx(20.0)  # 후진이면 반대
    assert slope_signal("down", up, 8.0, 1.0) == pytest.approx(8.0)  # 몸체가 내리막 쪽으로 숙임(경사 끝) — 큰 값
    assert slope_signal("down", None, 0.0, 1.0) == 0.0


def test_gait_from_params_keeps_crawl_settings():
    """walk_node 생성·전도 재개(_resume)가 같은 함수로 Gait를 만든다 — 재개 때 trot 기본값으로 돌아가지 않게."""
    from mpc_controller.walk_node import gait_from_params

    p = {"stride_hz": 3.0, "duty": 0.5, "crawl_hz": 1.2, "crawl_duty": 0.8, "gait_mode": "crawl"}
    g = gait_from_params(p)
    assert g.mode == "crawl" and g.hz == 1.2 and g.duty == 0.8 and not g.active
    assert gait_from_params({**p, "gait_mode": "auto"}).mode == "trot"
    assert gait_from_params({**p, "gait_mode": "trot"}).modes["crawl"][:2] == (1.2, 0.8)


def test_debounce_off_needs_hold_before_turning_off():
    on, t = debounce_off(True, False, 0.0, 0.01, 0.3)  # 10 ms 출렁임 — crawl 유지
    assert on and t == pytest.approx(0.01)
    on, t = debounce_off(on, True, t, 0.01, 0.3)  # 다시 문턱 위 → 타이머 리셋
    assert on and t == 0.0
    for _ in range(29):
        on, t = debounce_off(on, False, t, 0.01, 0.3)
    assert on
    on, t = debounce_off(on, False, t, 0.0101, 0.3)
    assert not on
    assert debounce_off(False, True, 0.0, 0.01, 0.3) == (True, 0.0)  # 켜기는 바로
