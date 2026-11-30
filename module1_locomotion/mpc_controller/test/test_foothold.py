"""로드맵 6 오라클 단계: 코스 높이·착지점 선택·스윙 lift·옵트인 모델 변환."""
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest

import mpc_controller.leg_kinematics as K
from mpc_controller.foothold import PLANE_XY, CellMap, anchor_residual, lateral_error, lift_need, plane_stats, select_foothold, slope_bypass, swing_lift
from mpc_controller.legged_model import PIPE_LEAD, STAIR_TREAD, course_height, make_legged_model, stairs_len

REPO = Path(__file__).resolve().parents[3]
GO2 = (REPO / "simulation/models/go2/model.sdf").read_text(encoding="utf-8")
FLAT = lambda xy: np.zeros(len(xy))  # noqa: E731
ALL = lambda xy, z: True  # noqa: E731


def test_course_height_stairs_up_flat_down():
    h, n, x0 = 0.05, 3, 10.0
    L = stairs_len(n)
    xs = [x0 - 0.1, x0 + 0.1, x0 + STAIR_TREAD + 0.1, x0 + 2 * STAIR_TREAD + 0.1, x0 + L / 2, x0 + L - 0.1, x0 + L + 0.1]
    assert course_height(xs, x0, stairs_h=h, stairs_n=n) == pytest.approx([0, h, 2 * h, 3 * h, 3 * h, h, 0])


def test_course_height_pipe_is_circle_section():
    d, x0 = 0.06, 0.0
    xc = x0 + PIPE_LEAD
    z = course_height([xc, xc + 0.015, xc + 0.04], x0, pipes_d=d, pipes_n=1)
    assert z == pytest.approx([d, d / 2 + math.sqrt((d / 2) ** 2 - 0.015**2), 0.0])


def test_select_keeps_nominal_on_flat():
    xy, z = select_foothold(np.array([0.2, 0.15]), FLAT, ALL)
    assert xy == pytest.approx([0.2, 0.15]) and z == pytest.approx(0.0)


def test_select_moves_off_stair_edge_and_lands_on_tread_height():
    edge = 0.30
    step = lambda xy: np.where(np.asarray(xy)[:, 0] >= edge, 0.05, 0.0)  # noqa: E731
    xy, z = select_foothold(np.array([edge + 0.005, 0.0]), step, ALL)
    assert abs(xy[0] - edge) >= 0.03  # 발 원판(0.03)이 모서리에 걸치지 않음
    assert z == pytest.approx(0.05 if xy[0] > edge else 0.0)


def test_select_avoids_pipe_top():
    xc, r = 0.3, 0.04
    pipe = lambda xy: course_height(np.asarray(xy)[:, 0], xc - PIPE_LEAD, pipes_d=2 * r, pipes_n=1)  # noqa: E731
    xy, z = select_foothold(np.array([xc, 0.0]), pipe, ALL)
    assert abs(xy[0] - xc) >= r + 0.03 and z == pytest.approx(0.0)


def _pipe(xc, d):
    return lambda xy: course_height(np.asarray(xy)[:, 0], xc - PIPE_LEAD, pipes_d=d, pipes_n=1)


def test_select_keeps_clearance_from_pipe():
    """발 원판 밖이라도 파이프 2~5 cm 앞뒤 밀착 착지는 피한다(다음 스윙이 파이프 바로 앞에서 이륙 → lift 폭주, Docker 스모크)."""
    xc, d = 0.5, 0.04
    xy, _ = select_foothold(np.array([xc - d / 2 - 0.035, 0.0]), _pipe(xc, d), ALL)
    assert abs(xy[0] - xc) - d / 2 >= 0.06


def test_pipe_0_04_walk_sequence_stays_liftable_and_clear():
    """한 발이 보폭 0.10으로 파이프 0.04에 다가가는 연속 선택(이륙 = 직전 착지): 출발 위치와 무관하게 요구 lift가
    상한(0.065 + 반올림 여유) 안이고 평지 착지는 파이프와 4 cm 이상 떨어진다(lift 비용 + 여유 비용, Docker 스모크 lift 100 mm 포화)."""
    xc, d = 0.6, 0.04
    pipe = _pipe(xc, d)
    for start in np.arange(0.0, 0.10, 0.01):
        p, hip = np.array([start, 0.0, 0.0]), start + 0.05
        for _ in range(10):
            hip += 0.10
            xy, z = select_foothold(np.array([hip, 0.0]), pipe, ALL, p_lift=p)
            assert lift_need(p, np.array([*xy, z]), pipe) + 0.02 <= 0.068
            assert z > 0.005 or abs(xy[0] - xc) - d / 2 >= 0.04
            p = np.array([*xy, z])


def test_lift_need_does_not_shrink_for_diagonal_candidates():
    """발 크기는 진행 방향이 아니라 고정 방위로 본다 — 사선이면 앞쪽 여유가 2 → 1.4 cm로 줄어 옆 후보만 상한 아래로 들어가
    한쪽으로 쏠리던 것(Docker 진단: 단 앞 yaw +19°)."""
    edge, h = 0.10, 0.05
    step = lambda xy: np.where(np.asarray(xy)[:, 0] >= edge, h, 0.0)  # noqa: E731
    p0 = np.array([0.06, 0.0, 0.0])
    straight = lift_need(p0, np.array([0.16, 0.0, h]), step)
    assert lift_need(p0, np.array([0.16, -0.10, h]), step) >= straight - 1e-9


def test_select_ties_go_outward_not_to_minus_y():
    """좌우 대칭 동점이면 그 다리 바깥쪽(side) — 후보 배열 순서(−y 먼저)로 오른쪽만 고르던 것."""
    wall = lambda xy: np.where(np.abs(np.asarray(xy)[:, 1]) < 0.04, 0.05, 0.0)  # noqa: E731  가운데 띠만 높음
    left, _ = select_foothold(np.array([0.2, 0.0]), wall, ALL, side=1.0)
    right, _ = select_foothold(np.array([0.2, 0.0]), wall, ALL, side=-1.0)
    assert left[1] > 0 > right[1]


def test_select_prefers_fore_aft_over_lateral_shift():
    """같은 거리면 앞뒤 이동이 옆 이동보다 싸다(옆 이동은 보폭 좌우 비대칭 → yaw)."""
    dot = lambda xy: np.where(np.hypot(np.asarray(xy)[:, 0] - 0.2, np.asarray(xy)[:, 1]) < 0.035, 0.05, 0.0)  # noqa: E731
    xy, _ = select_foothold(np.array([0.2, 0.0]), dot, ALL)
    assert abs(xy[0] - 0.2) > abs(xy[1])


def test_lift_need_is_unclamped():
    bump = lambda xy: np.where(np.abs(np.asarray(xy)[:, 0] - 0.05) < 0.01, 0.3, 0.0)  # noqa: E731
    assert lift_need(np.zeros(3), np.array([0.1, 0, 0.0]), bump) > 0.25


def test_select_skips_unreachable_and_falls_back_to_nominal():
    near = lambda xy, z: abs(xy[0] - 0.2) > 0.05  # noqa: E731  가장 싼 기본점 근처는 도달 불가
    xy, _ = select_foothold(np.array([0.2, 0.0]), FLAT, near)
    assert abs(xy[0] - 0.2) > 0.05
    xy, z = select_foothold(np.array([0.2, 0.0]), FLAT, lambda xy, z: False)
    assert xy == pytest.approx([0.2, 0.0]) and z == pytest.approx(0.0)


def test_lift_flat_keeps_base():
    assert swing_lift(np.zeros(3), np.array([0.1, 0, 0]), FLAT, 0.025, 0.10, 0.02) == pytest.approx(0.025)


def test_lift_counts_only_excess_over_chord():
    """계단 오름: 현이 이미 착지 높이로 오르므로 lift는 (모서리 − 현)/sin(πu) + 여유 — 단 높이를 이중으로 더하지 않는다."""
    edge, h, margin = 0.08, 0.05, 0.02
    step = lambda xy: np.where(np.asarray(xy)[:, 0] >= edge, h, 0.0)  # noqa: E731
    p0, p1 = np.zeros(3), np.array([0.1, 0.0, h])
    lift = swing_lift(p0, p1, step, 0.025, 0.20, margin)
    u = np.linspace(0.05, 0.95, 19)
    need = max(max(0.0, h - h * uu - 0.004) / max(math.sin(math.pi * uu), 0.4) + margin for uu in u if uu * 0.1 + 0.02 >= edge)
    assert lift == pytest.approx(need, rel=1e-6)
    assert lift < h + margin + 0.03  # 단 높이 + 여유를 현 위에 또 얹지 않음


def test_lift_ignores_foot_memory_vs_map_offset():
    """발 기억 z가 지도 지면보다 5 mm 낮아도(추정 오차) 평지 lift는 기본값 — 현 시작을 지도 높이로 잡는다(Docker 스모크: 평지 lift 39~46 mm)."""
    assert swing_lift(np.array([0, 0, -0.005]), np.array([0.1, 0, 0]), FLAT, 0.025, 0.10, 0.02) == pytest.approx(0.025)


def test_lift_clips_to_max():
    wall = lambda xy: np.full(len(xy), 0.3)  # noqa: E731
    assert swing_lift(np.zeros(3), np.array([0.1, 0, 0]), wall, 0.025, 0.10, 0.02) == pytest.approx(0.10)


def test_model_calf_min_is_opt_in():
    base = ET.fromstring(make_legged_model(GO2)).find("model")
    lows = {j.get("name"): j.find("axis/limit/lower").text for j in base.findall("joint")}
    assert {v for k, v in lows.items() if k.endswith("_calf_joint")} == {"-1.57"}
    m = ET.fromstring(make_legged_model(GO2, calf_min=-2.0)).find("model")
    lows2 = {j.get("name"): j.find("axis/limit/lower").text for j in m.findall("joint")}
    assert {v for k, v in lows2.items() if k.endswith("_calf_joint")} == {"-2.0"}
    assert {k: v for k, v in lows2.items() if not k.endswith("_calf_joint")} == {k: v for k, v in lows.items() if not k.endswith("_calf_joint")}


def test_reach_excess_zero_inside_and_cm_outside():
    hip = np.array([K.HIP["FL"][0], K.HIP["FL"][1] + K.SIDE["FL"] * K.HIP_Y, 0.0])
    assert K.reach_excess("FL", hip + np.array([0.0, 0.0, -0.335])) == 0.0
    assert K.ik_clamped("FL", hip + np.array([0.0, 0.0, -0.335 + 0.055]))[1]  # 들림 5.5 cm: 클램프(상한 4.8)
    assert 0.0 < K.reach_excess("FL", hip + np.array([0.0, 0.0, -0.335 + 0.055])) < 0.01  # 하지만 1 cm 안쪽 → 블라인드처럼 감수
    assert K.reach_excess("FL", hip + np.array([0.0, 0.0, -0.335 + 0.10])) > 0.01


def test_model_odom_3d_is_opt_in():
    find = lambda m: [p for p in m.findall("plugin") if p.get("filename") == "gz-sim-odometry-publisher-system"]  # noqa: E731
    assert find(ET.fromstring(make_legged_model(GO2)).find("model"))[0].find("dimensions") is None
    assert find(ET.fromstring(make_legged_model(GO2, odom_3d=True)).find("model"))[0].find("dimensions").text == "3"


def test_set_calf_min_widens_ik_and_restores():
    hip = np.array([K.HIP["FL"][0], K.HIP["FL"][1] + K.SIDE["FL"] * K.HIP_Y, 0.0])
    high = hip + np.array([0.0, 0.0, -0.335 + 0.07])  # 7 cm 들림: −1.57에선 클램프
    assert K.ik_clamped("FL", high)[1]
    old = K.LIMITS
    try:
        K.set_calf_min(-2.0)
        q, clamped = K.ik_clamped("FL", high)
        assert q is not None and not clamped and q[2] < -1.57
    finally:
        K.set_calf_min(old[2][0])
    assert K.LIMITS == old and K.ik_clamped("FL", high)[1]


def test_cell_map_round_trips_elevation_map_cells():
    """elevation_map.foothold_map 셀 중심 (floor(x/res)+0.5)·res → 같은 셀 높이, 밖·미관측은 NaN."""
    res = 0.025
    cells = np.array([[(10 + 0.5) * res, (-3 + 0.5) * res, 0.05], [(11 + 0.5) * res, (-3 + 0.5) * res, 0.02]])
    m = CellMap(cells, res)
    z = m(np.array([[10.2 * res, -2.9 * res], [11.9 * res, -2.1 * res], [12.5 * res, -2.5 * res], [5.0, 5.0]]))
    assert z[:2] == pytest.approx([0.05, 0.02]) and np.isnan(z[2:]).all()
    assert np.isnan(CellMap(np.zeros((0, 3)), res)(np.zeros((2, 2)))).all()


def test_noise_below_tol_moves_nothing():
    """셀 평균 뒤 남는 라이다 평지 잡음(±2 mm)에는 착지점·lift가 반응하지 않는다 — 비용은 tol 1 cm, lift는 4 mm 바닥값."""
    rng = np.random.default_rng(2)
    noise = lambda xy: rng.uniform(-0.002, 0.002, len(xy))  # noqa: E731
    xy, _ = select_foothold(np.array([0.2, 0.0]), noise, ALL, p_lift=np.array([0.1, 0.0, 0.0]))
    assert xy == pytest.approx([0.2, 0.0])
    assert swing_lift(np.array([0.1, 0.0, 0.0]), np.array([0.2, 0.0, 0.0]), noise, 0.025, 0.10, 0.02) == pytest.approx(0.025)


def test_select_avoids_unknown_cells():
    """미관측(NaN) 원판은 피한다 — 내림 계단 모서리 뒤 그림자를 '발 높이 평지'로 믿고 허공을 디디던 것(네이티브 라이다 계단 전도)."""
    shadow = lambda xy: np.where(np.asarray(xy)[:, 0] > 0.18, np.nan, 0.0)  # noqa: E731
    xy, z = select_foothold(np.array([0.2, 0.0]), shadow, ALL, unknown_z=0.0)
    assert xy[0] + 0.03 <= 0.18 + 1e-9 and z == pytest.approx(0.0)


def test_lift_keeps_small_real_step_excess_near_end():
    """오름 끝(u ≥ 0.8)의 단 초과 2.5~7.5 mm를 잘라내지 않는다 — 1 cm 불연속 절단이면 첫 단에 발이 걸림(오라클 회귀 yaw −13°)."""
    edge, h = 0.105, 0.05  # 발 앞면(+0.02)이 u ≥ 0.85에서 모서리에 닿음 → 남는 초과 7.5 mm(< 1 cm)
    step = lambda xy: np.where(np.asarray(xy)[:, 0] >= edge, h, 0.0)  # noqa: E731
    need = lift_need(np.zeros(3), np.array([0.1, 0.0, h]), step)
    assert need == pytest.approx((0.05 * 0.15 - 0.004) / 0.454, rel=0.05)


def test_lift_end_noise_is_bounded_by_sin_floor():
    """끝점 근처 6 mm 잡음 턱: /sin(0.05π)=6.4배로 불던 것을 sin 하한 0.4로 제한."""
    bump = lambda xy: np.where(np.asarray(xy)[:, 0] < 0.006, 0.006, 0.0)  # noqa: E731
    assert lift_need(np.array([0.0, 0, 0.0]), np.array([0.1, 0, 0]), bump) <= (0.006 - 0.004) / 0.4 + 1e-9


def test_select_falls_back_to_blind_height():
    """도달 후보가 없으면 착지 z는 지도 최댓값이 아니라 블라인드 높이(fallback_z) — 벽(46 cm)을 착지 높이로 써 IK 실패 hold(라이다 계단)."""
    wall = lambda xy: np.full(len(xy), 0.46)  # noqa: E731
    xy, z = select_foothold(np.array([0.2, 0.0]), wall, lambda a, b: False, fallback_z=-0.36)
    assert xy == pytest.approx([0.2, 0.0]) and z == pytest.approx(-0.36)


def test_lift_ignores_unobserved_path_cells():
    """미관측 경로는 장애물 아님(그림자는 내림 모서리 뒤에만 생김) — unknown_z(발 평균 +104 mm)로 채우면 내림 lift 70 상한(네이티브 L)."""
    gap = lambda xy: np.where(np.abs(np.asarray(xy)[:, 0] - 0.05) < 0.01, np.nan, 0.0)  # noqa: E731
    assert swing_lift(np.zeros(3), np.array([0.1, 0, 0]), gap, 0.025, 0.10, 0.02) == pytest.approx(0.025)


def test_lift_keeps_observed_edge_when_some_ring_points_unobserved():
    """발 둘레 5점 중 일부만 NaN이어도 관측된 모서리 높이는 남는다(np.max면 NaN이 전부 지움)."""
    def step(xy):
        xy = np.asarray(xy)
        return np.where(xy[:, 1] > 0.015, np.nan, np.where((xy[:, 0] > 0.08) & (xy[:, 0] < 0.12), 0.05, 0.0))

    need = lift_need(np.zeros(3), np.array([0.2, 0.0, 0.0]), step)
    assert np.isfinite(need) and need > 0.04


def test_lift_from_shadowed_takeoff_uses_foot_memory_height():
    """그림자 안에 착지했던 발의 다음 이륙: 이륙점 지도 높이 NaN → p_lift z(발 기억). 아랫단으로 내려가는 경로는 lift 기본."""
    desc = lambda xy: np.where(np.asarray(xy)[:, 0] < 0.30, np.nan, 0.0)  # noqa: E731  이륙점·경로 대부분 미관측
    need = lift_need(np.array([0.2, 0.0, 0.05]), np.array([0.4, 0.0, 0.0]), desc)
    assert need == pytest.approx(0.0)


def test_select_all_unobserved_disk_uses_min_within_near_radius():
    """그림자 폭 32 cm(계단 0.05)·40~45 cm(0.08·0.10) — 원판 전부 미관측이면 반경 0.25 m 안 관측 최솟값(아랫단)."""
    def desc(xy):
        x = np.asarray(xy)[:, 0]
        return np.where(x < 0.20, 0.10, np.where(x < 0.62, np.nan, 0.0))  # 윗단 | 그림자 42 cm | 아랫단

    mid = lambda xy, z: 0.39 <= xy[0] <= 0.43  # noqa: E731  그림자 한가운데만 도달
    xy, z = select_foothold(np.array([0.41, 0.0]), desc, mid, unknown_z=0.10)
    assert z == pytest.approx(0.0)


def test_select_candidates_beyond_shadow_not_rejected_by_filled_lift():
    """그림자 너머 관측 아랫단 후보: lift 평가에 unknown_z로 채운 지도를 쓰면 그림자가 +100 mm 벽이 되어 w_over로 탈락."""
    def desc(xy):
        x = np.asarray(xy)[:, 0]
        return np.where(x < 0.20, 0.05, np.where(x < 0.30, np.nan, 0.0))  # 관측 첫 단 | 그림자 | 바닥

    # unknown_z 0.10 = 뒷발이 아직 윗단(0.15)에 있어 섞인 발 평균. 채운 지도면 0.28 → 그림자 앞 모서리 0.18로 물러나고,
    # 0.33 → 그림자를 벽으로 봐 0.43까지 밀렸다
    lift = np.array([0.12, 0.0, 0.05])
    xy, z = select_foothold(np.array([0.28, 0.0]), desc, ALL, unknown_z=0.10, p_lift=lift)
    assert z == pytest.approx(0.0) and 0.30 <= xy[0] <= 0.36
    xy, z = select_foothold(np.array([0.33, 0.0]), desc, ALL, unknown_z=0.10, p_lift=lift)
    assert z == pytest.approx(0.0) and xy[0] == pytest.approx(0.33)


def test_select_backs_away_from_riser_inside_clear_plateau():
    """고원(앞면에서 3.1~6 cm, CLEAR 높이차 일정) 안 후보만 남아도 앞면에서 먼 쪽 — 붙으면 다음 스윙이 무릎 천장에 걸림(네이티브 J r3)."""
    edge = 0.24
    step = lambda xy: np.where(np.asarray(xy)[:, 0] >= edge, 0.05, 0.0)  # noqa: E731
    plateau = lambda xy, z: z < 0.01 and xy[0] > edge - 0.065  # noqa: E731  고원 밖 바닥·단 위는 도달 불가
    nom, lift = np.array([edge - 0.035, 0.0]), np.array([edge - 0.18, 0.0, 0.0])  # 고원 안 후보: 앞면 −3.5·−6 cm(2.5 cm 격자)
    xy, z = select_foothold(nom, step, plateau, p_lift=lift)
    assert z == pytest.approx(0.0) and xy[0] == pytest.approx(edge - 0.06)
    xy0, _ = select_foothold(nom, step, plateau, p_lift=lift, w_wall=0.0)
    assert xy0[0] == pytest.approx(edge - 0.035)  # 기울기 없으면 앞면에 붙음(회귀 기준)


def test_select_descent_shadow_cell_does_not_lift_landing_to_upper_step():
    """내림 그림자(NaN) 셀이 발 원판에 하나만 걸려도 unknown_z(뒷발 윗단 높이)로 채워 zmax가 허공이 되던 것 — 관측 셀로만(네이티브 I r1 +103 mm)."""
    def desc(xy):
        x = np.asarray(xy)[:, 0]
        return np.where(x < 0.20, 0.10, np.where(x < 0.26, np.nan, 0.0))  # 윗단 | 그림자 | 아랫단

    near = lambda xy, z: 0.26 <= xy[0] <= 0.30  # noqa: E731  그림자 걸친 후보만 도달
    xy, z = select_foothold(np.array([0.28, 0.0]), desc, near, unknown_z=0.10, p_lift=np.array([0.15, 0.0, 0.10]))
    assert z == pytest.approx(0.0)
    blind = lambda xy, z: 0.21 <= xy[0] <= 0.25  # noqa: E731  발 원판 전부 그림자 → 주변 관측 최솟값(아랫단)
    xy, z = select_foothold(np.array([0.23, 0.0]), desc, blind, unknown_z=0.10)
    assert z == pytest.approx(0.0)


def test_select_floor_landing_backs_off_riser_into_safe_takeoff_zone():
    """바닥 착지만 될 때 단 앞 3 cm 기본점 → −7.5~−11 cm(다음 스윙 꼭짓점 통과 구역, calf −1.57) — CLEAR(+6 cm)만으론 −8 cm 근처가 무비용."""
    edge = 0.24
    step = lambda xy: np.where(np.asarray(xy)[:, 0] >= edge, 0.05, 0.0)  # noqa: E731
    xy, z = select_foothold(np.array([edge - 0.03, 0.0]), step, lambda xy, z: z < 0.01, p_lift=np.array([edge - 0.2, 0.0, 0.0]))
    assert z == pytest.approx(0.0) and edge - 0.11 <= xy[0] <= edge - 0.075


def test_wall_probe_ignores_upper_step_behind_on_descent():
    """내림 디딤면: 뒤(−x) 윗단 벽에는 반응하지 않음 — 앞 탐침만."""
    edge = 0.24
    down = lambda xy: np.where(np.asarray(xy)[:, 0] < edge, 0.05, 0.0)  # noqa: E731  뒤가 높음
    nom = np.array([edge + 0.10, 0.0])
    xy, _ = select_foothold(nom, down, ALL)
    xy0, _ = select_foothold(nom, down, ALL, w_wall=0.0)
    assert xy == pytest.approx(xy0)


def test_select_all_rejected_uses_least_excess_candidate_not_far_nominal():
    """후보 전원 도달 탈락(내림 tilt 30°·v 0.79로 기본점이 +0.6 m 앞, 네이티브 M B r2) — 먼 기본점·기울어진 평면 외삽 z(−53 mm)
    대신 도달 초과가 가장 작은 후보. 몸에서 가까울수록(−x) 초과가 작다고 둔다."""
    excess = lambda xy, z: 0.02 + max(0.0, xy[0] - 0.38)  # noqa: E731  전부 tol(1 cm) 밖
    xy, z = select_foothold(np.array([0.48, 0.0]), FLAT, lambda xy, z: False, fallback_z=-0.053, excess=excess, z_hi=0.065)
    assert xy[0] == pytest.approx(0.38) and z == pytest.approx(0.0)  # 후보 격자 2.5 cm — 가장 뒤 −0.10


def test_select_fallback_z_clipped_to_observed_ground():
    """초과 비교도 못 하는 폴백(excess 없음·전부 IK 불가): z는 기본점 발 원판 관측 높이로 — 땅속 외삽·벽 높이 차단."""
    xy, z = select_foothold(np.array([0.48, 0.0]), FLAT, lambda xy, z: False, fallback_z=-0.053, z_hi=0.065)
    assert xy == pytest.approx([0.48, 0.0]) and z == pytest.approx(0.0)
    wall = lambda xy: np.full(len(xy), 0.46)  # noqa: E731
    _, z = select_foothold(np.array([0.48, 0.0]), wall, lambda xy, z: False, fallback_z=0.0, z_hi=0.065)
    assert z == pytest.approx(0.065)
    inf = lambda xy, z: math.inf  # noqa: E731  IK 불가 = 무한
    xy, _ = select_foothold(np.array([0.48, 0.0]), FLAT, lambda xy, z: False, fallback_z=0.0, excess=inf, z_hi=0.065)
    assert xy == pytest.approx([0.48, 0.0])


# ---- 연속 경사면 우회(gait_mode:=auto + foothold) ----
X = PLANE_XY[:, 0]


def _stairs(phase, sign=1.0):
    return sign * 0.05 * np.floor((X - phase) / STAIR_TREAD)


def test_slope_bypass_on_uniform_15deg_with_cell_noise():
    z = math.tan(math.radians(15)) * X + np.random.default_rng(0).uniform(-0.004, 0.004, len(X))
    st = plane_stats(PLANE_XY, z)
    assert st[0] == pytest.approx(15.0, abs=0.3) and st[1] < 0.0075
    assert slope_bypass(False, True, st)
    assert not slope_bypass(False, False, st)  # auto 경사 판정이 꺼져 있으면 우회 안 함


@pytest.mark.parametrize("phase", np.linspace(0.0, STAIR_TREAD, 13))
def test_slope_bypass_off_on_stairs_up_any_phase(phase):
    st = plane_stats(PLANE_XY, _stairs(phase))
    assert st[1] > 0.0115  # 이론 0.05/√12 ≈ 1.44 cm, 창 위상별 1.34~1.48 cm
    assert not slope_bypass(True, True, st)  # 이미 켜져 있어도 이탈 문턱 위


@pytest.mark.parametrize("phase", (0.0, 0.1, 0.2))
def test_slope_bypass_off_on_stairs_down_shadow(phase):
    z = _stairs(phase, -1.0)
    z[X > 0.10] = np.nan  # 내림 그림자: 앞 단 미관측, 뒤 높은 단만
    assert not slope_bypass(True, True, plane_stats(PLANE_XY, z))


def test_slope_bypass_off_when_one_tread_observed():
    z = np.where((X > -0.05) & (X < 0.22), 0.10, np.nan)  # 한 디딤면만 — 잔차 0이지만 평면 경사 0°·x 폭 부족
    st = plane_stats(PLANE_XY, z)
    assert st[0] == pytest.approx(0.0) and st[1] == pytest.approx(0.0)
    assert not slope_bypass(False, True, st)
    tilted = np.where((X > -0.05) & (X < 0.22), 0.3 * X, np.nan)  # 폭이 모자라면 기울어도 근거 부족
    assert not slope_bypass(False, True, plane_stats(PLANE_XY, tilted))


def test_slope_bypass_hysteresis():
    st = (10.0, 0.009, 400, 0.8)  # RMS 진입 0.0075 < 0.009 < 이탈 0.0115
    assert not slope_bypass(False, True, st) and slope_bypass(True, True, st)
    assert not slope_bypass(True, True, (3.0, 0.002, 400, 0.8))  # 경사 < 이탈 3.5°
    assert not slope_bypass(True, True, None)


def test_anchor_residual_is_altitude_free_and_flags_polluted_map():
    feet_g = np.full(4, -0.336)  # 발 기억 z(몸체 원점 기준), 몸체 0.336 m 위
    assert anchor_residual(feet_g, np.zeros(4), 0.336) == pytest.approx(0.0)
    top = 3.0 * math.tan(math.radians(15))  # 15° 3 m 꼭대기 지면 0.80 m: e 자체는 −1.14 m지만 잔차는 0
    assert anchor_residual(feet_g, np.full(4, top), top + 0.336) == pytest.approx(0.0)
    assert abs(anchor_residual(feet_g, np.full(4, 1.04), 0.336)) > 0.15  # 기립 뒤 발밑 셀 +1 m 오염(i_fall90_A_r2 e −1377 mm)


def test_lateral_error_grows_with_side_drift_after_lock():
    t_sw = 0.5 / 3.0
    assert lateral_error(0.0, 0.0, 0.5, t_sw) == 0.0  # 정상 보행: 측방 이동 없음
    e = lateral_error(0.03, 0.38, 0.6, t_sw)  # 밀기 첫 쌍: 잠금 뒤 3 cm + 남은 스윙 vy 0.38
    assert e == pytest.approx(-0.03 - 0.38 * 0.25 * t_sw) and abs(e) > 0.02
    assert lateral_error(0.01, 0.2, 0.95, t_sw) == pytest.approx(-0.01)  # 착지 예정 뒤엔 남은 이동 0
