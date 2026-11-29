"""로드맵 6 오라클 단계: 코스 높이·착지점 선택·스윙 lift·옵트인 모델 변환."""
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest

import mpc_controller.leg_kinematics as K
from mpc_controller.foothold import lift_need, select_foothold, swing_lift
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
    need = max((h - h * uu) / math.sin(math.pi * uu) + margin for uu in u if uu * 0.1 + 0.02 >= edge)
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
