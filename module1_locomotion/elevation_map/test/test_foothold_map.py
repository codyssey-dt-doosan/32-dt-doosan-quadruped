"""로드맵 6 B: 라이다 누적 발 디딤 지도(odom 프레임 세계 고정 격자)."""
import math

import numpy as np
import pytest

from elevation_map.foothold_map import RollingHeightMap, fill_holes, tipped
from elevation_map.traversability import _rot_level

LIDAR = np.array([0.15, 0.0, 0.20])


def to_sensor(world_pts, body, roll, pitch, yaw):
    """세계 점 → 센서 프레임(시험용 역변환)."""
    c, s = math.cos(yaw), math.sin(yaw)
    R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]]) @ _rot_level(roll, pitch)
    return (np.asarray(world_pts, float) - body) @ R - LIDAR


def ground_ring(x0, y0, z=0.0, r=(0.8, 1.6), n=400):
    rng = np.random.default_rng(0)
    a, d = rng.uniform(-math.pi, math.pi, n), rng.uniform(*r, n)
    return np.column_stack([x0 + d * np.cos(a), y0 + d * np.sin(a), np.full(n, z)])


@pytest.mark.parametrize("roll,pitch,yaw", [(0, 0, 0), (0, 0, math.pi / 2), (0.05, 0.17, 0.4), (-0.1, -0.2, -2.0)])
def test_ground_points_land_at_world_height_zero(roll, pitch, yaw):
    body = np.array([3.0, -1.0, 0.36])
    world = ground_ring(*body[:2])
    m = RollingHeightMap()
    m.update(to_sensor(world, body, roll, pitch, yaw), body, roll, pitch, yaw)
    pts = m.cells(body[:2], 2.0)
    assert len(pts) > 100
    assert np.abs(pts[:, 2]).max() < 1e-9


def test_lidar_offset_is_applied():
    """센서 원점이 아니라 몸체 원점 기준 — 기존 /elevation_map은 0.15 m 앞 오프셋을 무시."""
    body = np.array([0.0, 0.0, 0.36])
    m = RollingHeightMap()
    m.update(np.array([[1.0, 0.0, -0.56]]), body, 0.0, 0.0, 0.0)
    (x, y, z), = m.cells(body[:2], 2.0)
    assert x == pytest.approx(1.15, abs=m.res / 2) and z == pytest.approx(0.0, abs=1e-9)


def test_step_seen_from_two_body_heights_agrees():
    """계단을 오르며 몸체가 5 cm 올라가도 같은 디딤면은 같은 세계 높이(odom z 사용)."""
    step = ground_ring(1.0, 0.0, z=0.05, r=(0.8, 1.2))
    m = RollingHeightMap()
    m.update(to_sensor(step, np.array([0.0, 0.0, 0.36]), 0, 0, 0), np.array([0.0, 0.0, 0.36]), 0, 0, 0)
    m.update(to_sensor(step, np.array([0.1, 0.0, 0.41]), 0, 0, 0), np.array([0.1, 0.0, 0.41]), 0, 0, 0)
    assert np.nanmax(np.abs(m.cells(np.array([1.0, 0.0]), 2.0)[:, 2] - 0.05)) < 1e-9


def test_cells_are_kept_after_passing_and_averaged_over_scans():
    """셀 = 최근 관측 평균(최대 n_avg회) — 라이다 셀 잡음 σ 3~5 mm(네이티브 평지 실측)를 1/√N로 줄인다."""
    m = RollingHeightMap()
    body = np.array([0.0, 0.0, 0.36])
    m.update(to_sensor([[1.0, 0.0, 0.0]], body, 0, 0, 0), body, 0, 0, 0)
    m.update(np.empty((0, 3)), np.array([1.0, 0.0, 0.36]), 0, 0, 0)  # 그 셀 위로 와서 안 보여도 기억
    assert len(m.cells(np.array([1.0, 0.0]), 0.1)) == 1
    m.update(to_sensor([[1.0, 0.0, 0.008]], body, 0, 0, 0), body, 0, 0, 0)
    assert m.cells(np.array([1.0, 0.0]), 0.1)[0, 2] == pytest.approx(0.004)  # 잡음 범위(≤ 1.5 cm) 차이는 평균
    for _ in range(30):  # n_avg 이후엔 최근 쪽으로 따라감(오래된 관측이 영원히 남지 않게)
        m.update(to_sensor([[1.0, 0.0, 0.015]], body, 0, 0, 0), body, 0, 0, 0)
    assert m.cells(np.array([1.0, 0.0]), 0.1)[0, 2] == pytest.approx(0.015, abs=1e-3)


def test_peak_is_kept_not_averaged_with_floor_hits():
    """2.5 cm 셀에 파이프 꼭대기(4 cm)와 바닥(0)이 스캔마다 번갈아 찍혀도 높은 값 보존 — 단순 평균이면 봉우리가 2 cm로 깎임."""
    m = RollingHeightMap()
    body = np.array([0.0, 0.0, 0.36])
    for z in (0.0, 0.04, 0.0, 0.04, 0.0):
        m.update(to_sensor([[1.0, 0.0, z]], body, 0, 0, 0), body, 0, 0, 0)
    assert m.cells(np.array([1.0, 0.0]), 0.1)[0, 2] == pytest.approx(0.04)


def test_averaging_cuts_cell_noise():
    rng = np.random.default_rng(1)
    body = np.array([0.0, 0.0, 0.36])
    m = RollingHeightMap()
    for _ in range(10):
        pts = np.column_stack([np.full(50, 1.0), np.zeros(50), rng.normal(0.0, 0.004, 50)])
        m.update(to_sensor(pts[:1], body, 0, 0, 0), body, 0, 0, 0)  # 같은 셀에 스캔마다 한 점
    assert abs(m.cells(np.array([1.0, 0.0]), 0.1)[0, 2]) < 0.004


def test_window_rolls_with_robot_and_keeps_overlap():
    m = RollingHeightMap(size=4.0)
    body = np.array([0.0, 0.0, 0.36])
    m.update(to_sensor([[1.0, 0.0, 0.02], [-1.5, 0.0, 0.03]], body, 0, 0, 0), body, 0, 0, 0)
    m.update(np.empty((0, 3)), np.array([2.0, 0.0, 0.36]), 0, 0, 0)  # 2 m 전진 → 창이 따라감
    near = m.cells(np.array([1.0, 0.0]), 0.1)
    assert len(near) == 1 and near[0, 2] == pytest.approx(0.02)
    assert len(m.cells(np.array([-1.5, 0.0]), 0.1)) == 0  # 창 밖으로 나간 셀은 버림


def test_fill_holes_only_flat_neighborhoods():
    """평평한 이웃(높이차 ≤ 1.5 cm)만 평균으로 메움 — 이웃 최댓값이면 파이프 뒤 그림자·단 모서리가 장애물 높이로 부풀었다."""
    g = np.zeros((5, 5))
    g[2, 2] = np.nan  # 이웃 8개, 높이차 1 cm → 평균
    g[1, 1] = 0.01
    g[0, 4] = np.nan  # 모서리: 이웃 3개 → 채움
    f = fill_holes(g)
    assert f[2, 2] == pytest.approx(0.01 / 8) and f[0, 4] == pytest.approx(0.0)
    e = np.zeros((5, 5))
    e[:, 3:] = 0.05  # 단 모서리 옆 빈 셀 — 이웃 높이차 5 cm → 미관측 유지
    e[2, 2] = np.nan
    assert np.isnan(fill_holes(e)[2, 2])
    h = np.full((5, 5), np.nan)
    h[2, 2], h[2, 3] = 0.01, 0.02  # 이웃 2개뿐인 셀은 미관측 유지
    assert np.isnan(fill_holes(h)[1, 2]) and np.isnan(fill_holes(h)[0, 0])


def test_min_range_drops_self_hits():
    m = RollingHeightMap()
    m.update(np.array([[0.3, 0.0, -0.2]]), np.array([0.0, 0.0, 0.36]), 0, 0, 0)
    assert len(m.cells(np.zeros(2), 2.0)) == 0


def test_tipped_hysteresis():
    r = math.radians
    assert not tipped(False, r(40), 0.0, 45.0, 10.0)  # 경사·밀기 흔들림(≤ 22°·40°)은 지도 유지
    assert tipped(False, r(-90), 0.0, 45.0, 10.0) and tipped(False, 0.0, r(50), 45.0, 10.0)
    assert tipped(True, r(30), 0.0, 45.0, 10.0)  # 기립 중(30°)은 계속 버림
    assert not tipped(True, r(5), r(-3), 45.0, 10.0)  # 다시 서면 끔 → 지도 새로


def test_follow_keeps_front_beyond_first_ground_ring():
    m = RollingHeightMap(0.025, 4.0)
    m._follow((0.0, 0.0))
    o0 = m.o.copy()
    m._follow((0.6, 0.0))  # 0.6 m 전진 — size/8(0.5 m)을 넘어 옮김
    assert m.o[0] > o0[0]
    front = (m.o[0] + m.n) * m.res - 0.6  # 창 앞끝 − 몸체 x
    assert front > 1.17 + 0.3  # 첫 지면 링(약 1.17 m)이 늘 창 안
