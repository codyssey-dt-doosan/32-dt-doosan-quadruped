"""지도 기반 발 디딤(로드맵 6). 높이 함수 위에서 착지점과 스윙 lift를 고른다. ROS 의존 없음.

height_fn(xy (N,2)) → z (N,): 같은 프레임의 지형 높이. 오라클(legged_model.course_height)이든 격자 지도든 같은 자리에 들어간다.
"""
import math

import numpy as np


def _disk(r: float, step: float) -> np.ndarray:
    k = int(math.floor(r / step))
    g = np.arange(-k, k + 1) * step
    xy = np.stack(np.meshgrid(g, g), axis=-1).reshape(-1, 2)
    return xy[np.hypot(xy[:, 0], xy[:, 1]) <= r + 1e-9]


CAND = _disk(0.12, 0.025)  # 후보: Raibert 점 기준 반경 0.12 m, 2.5 cm 격자
FOOT = _disk(0.03, 0.01)  # 발 원판(구 반경 0.02 + 여유 1 cm) 샘플
CLEAR = _disk(0.065, 0.015)  # 장애물 여유 원판 — 파이프 앞뒤 밀착 착지 방지, 계단 디딤면(0.30) 가운데 17 cm는 무비용
U = np.linspace(0.05, 0.95, 19)


def lift_need_many(p_lift, p_land, height_fn, foot_r: float = 0.02) -> np.ndarray:
    """착지 후보 (K,3)마다 gait.swing_foot(현 + lift·sin πu)가 지형을 넘는 데 필요한 lift(클램프 전, margin 제외) (K,).

    현 대비 초과분만 센다(계단 오름에서 단 높이 이중 가산 방지). 현 시작은 p_lift[2](발 기억) 대신 지도의 이륙점 높이 —
    둘이 mm만 어긋나도 u→0에서 /sin πu로 폭증(Docker 스모크). 발 둘레 ±x·±y foot_r 지점 높이까지 본다(구 옆면이 모서리에
    걸림). 진행 방향으로만 보면 사선 후보의 앞쪽 여유가 2 → 1.4 cm로 줄어 옆 후보만 상한 아래로 들어간다(Docker 진단 yaw +19°).
    """
    p0, P1 = np.asarray(p_lift, float), np.atleast_2d(np.asarray(p_land, float))
    d = P1[:, :2] - p0[:2]  # (K,2)
    c = p0[:2] + U[None, :, None] * d[:, None, :]  # (K,n,2)
    ring = foot_r * np.array([[0.0, 0.0], [1.0, 0.0], [-1.0, 0.0], [0.0, 1.0], [0.0, -1.0]])
    z = np.max([height_fn((c + o).reshape(-1, 2)).reshape(c.shape[:2]) for o in ring], axis=0)
    z0 = float(height_fn(p0[None, :2])[0])
    return ((z - (z0 + (P1[:, 2:3] - z0) * U[None])) / np.sin(np.pi * U)[None]).max(axis=1)


def lift_need(p_lift, p_land, height_fn, foot_r: float = 0.02) -> float:
    return float(lift_need_many(p_lift, p_land, height_fn, foot_r)[0])


def swing_lift(p_lift, p_land, height_fn, lift0: float, lift_max: float, margin: float, foot_r: float = 0.02) -> float:
    """스윙 lift = 필요 lift + margin을 [lift0, lift_max]로 자름. margin은 sin으로 나누지 않는다(이륙 직후 폭증 방지)."""
    return float(min(lift_max, max(lift0, lift_need(p_lift, p_land, height_fn, foot_r) + margin)))


def select_foothold(p_nom_xy, height_fn, reachable, *, cand=CAND, foot=FOOT, clear=CLEAR, w_nom: float = 70.0, w_lat: float = 140.0,
                    side: float = 0.0, w_edge: float = 100.0,
                    w_clear: float = 30.0, prev_xy=None, w_prev: float = 20.0, p_lift=None, lift0: float = 0.025,
                    lift_cap: float = 0.065, margin: float = 0.02, w_lift: float = 10.0, w_over: float = 1000.0):
    """Raibert 점 주변 후보 중 비용 최소인 도달 가능한 착지점 → (xy, z = 발 원판 최대 높이).

    비용 = w_nom·Δx² + w_lat·Δy² + w_edge·(발 원판 높이차: 모서리·파이프 곡면) + w_clear·(여유 원판 0.065 높이차: 장애물 밀착)
         + w_prev·|xy − 직전 선택|² + [p_lift 있으면] w_lift·(필요 lift − lift0)₊ + w_over·(필요 lift − lift_cap)₊.
    필요 lift는 클램프 전 값 — 잘린 값이면 11 cm와 25 cm 후보가 동점. lift_cap은 무릎 한계에서 실제로 들 수 있는 높이.
    옆 이동은 앞뒤의 2배 — 좌우 다리 보폭 비대칭이 yaw로 쌓인다. 좌우 동점은 그 다리 바깥쪽(side +1 왼쪽 다리 / −1 오른쪽, 외전이
    도달에 유리) — 후보 배열 순서(−y 먼저)로 한쪽만 고르던 것. 기본 가중치에선 높이차 1 cm ≈ 기본점에서 12 cm 앞뒤 이동,
    상한 1 cm 초과 ≈ 10(사실상 금지).
    도달 검사(reachable(xy, z), IK)는 싼 후보부터 통과할 때까지만 부른다. 통과 후보가 없으면 기본점.
    """
    p = np.asarray(p_nom_xy, float)
    xy = p + cand
    z = height_fn((xy[:, None, :] + foot[None]).reshape(-1, 2)).reshape(len(xy), len(foot))
    zc = height_fn((xy[:, None, :] + clear[None]).reshape(-1, 2)).reshape(len(xy), len(clear))
    zmax = z.max(axis=1)
    cost = w_nom * cand[:, 0] ** 2 + w_lat * cand[:, 1] ** 2 - 1e-6 * side * cand[:, 1] + w_edge * (zmax - z.min(axis=1)) + w_clear * (zc.max(axis=1) - zc.min(axis=1))
    if prev_xy is not None:
        cost = cost + w_prev * ((xy - np.asarray(prev_xy, float)) ** 2).sum(axis=1)
    if p_lift is not None:
        need = lift_need_many(p_lift, np.column_stack([xy, zmax]), height_fn) + margin
        cost = cost + w_lift * np.maximum(0.0, need - lift0) + w_over * np.maximum(0.0, need - lift_cap)
    for i in np.argsort(cost, kind="stable"):
        if reachable(xy[i], zmax[i]):
            return xy[i], float(zmax[i])
    return p, float(height_fn((p + foot).reshape(-1, 2)).max())
