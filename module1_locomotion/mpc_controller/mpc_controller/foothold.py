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
WALL_R = 0.105
_W = np.stack(np.meshgrid(np.arange(0.03, WALL_R + 1e-9, 0.015), np.arange(-0.03, 0.03 + 1e-9, 0.015)), axis=-1).reshape(-1, 2)
WALL = _W[np.hypot(_W[:, 0], _W[:, 1]) <= WALL_R + 1e-9]  # 앞(+x, 진행) 오름 벽 탐침 26점 — 단 앞 이륙 사각지대(−6~−3 cm) + 셀 양자화 2.5 cm
U = np.linspace(0.05, 0.95, 19)
NEAR = _disk(0.25, 0.05)  # 원판 전부 미관측일 때 관측 최솟값을 찾는 범위 — 내림 그림자 폭 32 cm(계단 0.05)·40~45 cm(0.08·0.10)


def _filled(height_fn, unknown_z):
    """미관측(NaN)을 unknown_z로 — None이면 그대로(오라클처럼 NaN이 없는 지도)."""
    return height_fn if unknown_z is None else (lambda xy: np.nan_to_num(height_fn(xy), nan=unknown_z))


def lift_need_many(p_lift, p_land, height_fn, foot_r: float = 0.02, floor: float = 0.004, sin_min: float = 0.4) -> np.ndarray:
    """착지 후보 (K,3)마다 gait.swing_foot(현 + lift·sin πu)가 지형을 넘는 데 필요한 lift(클램프 전, margin 제외) (K,).

    현 대비 초과분만 센다(계단 오름에서 단 높이 이중 가산 방지). 현 시작은 p_lift[2](발 기억) 대신 지도의 이륙점 높이 —
    둘이 mm만 어긋나도 u→0에서 /sin πu로 폭증(Docker 스모크). 발 둘레 ±x·±y foot_r 지점 높이까지 본다(구 옆면이 모서리에
    걸림). 진행 방향으로만 보면 사선 후보의 앞쪽 여유가 2 → 1.4 cm로 줄어 옆 후보만 상한 아래로 들어간다(Docker 진단 yaw +19°).
    잡음 대응은 연속 바닥값(초과 − floor 4 mm)과 sin 하한(0.4) — 라이다 셀 잡음이 끝점에서 /sin(0.05π)=6.4배로 불어 평지 lift
    30~46 mm였다. 1 cm 불연속 절단은 오름 끝·내림 초의 실제 단 초과 2.5~7.5 mm까지 지워 첫 단에 발이 걸림(오라클 회귀 yaw −13°).
    미관측(NaN) 경로 점은 장애물이 아님 — 그림자는 내림 모서리 뒤에만 생겨 실제로 더 낮다. 발 평균 높이로 채우면 내림 lift가
    70 mm 상한(네이티브 L). 발 둘레 5점은 관측 점만 최대(전부 미관측이면 그 u는 0). 이륙점이 미관측이면 p_lift z(발 기억).
    """
    p0, P1 = np.asarray(p_lift, float), np.atleast_2d(np.asarray(p_land, float))
    d = P1[:, :2] - p0[:2]  # (K,2)
    c = p0[:2] + U[None, :, None] * d[:, None, :]  # (K,n,2)
    ring = foot_r * np.array([[0.0, 0.0], [1.0, 0.0], [-1.0, 0.0], [0.0, 1.0], [0.0, -1.0]])
    zs = np.stack([height_fn((c + o).reshape(-1, 2)).reshape(c.shape[:2]) for o in ring])
    z = np.where(np.isfinite(zs), zs, -np.inf).max(axis=0)
    h0 = float(height_fn(p0[None, :2])[0])
    z0 = h0 if math.isfinite(h0) else float(p0[2])
    exc = z - (z0 + (P1[:, 2:3] - z0) * U[None])
    return (np.maximum(0.0, exc - floor) / np.maximum(np.sin(np.pi * U), sin_min)[None]).max(axis=1)


def lift_need(p_lift, p_land, height_fn, foot_r: float = 0.02) -> float:
    return float(lift_need_many(p_lift, p_land, height_fn, foot_r)[0])


def swing_lift(p_lift, p_land, height_fn, lift0: float, lift_max: float, margin: float, foot_r: float = 0.02) -> float:
    """스윙 lift = 필요 lift + margin을 [lift0, lift_max]로 자름. margin은 sin으로 나누지 않는다(이륙 직후 폭증 방지)."""
    return float(min(lift_max, max(lift0, lift_need(p_lift, p_land, height_fn, foot_r) + margin)))


def select_foothold(p_nom_xy, height_fn, reachable, *, cand=CAND, foot=FOOT, clear=CLEAR, w_nom: float = 70.0, w_lat: float = 140.0,
                    side: float = 0.0, w_edge: float = 100.0,
                    w_clear: float = 30.0, prev_xy=None, w_prev: float = 20.0, p_lift=None, lift0: float = 0.025,
                    lift_cap: float = 0.065, margin: float = 0.02, w_lift: float = 10.0, w_over: float = 1000.0,
                    tol: float = 0.01, unknown_z=None, w_unk: float = 5.0, fallback_z=None, wall=WALL, w_wall: float = 4.0,
                    excess=None, z_hi=None):
    """Raibert 점 주변 후보 중 비용 최소인 도달 가능한 착지점 → (xy, z = 발 원판 최대 높이).

    비용 = w_nom·Δx² + w_lat·Δy² + w_edge·(발 원판 높이차: 모서리·파이프 곡면) + w_clear·(여유 원판 0.065 높이차: 장애물 밀착)
         + w_prev·|xy − 직전 선택|² + [p_lift 있으면] w_lift·(필요 lift − lift0)₊ + w_over·(필요 lift − lift_cap)₊.
    필요 lift는 클램프 전 값 — 잘린 값이면 11 cm와 25 cm 후보가 동점. lift_cap은 무릎 한계에서 실제로 들 수 있는 높이.
    옆 이동은 앞뒤의 2배 — 좌우 다리 보폭 비대칭이 yaw로 쌓인다. 좌우 동점은 그 다리 바깥쪽(side +1 왼쪽 다리 / −1 오른쪽, 외전이
    도달에 유리) — 후보 배열 순서(−y 먼저)로 한쪽만 고르던 것. 기본 가중치에선 높이차 1 cm ≈ 기본점에서 12 cm 앞뒤 이동,
    상한 1 cm 초과 ≈ 10(사실상 금지).
    높이차가 tol(1 cm) 미만이면 0 — 라이다 셀 잡음(평지 σ 3~5 mm)에 착지점이 흔들려 좌우 비대칭 → yaw −22°(네이티브 라이다 계단).
    미관측(NaN) 셀은 unknown_z로 보고, 발 원판에서 미관측 비율 × w_unk를 더한다 — 내림 모서리 뒤 그림자를 '발 높이 평지'로
    믿고 허공을 디디지 않게(네이티브 라이다 계단 내림 전도).
    w_wall·max(1 − 거리/WALL_R)(앞 탐침 WALL 중 관측됐고 발보다 tol 넘게 높은 점) — calf −1.57에서 단 앞 −6~−3 cm 이륙은
    다음 스윙에 꼭짓점 통과 후보가 없다(안전 −8~−11 cm). CLEAR 높이차 항은 +6 cm까지만 보고 앞면 3.1~6 cm에서 일정(고원)이라
    라이다 셀이 2 cm 밀리면 −5.2 cm가 무비용으로 뽑혔다(네이티브 K r1). 앞(+x)만 봐서 내림 디딤면의 뒤쪽 윗단 벽엔 무반응.
    도달 검사(reachable(xy, z), IK)는 싼 후보부터 통과할 때까지만 부른다. 통과 후보가 없으면 기본점 + fallback_z(블라인드
    착지 높이) — 지도 최댓값이면 벽(46 cm)을 착지 높이로 써 IK 연속 실패 hold(네이티브 라이다 계단).
    """
    p = np.asarray(p_nom_xy, float)
    xy = p + cand
    z = height_fn((xy[:, None, :] + foot[None]).reshape(-1, 2)).reshape(len(xy), len(foot))
    unk = np.isnan(z).mean(axis=1)
    hf = _filled(height_fn, unknown_z)
    zc = height_fn((xy[:, None, :] + clear[None]).reshape(-1, 2)).reshape(len(xy), len(clear))
    # 높이·높이차는 관측 셀로만 — 미관측을 unknown_z(발 밑 평균)로 채우면 내림 그림자 셀 하나가 윗단 높이를 zmax로 만들어
    # 허공(+103 mm)을 착지 z로 썼다(네이티브 I r1). 원판 전부 미관측이면 NEAR(0.25 m) 안 관측 최솟값, 그것도 없으면 unknown_z
    hi = lambda a: np.where(np.isfinite(a), a, -np.inf).max(axis=1)  # noqa: E731
    lo = lambda a: np.where(np.isfinite(a), a, np.inf).min(axis=1)  # noqa: E731
    lo_c = lo(zc)
    none = ~np.isfinite(z).any(axis=1)
    alt = np.full(len(xy), 0.0 if unknown_z is None else float(unknown_z))
    if none.any():
        lo_n = lo(height_fn((xy[none][:, None, :] + NEAR[None]).reshape(-1, 2)).reshape(-1, len(NEAR)))
        alt[none] = np.where(np.isfinite(lo_n), lo_n, alt[none])
    zmax, zmin = np.where(none, alt, hi(z)), np.where(none, alt, lo(z))
    rng_c = np.where(np.isfinite(lo_c), hi(zc) - lo_c, 0.0)
    zw = height_fn((xy[:, None, :] + wall[None]).reshape(-1, 2)).reshape(len(xy), len(wall))  # NaN은 비교에서 빠짐(관측 셀만)
    dead = lambda r: np.where(r >= tol, r, 0.0)  # noqa: E731
    cost = (w_nom * cand[:, 0] ** 2 + w_lat * cand[:, 1] ** 2 - 1e-6 * side * cand[:, 1] + w_edge * dead(zmax - zmin)
            + w_clear * dead(rng_c) + w_unk * unk
            + w_wall * np.where(zw - zmax[:, None] > tol, 1.0 - np.hypot(wall[:, 0], wall[:, 1]) / WALL_R, 0.0).max(axis=1))
    if prev_xy is not None:
        cost = cost + w_prev * ((xy - np.asarray(prev_xy, float)) ** 2).sum(axis=1)
    if p_lift is not None:
        need = lift_need_many(p_lift, np.column_stack([xy, zmax]), height_fn) + margin  # 원본(NaN 유지) — 채우면 그림자가 벽
        cost = cost + w_lift * np.maximum(0.0, need - lift0) + w_over * np.maximum(0.0, need - lift_cap)
    order = np.argsort(cost, kind="stable")
    for i in order:
        if reachable(xy[i], zmax[i]):
            return xy[i], float(zmax[i])
    # 전원 탈락(네이티브 M B r2: 내림 tilt 30°·v 0.79로 기본점 +0.6 m 앞, 평면 외삽 z −53 mm → IK 실패·lift 110·땅속 내리꽂음)
    # excess(xy, z) 도달 초과가 가장 작은 후보(z_hi 넘는 벽 제외), 없으면 기본점 + 관측 높이로 자른 fallback_z
    if excess is not None:
        ex = [excess(xy[i], zmax[i]) if z_hi is None or zmax[i] <= z_hi else math.inf for i in order]
        j = int(np.argmin(ex))
        if math.isfinite(ex[j]):
            return xy[order[j]], float(zmax[order[j]])
    if fallback_z is None:
        return p, float(hf((p + foot).reshape(-1, 2)).max())
    z_obs = height_fn((p + foot).reshape(-1, 2))
    z_obs = z_obs[np.isfinite(z_obs)]
    if z_hi is None or not len(z_obs):  # 상한 없이 관측 최댓값을 쓰면 벽(46 cm)이 착지 높이(IK 연속 실패 hold, 라이다 계단)
        return p, float(fallback_z)
    return p, float(np.clip(z_obs.max(), fallback_z, z_hi))


class CellMap:
    """라이다 발 디딤 지도(/foothold_map, odom 프레임 셀 중심·높이 (N,3)) → 높이 조회 xy (N,2) → z, 미관측·창 밖 NaN.

    셀 인덱스 floor(x / res) — elevation_map.foothold_map과 같은 규약(res도 같게).
    """

    def __init__(self, cells, res: float) -> None:
        c = np.asarray(cells, float).reshape(-1, 3)
        self.res = res
        if not len(c):
            self.o, self.g = np.zeros(2, int), np.full((1, 1), np.nan)
            return
        ij = np.floor(c[:, :2] / res).astype(int)
        self.o = ij.min(axis=0)
        w, h = ij.max(axis=0) - self.o + 1
        self.g = np.full((h, w), np.nan)
        self.g[ij[:, 1] - self.o[1], ij[:, 0] - self.o[0]] = c[:, 2]

    def __call__(self, xy) -> np.ndarray:
        ij = np.floor(np.asarray(xy, float).reshape(-1, 2) / self.res).astype(int) - self.o
        ok = (ij >= 0).all(axis=1) & (ij[:, 0] < self.g.shape[1]) & (ij[:, 1] < self.g.shape[0])
        z = np.full(len(ij), np.nan)
        z[ok] = self.g[ij[ok, 1], ij[ok, 0]]
        return z


# 연속 경사 판정 창(G: 몸체 원점·yaw 정렬): x −0.30~+0.50, y ±0.20 — 4발(hip ±0.19)과 다음 착지 앞, 계단 디딤면 0.30보다 넓게
PLANE_XY = np.stack(np.meshgrid(np.arange(-0.30, 0.50 + 1e-9, 0.025), np.arange(-0.20, 0.20 + 1e-9, 0.025)), axis=-1).reshape(-1, 2)


def plane_stats(xy, z):
    """관측 셀(z 유한)에 평면 z = a·x + b·y + c 최소제곱 → (경사 °, RMS 잔차 m, 관측 수, 관측 x 폭 m), 3개 미만이면 None."""
    ok = np.isfinite(z)
    if ok.sum() < 3:
        return None
    A = np.column_stack([np.asarray(xy, float)[ok], np.ones(int(ok.sum()))])
    coef, *_ = np.linalg.lstsq(A, z[ok], rcond=None)
    r = z[ok] - A @ coef
    return math.degrees(math.atan(math.hypot(coef[0], coef[1]))), float(np.sqrt(np.mean(r**2))), int(ok.sum()), float(np.ptp(A[:, 0]))


def slope_bypass(on: bool, slope_on: bool, stats, *, rms_enter: float = 0.0075, rms_exit: float = 0.0115, tilt_enter: float = 5.0,
                 tilt_exit: float = 3.5, n_min: int = 150, span_min: float = 0.45) -> bool:
    """연속 경사면이면 발 디딤을 우회(블라인드)할지 — 히스테리시스. 균일 경사도 원판 높이차가 비용 불감대를 넘어 매 걸음 반응해 sat이 쌓인다.
    auto 경사 판정(slope_on)이 꺼졌거나 지도 근거가 모자라면(관측 < n_min, x 폭 < span_min — 내림 그림자로 한 디딤면만 찍힘) 끔.
    켜기: 평면 경사 ≥ tilt_enter·RMS ≤ rms_enter, 유지: 경사 ≥ tilt_exit·RMS ≤ rms_exit. 계단 0.05/0.30의 이론 RMS 0.05/√12 ≈ 1.44 cm,
    한 디딤면만 찍히면 평면 경사 ≈ 0°라 둘 다 우회 안 됨."""
    if not slope_on or stats is None:
        return False
    tilt, rms, n, span = stats
    if n < n_min or span < span_min:
        return False
    return tilt >= tilt_exit and rms <= rms_exit if on else tilt >= tilt_enter and rms <= rms_enter


def anchor_residual(p_mem_z, h_feet, body_z: float) -> float:
    """발 기억 지면(월드) − 지도 지면 높이 평균 m. p_mem_z는 몸체 원점 기준(G z), h_feet·body_z는 odom z.
    앵커 e = mean(p_mem_z − h_feet)는 고도에 따라 변한다(15° 3 m 꼭대기 −1.13 m) — body_z를 더하면 고도와 무관하게 정상 ≈ 0.
    전도·기립 중 지도 셀이 오염되면 ≈ 1 m(관절 기립 재개 실측 e −1377 mm, 몸체 z 0.34)."""
    return float(np.mean(np.asarray(p_mem_z, float) - np.asarray(h_feet, float))) + body_z


def lateral_error(iy: float, vy: float, s: float, t_sw: float, s_land: float = 0.85) -> float:
    """착지점을 잠근 뒤(odom 월드 고정) 착지 시각의 측방 오차 예측 m: 잠금 이후 몸체 측방 이동 적분 iy(= ∫vy dt) + 남은 스윙 동안
    vy로 더 갈 거리의 부호 반대. 블라인드 Raibert는 매 틱 몸체를 따라가지만 잠근 점은 안 따라가서, 옆 밀기 40 N에서 착지점이
    몸 안쪽으로 5~14 cm 꽂혀 넘어졌다(통합 덤프). 정상 보행(계단·파이프·경사 포함) |e| 최대 ≈ 1.6 cm."""
    return -iy - vy * max(0.0, s_land - s) * t_sw
