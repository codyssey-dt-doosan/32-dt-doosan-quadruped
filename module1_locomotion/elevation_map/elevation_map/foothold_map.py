"""발 디딤용 라이다 누적 높이 지도(로드맵 6 B). odom 프레임 세계 고정 격자 — ROS 의존 없음.

라이다 최저 빔(−0.5 rad)의 첫 지면 링이 몸체 약 1.17 m 앞(라이다 높이 0.56 m / tan 0.5 + 장착 x 0.15)이라 발밑은 스캔마다 비어 있다. 1~2 m 앞에서 본 셀을 세계 좌표로
기억해 발이 도착할 때 쓴다. 점마다 몸체 위치(odom x·y·z)·yaw(odom)·roll·pitch(IMU)·라이다 장착 위치를 반영한다.
셀 = 스캔마다 그 셀 최대 높이. 기존 값과 차이가 jump(1.5 cm) 이하(잡음 σ 3~5 mm, 네이티브 평지 실측)면 최근 n_avg회
평균, 그보다 크면 높은 쪽 보존 — 2.5 cm 셀에 파이프 꼭대기·바닥이 스캔마다 번갈아 찍혀도 봉우리가 깎이지 않게.
공간으로는 흐리지 않아 계단·파이프 모서리 보존. 셀 xy 인덱스 = floor(x / res).
"""
import math
import warnings

import numpy as np

from elevation_map.traversability import _rot_level

LIDAR_XYZ = (0.15, 0.0, 0.20)  # 몸체 원점 → 라이다(simulation/models/go2/model.sdf gpu_lidar pose)


def tipped(was: bool, roll: float, pitch: float, enter_deg: float, exit_deg: float) -> bool:
    """전도 자세 히스테리시스(rad 입력, max(|roll|, |pitch|)): enter_deg 초과에서 켜고 exit_deg 미만에서 끈다. 켜진 동안 스캔은 누적하지 않고,
    꺼지면 지도를 새로 만든다 — 기립 중(경사 수십 °) 스캔도 버리려고 끄는 문턱을 낮게 둔다.
    관절 기립 재개 실측에서 전도·기립 중 스캔이 발밑 셀을 +1 m 근처로 오염시켰고(jump 초과는 높은 값 보존이라 안 지워짐) 재개 뒤 IK 연속 실패로 재전도."""
    a = max(abs(roll), abs(pitch))
    return a >= math.radians(exit_deg) if was else a > math.radians(enter_deg)


def fill_holes(g: np.ndarray, k: int = 3, flat: float = 0.015) -> np.ndarray:
    """미관측 셀 중 관측 이웃(8개 중) k개 이상이고 이웃 높이차 ≤ flat인 셀만 이웃 평균으로. 단차·그림자 경계 옆은 미관측 유지
    (walk_node가 착지 비용으로 피함) — 이웃 최댓값이면 파이프 뒤 그림자·단 모서리가 장애물 높이로 부풀었다(네이티브 라이다)."""
    p = np.pad(g, 1, constant_values=np.nan)
    nb = np.stack([p[1 + dy : 1 + dy + g.shape[0], 1 + dx : 1 + dx + g.shape[1]] for dy in (-1, 0, 1) for dx in (-1, 0, 1) if dy or dx])
    cnt = np.isfinite(nb).sum(axis=0)
    out = g.copy()
    with warnings.catch_warnings():  # 이웃 전부 NaN인 셀의 All-NaN slice 경고
        warnings.simplefilter("ignore", RuntimeWarning)
        rng = np.nanmax(nb, axis=0) - np.nanmin(nb, axis=0)
        hole = np.isnan(g) & (cnt >= k) & (rng <= flat)
        out[hole] = np.nanmean(nb[:, hole], axis=0) if hole.any() else out[hole]
    return out


class RollingHeightMap:
    """로봇을 따라 움직이는 세계 고정 격자(size × size m). 로봇이 창 중심에서 size/8 넘게 벗어나면 셀 단위로 옮긴다(보간 없음).
    size/8(4 m 창 0.5 m)이면 창 앞끝이 늘 몸체 1.5 m 이상 앞 — size/4(1.0 m)였을 땐 옮기기 직전 앞끝이 1.0 m라 첫 지면 링(1.17 m)이
    창 밖에 떨어져, 1 m마다 앞끝~링 사이 띠(12~18 cm)가 영영 미관측이었다(계단 캡처: 스폰 + 1.0 m 이동 띠가 첫 단 앞면)."""

    def __init__(self, res: float = 0.025, size: float = 4.0, n_avg: int = 10, jump: float = 0.015) -> None:
        self.res, self.n, self.n_avg, self.jump = res, int(round(size / res)), n_avg, jump
        self.z = np.full((self.n, self.n), np.nan)
        self.k = np.zeros((self.n, self.n))  # 셀별 평균 관측 수(최대 n_avg)
        self.o = None  # z[0, 0]의 세계 셀 인덱스 (ix, iy)

    def _follow(self, xy) -> None:
        want = np.floor(np.asarray(xy, float) / self.res).astype(int) - self.n // 2
        if self.o is None:
            self.o = want
            return
        d = want - self.o
        if np.abs(d).max() < self.n // 8:
            return
        new, k = np.full_like(self.z, np.nan), np.zeros_like(self.k)
        sx, sy = slice(max(0, d[0]), min(self.n, self.n + d[0])), slice(max(0, d[1]), min(self.n, self.n + d[1]))
        tx, ty = slice(max(0, -d[0]), min(self.n, self.n - d[0])), slice(max(0, -d[1]), min(self.n, self.n - d[1]))
        new[ty, tx], k[ty, tx] = self.z[sy, sx], self.k[sy, sx]
        self.z, self.k, self.o = new, k, want

    def update(self, xyz_sensor, body_xyz, roll: float, pitch: float, yaw: float, lidar_xyz=LIDAR_XYZ, min_range: float = 0.5) -> None:
        """센서 프레임 점 (N,3) + 그 스캔 때 몸체 자세 → 셀 갱신. min_range 안쪽(센서 기준 수평, 자기 몸체·다리)은 버림."""
        b = np.asarray(body_xyz, float)
        self._follow(b[:2])
        p = np.asarray(xyz_sensor, float).reshape(-1, 3)
        p = p[np.isfinite(p).all(axis=1) & (np.hypot(p[:, 0], p[:, 1]) >= min_range)]
        if not len(p):
            return
        c, s = math.cos(yaw), math.sin(yaw)
        R = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]) @ _rot_level(roll, pitch)
        w = (p + np.asarray(lidar_xyz, float)) @ R.T + b
        ij = np.floor(w[:, :2] / self.res).astype(int) - self.o
        ok = (ij >= 0).all(axis=1) & (ij < self.n).all(axis=1)
        scan = np.full_like(self.z, np.nan)
        np.fmax.at(scan, (ij[ok, 1], ij[ok, 0]), w[ok, 2])
        seen = np.isfinite(scan)
        old, new = self.z[seen], scan[seen]
        near = np.abs(new - old) <= self.jump  # NaN(첫 관측)이면 False
        k = np.where(near, np.minimum(self.k[seen] + 1, self.n_avg), 1.0)
        self.k[seen] = k
        self.z[seen] = np.where(near, old + (new - old) / k, np.fmax(old, new))

    def cells(self, center_xy, radius: float) -> np.ndarray:
        """center 반경 radius 안 관측 셀(구멍 메움 후) → (N,3) 세계 셀 중심 x·y와 높이."""
        if self.o is None:
            return np.zeros((0, 3))
        g = fill_holes(self.z)
        iy, ix = np.nonzero(np.isfinite(g))
        x, y = (ix + self.o[0] + 0.5) * self.res, (iy + self.o[1] + 0.5) * self.res
        keep = np.hypot(x - center_xy[0], y - center_xy[1]) <= radius
        return np.column_stack([x[keep], y[keep], g[iy[keep], ix[keep]]])
