"""LiDAR 포인트를 로봇 중심 XY 그리드로 빈닝해 셀별 최대 높이(지면 기준)를 낸다.

traversability 파라미터를 켜면 값이 높이가 아니라 막힘 표시(1.0 막힘 / 0.0 통과 지면 / NaN 미관측)다 — traversability.py.
foothold_map을 켜면 /foothold_map(odom 프레임 PointCloud2, 셀 중심·높이)도 낸다 — 발 디딤용 라이다 누적 지도, foothold_map.py.
"""

import math

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu, PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32, read_points_numpy
from std_msgs.msg import Float32MultiArray, Header, MultiArrayDimension

from elevation_map.foothold_map import RollingHeightMap, tipped
from elevation_map.traversability import imu_roll_pitch, trav_grid

ATT_MAX_AGE = 0.5  # traversability: 이보다 낡은 /imu 자세면 발행 보류(s, sim) — mpc는 1 s 무수신에 정지


def bin_points(xyz: np.ndarray, resolution: float, size: float, sensor_height: float, min_range: float = 0.0) -> np.ndarray:
    """(N,3) 센서 프레임 포인트 → (n,n) 그리드. 값=셀 내 최대 z + sensor_height (0=지면), 빈 셀=NaN.

    row = y축, col = x축. 로봇이 그리드 중앙, 전방이 col 증가 방향. min_range 안쪽(자기 몸체)은 버림.
    """
    n = int(round(size / resolution))
    grid = np.full((n, n), np.nan, dtype=np.float32)
    if xyz.size == 0:
        return grid
    xyz = xyz[np.hypot(xyz[:, 0], xyz[:, 1]) >= min_range]
    idx = np.floor((xyz[:, :2] + size / 2) / resolution).astype(int)
    ok = (idx >= 0).all(axis=1) & (idx < n).all(axis=1)
    col, row, z = idx[ok, 0], idx[ok, 1], xyz[ok, 2] + sensor_height
    # ponytail: 몸체 roll/pitch 보정 없음(높이 모드). 경사 지형은 traversability 모드가 /imu로 보정
    np.fmax.at(grid, (row, col), z.astype(np.float32))
    return grid


class ElevationMapNode(Node):
    def __init__(self) -> None:
        super().__init__("elevation_map")
        self.declare_parameter("resolution", 0.1)
        self.declare_parameter("size", 4.0)
        self.declare_parameter("sensor_height", 0.56)  # 몸체 정착 z 0.36 + 라이다 0.20 (model.sdf)
        self.declare_parameter("min_range", 0.5)  # 몸체·다리 자기 반사 제외
        self.declare_parameter("traversability", False)  # true면 /elevation_map 값 = 막힘 표시(높이 아님)
        self.declare_parameter("trav_max_step", 0.15)  # 발밑과 첫 지면 사이 허용 턱·낙차(m)
        self.declare_parameter("trav_max_slope_deg", 13.0)  # 연속 반사점 사이 허용 기울기 — 12° 경사로 통과
        self.declare_parameter("trav_step_tol", 0.03)  # 연속 반사점 높이차 여유(m)
        # 발 디딤 지도(로드맵 6 B, 옵트인): 세계 고정 2.5 cm 격자 누적 → /foothold_map. 몸체 z는 /odom(legged 변형 odom_3d)
        self.declare_parameter("foothold_map", False)
        self.declare_parameter("foothold_res", 0.025)
        self.declare_parameter("foothold_size", 4.0)  # 누적 창 한 변 m
        self.declare_parameter("foothold_radius", 1.4)  # 발행 반경 m
        self.declare_parameter("foothold_tilt_max_deg", 45.0)  # 이보다 기울면(전도 — walk_node hold와 같은 각) 누적 중단
        self.declare_parameter("foothold_tilt_ok_deg", 10.0)  # 이보다 서야 지도 새로 시작 — 기립 중 스캔은 버림
        self.att = None  # (roll, pitch, 받은 sim 시각 s)
        self.odom = None  # (x, y, z, yaw)
        self.trav = self.get_parameter("traversability").value
        self.fh = None
        self.fh_tipped = False
        if self.get_parameter("foothold_map").value:
            self.fh = RollingHeightMap(self.get_parameter("foothold_res").value, self.get_parameter("foothold_size").value)
            self.create_subscription(Odometry, "/odom", self.odom_cb, 10)
            self.fh_pub = self.create_publisher(PointCloud2, "/foothold_map", 10)
        if self.trav or self.fh is not None:
            self.create_subscription(Imu, "/imu", self.imu_cb, 10)
        self.create_subscription(PointCloud2, "/points", self.points_cb, 10)
        self.pub = self.create_publisher(Float32MultiArray, "/elevation_map", 10)
        self.get_logger().info(
            f"elevation_map started (도훈, {'traversability: 막힘 표시' if self.trav else '높이'}{' + foothold_map' if self.fh is not None else ''})"
        )

    def odom_cb(self, msg: Odometry) -> None:
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.odom = (p.x, p.y, p.z, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def foothold_step(self, msg: PointCloud2, xyz: np.ndarray, r0: float, now: float) -> None:
        """스캔 하나를 누적하고 반경 안 셀을 발행. 자세(/imu)·odom이 없거나 자세가 낡으면 건너뜀(지도 낡음은 walk_node가 판단)."""
        # ponytail: 스캔 시각 대신 최신 odom(50 Hz, 최대 20 ms ≈ 0.3 m/s에서 6 mm) — 어긋나면 스탬프 보간
        if self.odom is None or self.att is None or not 0.0 <= now - self.att[2] <= ATT_MAX_AGE:
            self.get_logger().warn("foothold_map: /odom 또는 /imu 자세 없음 → 누적 보류", throttle_duration_sec=2.0)
            return
        was = self.fh_tipped
        now_tipped = tipped(was, self.att[0], self.att[1], self.get_parameter("foothold_tilt_max_deg").value,
                            self.get_parameter("foothold_tilt_ok_deg").value)
        if now_tipped:
            if not was:
                self.get_logger().warn("foothold_map: 전도 자세 → 누적 중단, 다시 서면 지도 새로 시작")
            self.fh_tipped = True
            return
        if self.fh_tipped:  # 전도·기립 중 쌓인 셀은 믿지 않는다
            self.fh = RollingHeightMap(self.get_parameter("foothold_res").value, self.get_parameter("foothold_size").value)
            self.fh_tipped = False
        x, y, z, yaw = self.odom
        self.fh.update(xyz, (x, y, z), self.att[0], self.att[1], yaw, min_range=r0)
        cells = self.fh.cells((x, y), self.get_parameter("foothold_radius").value)
        self.fh_pub.publish(create_cloud_xyz32(Header(stamp=msg.header.stamp, frame_id="odom"), cells.astype(np.float32)))

    def imu_cb(self, msg: Imu) -> None:
        q = msg.orientation
        rp = imu_roll_pitch(q.x, q.y, q.z, q.w)
        if rp is not None:
            self.att = (*rp, self.get_clock().now().nanoseconds * 1e-9)

    def points_cb(self, msg: PointCloud2) -> None:
        res = self.get_parameter("resolution").value
        size = self.get_parameter("size").value
        h = self.get_parameter("sensor_height").value
        r0 = self.get_parameter("min_range").value
        xyz = read_points_numpy(msg, field_names=("x", "y", "z"), skip_nans=True)
        xyz = xyz[np.isfinite(xyz).all(axis=1)]  # gz는 미검출을 inf로 줌
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.fh is not None:
            self.foothold_step(msg, xyz, r0, now)
        if self.trav:
            if self.att is None or not 0.0 <= now - self.att[2] <= ATT_MAX_AGE:  # 음수 = sim 시계 되감김(재기동)
                self.get_logger().warn("traversability: /imu 자세가 없거나 낡음 → 발행 보류", throttle_duration_sec=2.0)
                return
            grid = trav_grid(
                xyz, self.att[0], self.att[1], res, size, h, r0,
                self.get_parameter("trav_max_step").value,
                self.get_parameter("trav_max_slope_deg").value,
                self.get_parameter("trav_step_tol").value,
            )
        else:
            grid = bin_points(xyz, res, size, h, r0)
        out = Float32MultiArray()
        out.layout.dim = [
            MultiArrayDimension(label="y", size=grid.shape[0], stride=grid.size),
            MultiArrayDimension(label="x", size=grid.shape[1], stride=grid.shape[1]),
        ]
        out.data = grid.ravel().tolist()
        self.pub.publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ElevationMapNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
