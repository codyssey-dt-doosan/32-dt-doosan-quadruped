#!/usr/bin/env python3
"""순찰 한 바퀴 지표. full_system.launch.py(gui:=false)가 떠 있는 상태에서 실행.

home 출발 → 다음 home 도착(= /mission/status가 goto:home으로 두 번째 진입)까지:
lap_s(완주 시간), mean_abs_w(평균 |w|, 요동), min_obst_m(장애물 중심까지 최소 거리 − 반경),
falls(/fall_recovery/status가 fallen으로 바뀐 횟수), off_ramp(경사로 x 구간에서 경사로 폭 밖에 있던 /odom 샘플 수 — 옆 계단 이탈),
lap_sim_s(시뮬 시간 완주 — lap_s는 벽시계라 RTF가 섞인다), max_tilt_deg(/imu 최대 기울기).
막힘 횟수는 런치 로그에서 `grep -c '경로 막힘'`.
"""

import argparse
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from fall_recovery.fall_recovery_node import tilt_deg
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import String

# (x, y, 반경). obstacle 박스 0.6×0.4 → 외접 반경 0.36, gas_tank 실린더 0.35
OBSTACLES = {
    "corridor": [(8.0, 0.6, 0.36), (-6.0, -0.5, 0.36)],
    "factory": [(6.0, 4.0, 0.36), (-5.0, -3.0, 0.36), (8.0, -6.0, 0.35), (10.0, -6.0, 0.35)],
}
# 경사로 (x0, x1, y0, y1) — unity_plant 판(simulation/worlds/unity_plant.sdf ramp_0). 폭 밖은 옆 낙차(x < 10.8, 바닥 0)·계단
RAMPS = {"unity_plant": (7.93, 12.19, -0.9, 0.7)}


class Metrics(Node):
    def __init__(self, world: str) -> None:
        super().__init__("patrol_metrics", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.max_tilt = 0.0
        self.obst = OBSTACLES.get(world, [])
        self.ramp = RAMPS.get(world)
        self.falls = 0
        self.off_ramp = 0
        self._fall = None
        self.status = None
        self.pos = None
        self.w_abs: list[float] = []
        self.min_obst = math.inf
        self.recording = False
        self.create_subscription(String, "/mission/status", self.status_cb, 10)
        self.create_subscription(Odometry, "/odom", self.odom_cb, 10)
        self.create_subscription(Twist, "/cmd_vel", self.cmd_cb, 10)
        self.create_subscription(String, "/fall_recovery/status", self.fall_cb, 10)
        self.create_subscription(Imu, "/imu", self.imu_cb, 10)

    def imu_cb(self, m: Imu) -> None:
        if self.recording:
            q = m.orientation
            self.max_tilt = max(self.max_tilt, tilt_deg(q.x, q.y, q.z, q.w))

    def fall_cb(self, m: String) -> None:
        if self.recording and m.data == "fallen" and self._fall != "fallen":
            self.falls += 1
        self._fall = m.data

    def status_cb(self, m: String) -> None:
        self.status = m.data

    def odom_cb(self, m: Odometry) -> None:
        p = m.pose.pose.position
        self.pos = (round(p.x, 2), round(p.y, 2))
        if self.recording:
            for ox, oy, r in self.obst:
                self.min_obst = min(self.min_obst, math.hypot(p.x - ox, p.y - oy) - r)
            if self.ramp and self.ramp[0] < p.x < self.ramp[1] and not self.ramp[2] < p.y < self.ramp[3]:
                self.off_ramp += 1

    def cmd_cb(self, m: Twist) -> None:
        if self.recording:
            self.w_abs.append(abs(m.angular.z))


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--world", default="corridor")
    ap.add_argument("--timeout", type=float, default=600.0)
    a = ap.parse_args()

    rclpy.init()
    n = Metrics(a.world)
    t_start = time.monotonic()
    # 0) home 이외 상태 대기(출발 확인) → 1) goto:home 진입 = 랩 시작 → 2) home 벗어남 → 3) 다시 goto:home = 랩 끝
    phase = 0
    lap_t0 = 0.0
    while time.monotonic() - t_start < a.timeout:
        rclpy.spin_once(n, timeout_sec=0.1)
        s = n.status
        if s is None:
            continue
        s = s.lower()  # unity_plant 웨이포인트는 'Home'(Unity 경로 이름 그대로)
        if phase == 0 and s != "goto:home":
            phase = 1
        elif phase == 1 and s == "goto:home":
            phase = 2
            lap_t0 = time.monotonic()
            lap_t0_sim = n.get_clock().now()
            n.recording = True
            print(f"lap start at {n.pos}", flush=True)
        elif phase == 2 and s != "goto:home":
            phase = 3
        elif phase == 3 and s == "goto:home":
            lap = time.monotonic() - lap_t0
            lap_sim = (n.get_clock().now() - lap_t0_sim).nanoseconds * 1e-9
            mean_w = sum(n.w_abs) / len(n.w_abs) if n.w_abs else float("nan")
            print(
                f"world={a.world} lap_s={lap:.1f} mean_abs_w={mean_w:.3f} min_obst_m={n.min_obst:.2f} "
                f"falls={n.falls} off_ramp={n.off_ramp} lap_sim_s={lap_sim:.1f} max_tilt_deg={n.max_tilt:.1f}",
                flush=True,
            )
            break
    else:
        print(f"timeout: phase={phase} status={n.status} pos={n.pos} falls={n.falls} off_ramp={n.off_ramp}", flush=True)
    n.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
