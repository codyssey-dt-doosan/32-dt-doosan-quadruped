"""복도/공장 웨이포인트와 점검 정차점을 순회한다."""

from __future__ import annotations

import math
import json
import time
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String
import yaml

from patrol_path.route import PatrolRoute


class PatrolPathNode(Node):
    def __init__(self) -> None:
        super().__init__("patrol_path")
        self.declare_parameter("world", "corridor")
        self.declare_parameter("odom_timeout", 1.0)
        self.declare_parameter("repeat", True)
        self.declare_parameter("target_wall_seconds", 180.0)
        world = self.get_parameter("world").get_parameter_value().string_value

        share = Path(get_package_share_directory("patrol_path"))
        yaml_path = share / "config" / f"waypoints_{world}.yaml"
        with yaml_path.open(encoding="utf-8") as f:
            self._wps = yaml.safe_load(f)["waypoints"]

        self._route = PatrolRoute(self._wps, repeat=self.get_parameter("repeat").value)
        self._pose = None
        self._odom_time = None
        self._moving = False
        self._started_at = None
        self._home_since = None
        self._elapsed = None
        self._last_phase = None
        self.create_subscription(Odometry, "/odom", self.odom_cb, 10)
        self._goal_pub = self.create_publisher(PoseStamped, "/patrol/goal", 10)
        self._status_pub = self.create_publisher(String, "/mission/status", 10)
        self.create_timer(0.5, self._tick)
        self.get_logger().info(f"patrol_path started (태우) world={world} n={len(self._wps)}")

    def odom_cb(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        self._pose = (p.x, p.y)
        q = msg.pose.pose.orientation
        self._yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        self._odom_time = self.get_clock().now()
        v = msg.twist.twist.linear
        self._moving = math.hypot(v.x, v.y) >= 0.05
        if self._moving and self._started_at is None:
            self._started_at = time.monotonic()

    def _tick(self) -> None:
        now = self.get_clock().now()
        if self._odom_time is None or (now - self._odom_time).nanoseconds / 1e9 > self.get_parameter("odom_timeout").value:
            self._home_since = None
            self._elapsed = None
            self._route.suspend()
            self._goal_pub.publish(PoseStamped())
            status = String()
            status.data = "waiting:odom"
            self._status_pub.publish(status)
            return
        position, wp, phase = self._route.step(self._pose, now.nanoseconds / 1e9, getattr(self, "_yaw", None))
        if phase == "complete":
            at_home = math.dist(self._pose, position) < self._route.arrival_radius
            if at_home and not self._moving:
                if self._home_since is None:
                    self._home_since = now.nanoseconds / 1e9
                if now.nanoseconds / 1e9 - self._home_since < 2.0:
                    phase = "settling"
                elif self._elapsed is None and self._started_at is not None:
                    self._elapsed = time.monotonic() - self._started_at
            else:
                self._home_since = None
                self._elapsed = None
                phase = "settling"
        elapsed = self._elapsed if self._elapsed is not None else (time.monotonic() - self._started_at if self._started_at is not None else 0.0)
        if not self._route.repeat:
            target = self.get_parameter("target_wall_seconds").value
            met = elapsed <= target if phase == 'complete' else (False if elapsed > target else None)
            Path('/tmp/patrol-timing.json').write_text(json.dumps({'phase': phase, 'waypoint': wp['name'], 'completed': phase == 'complete', 'elapsed_wall_seconds': elapsed, 'target_wall_seconds': target, 'target_met': met}, indent=2))

        goal = PoseStamped()
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.header.frame_id = "map_inspect_align" if phase == "align" else "map"
        goal.pose.position.x = float(position[0])
        goal.pose.position.y = float(position[1])
        yaw = float(wp["yaw"])
        goal.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.orientation.w = math.cos(yaw / 2.0)
        self._goal_pub.publish(goal)

        status = String()
        status_phase = "inspect" if phase == "dwell" and wp.get("align_yaw", False) else phase
        status.data = f"{status_phase}:{wp['name']}"
        if status.data != self._last_phase:
            self._last_phase = status.data
            self.get_logger().info(status.data)
        self._status_pub.publish(status)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PatrolPathNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
