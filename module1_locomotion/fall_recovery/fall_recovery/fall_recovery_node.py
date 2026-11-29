"""IMU로 전도를 감지하고 제자리 기립시킨다. 상태는 /fall_recovery/status.

mode:=set_pose(기본): Gazebo 포즈 리셋(순간이동). mode:=joint(walk.launch fall_mode:=joint): /imu 콜백(200 Hz)이
상태 기계와 /walk/joint_cmd를 맡는다 — fallen·failed 감쇠, recovering 기립 정책, recovered 뒤 보행 노드 첫 명령까지
마지막 기립 명령(핸드오버). 그 밖(idle 등)에는 아무것도 내지 않는다(보행 노드 차례).
"""

import math
import re
import subprocess

from pathlib import Path

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float64MultiArray, String

from mpc_controller import sim2sim
from mpc_controller.joint_servo import pack_cmd
from mpc_controller.rl_obs import Q_NOM12, joints_by_name, projected_gravity

from fall_recovery.joint_recovery import Handover, RecoveryRunner, damp_cmd, is_walker_cmd, load_recovery

# 핸드오버 감지용 /walk/joint_cmd 구독: 자기 명령(200 Hz)도 돌아오므로 깊이 1이면 같은 틱 보행 노드 명령이 밀린다
WALK_CMD_SUB_QOS = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)

IDLE = "idle"
FALLEN = "fallen"
RECOVERING = "recovering"
RECOVERED = "recovered"
FAILED = "failed"


def tilt_deg(qx: float, qy: float, qz: float, qw: float) -> float:
    """쿼터니언 → max(|roll|, |pitch|) [deg]."""
    roll = math.atan2(2 * (qw * qx + qy * qz), 1 - 2 * (qx * qx + qy * qy))
    sp = max(-1.0, min(1.0, 2 * (qw * qy - qz * qx)))
    pitch = math.asin(sp)
    return math.degrees(max(abs(roll), abs(pitch)))


def tilt_acos_deg(qx: float, qy: float, qz: float, qw: float) -> float:
    """몸체 z축과 연직의 각 acos(R[2,2]) [deg] — 보행 노드와 같은 식. 뒤집힘(180°)도 구분한다."""
    n2 = qx * qx + qy * qy + qz * qz + qw * qw
    return math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (qx * qx + qy * qy) / n2))))


def pose_near_nominal(q, q_nom, tol: float) -> bool:
    return q is not None and float(np.max(np.abs(np.asarray(q) - np.asarray(q_nom)))) <= tol


def joint_publish(state: str, handover_active: bool) -> str:
    if state in (FALLEN, FAILED):
        return "damp"
    if state == RECOVERING:
        return "policy"
    return "hold_last" if state == RECOVERED and handover_active else "none"


def joint_command(state, handover_active, q, policy_cmd, last_cmd, now):
    """mode:=joint 발행 결정. None이면 내지 않는다. 감쇠 폴백은 활성 구간(joint_publish != none)에서만."""
    kind = joint_publish(state, handover_active)
    if kind == "none":
        return None
    if kind == "policy" and q is not None and policy_cmd is not None:
        return pack_cmd(now, *policy_cmd, 0.0)
    if kind == "hold_last" and last_cmd is not None:
        return [float(now), *last_cmd[1:]]
    return damp_cmd(now)


class FallStateMachine:
    """시각 t[s]·기울기 tilt[deg]를 받아 전이. update()가 True면 지금 reset_pose를 불러야 한다."""

    def __init__(
        self,
        fall_deg: float,
        upright_deg: float,
        debounce: float,
        recover_delay: float,
        max_retries: int,
        reset_timeout: float = 5.0,
        upright_hold: float = 0.5,
        recovered_hold: float = 2.0,
    ) -> None:
        self.fall_deg = fall_deg
        self.upright_deg = upright_deg
        self.debounce = debounce
        self.recover_delay = recover_delay
        self.max_retries = max_retries
        self.reset_timeout = reset_timeout
        self.upright_hold = upright_hold
        self.recovered_hold = recovered_hold
        self.state = IDLE
        self.retries = 0
        self._tilt_since: float | None = None
        self._fallen_at = 0.0
        self._reset_at = 0.0
        self._upright_since: float | None = None
        self._recovered_at = 0.0

    def reset_failed(self) -> None:
        self._reset_at = -math.inf

    def _start_reset(self, t: float) -> bool:
        if self.retries >= self.max_retries:
            self.state = FAILED
            return False
        self.retries += 1
        self.state = RECOVERING
        self._reset_at = t
        self._upright_since = None
        return True

    def update(self, t: float, tilt: float, pose_ok: bool = True) -> bool:
        if self.state == IDLE:
            if tilt > self.fall_deg:
                if self._tilt_since is None:
                    self._tilt_since = t
                elif t - self._tilt_since >= self.debounce:
                    self.state = FALLEN
                    self._fallen_at = t
                    self.retries = 0
            else:
                self._tilt_since = None
            return False

        if self.state == FALLEN:
            if t - self._fallen_at >= self.recover_delay:
                return self._start_reset(t)
            return False

        if self.state == RECOVERING:
            if tilt < self.upright_deg and pose_ok:
                if self._upright_since is None:
                    self._upright_since = t
                elif t - self._upright_since >= self.upright_hold:
                    self.state = RECOVERED
                    self._recovered_at = t
                    return False
            else:
                self._upright_since = None
            if t - self._reset_at >= self.reset_timeout:
                return self._start_reset(t)
            return False

        if self.state == RECOVERED:
            if t - self._recovered_at >= self.recovered_hold:
                self.state = IDLE
                self._tilt_since = None
            return False

        return False  # FAILED: 고정


def set_pose_req(x: float, y: float, yaw: float, z: float, name: str = "go2") -> str:
    """gz.msgs.Pose 텍스트. roll/pitch=0, yaw만 유지."""
    qz = math.sin(yaw / 2)
    qw = math.cos(yaw / 2)
    return (
        f'name: "{name}", position: {{x: {x}, y: {y}, z: {z}}}, '
        f"orientation: {{x: 0.0, y: 0.0, z: {qz:.4f}, w: {qw:.4f}}}"
    )


LYING_Z = 0.1  # 넘어져 누운 몸체 원점의 바닥 위 높이(m, 근사)


def model_z(gz_model_out: str) -> float | None:
    """`gz model -m go2 -p` 출력에서 몸체 z. 형식이 다르면 None."""
    m = re.search(r"Pose \[ XYZ.*?\n\s*\[\s*(\S+)\s+(\S+)\s+(\S+)\]", gz_model_out)
    try:
        return float(m.group(3)) if m else None
    except ValueError:
        return None


def reset_z(stand_z: float, body_z: float | None) -> float:
    """기립 z. /odom이 2D라 바닥 높이를 모른다 — 누운 몸체가 stand_z보다 높으면 그만큼 올라온 바닥(경사로·플랫폼)으로 본다.
    평지(누운 몸체 ≤ stand_z+0.05)에서는 기존처럼 stand_z."""
    if body_z is None or body_z <= stand_z + 0.05:
        return stand_z
    return body_z - LYING_Z + stand_z


def set_pose_cmd(world: str, req: str) -> list[str]:
    return [
        "gz", "service", "-s", f"/world/{world}/set_pose",
        "--reqtype", "gz.msgs.Pose", "--reptype", "gz.msgs.Boolean",
        "--timeout", "1000", "--req", req,
    ]


class FallRecoveryNode(Node):
    def __init__(self) -> None:
        super().__init__("fall_recovery")
        self.declare_parameter("world", "corridor")
        self.declare_parameter("fall_deg", 60.0)
        self.declare_parameter("upright_deg", 20.0)
        self.declare_parameter("debounce", 0.3)
        self.declare_parameter("recover_delay", 1.5)
        self.declare_parameter("max_retries", 3)
        self.declare_parameter("stand_z", 0.4)
        self.declare_parameter("reset_timeout", 5.0)
        self.declare_parameter("mode", "set_pose")
        self.declare_parameter("policy", "recovery_v1.npz")
        self.declare_parameter("pose_tol", 0.45)
        self.declare_parameter("handover_cap", 0.2)
        self.mode = self.get_parameter("mode").value
        if self.mode not in ("set_pose", "joint"):
            raise ValueError(f"mode는 set_pose|joint: {self.mode!r}")

        self.sm = FallStateMachine(
            fall_deg=self.get_parameter("fall_deg").value,
            upright_deg=self.get_parameter("upright_deg").value,
            debounce=self.get_parameter("debounce").value,
            recover_delay=self.get_parameter("recover_delay").value,
            max_retries=self.get_parameter("max_retries").value,
            reset_timeout=self.get_parameter("reset_timeout").value,
        )
        self.tilt: float | None = None
        self.odom_msg: Odometry | None = None

        self.pub = self.create_publisher(String, "/fall_recovery/status", 10)
        if self.mode == "joint":
            self._init_joint()
        else:
            self.create_subscription(Imu, "/imu", self.imu_cb, 10)
            self.create_subscription(Odometry, "/odom", self.odom_cb, 10)
            self.create_timer(0.1, self._tick)
        self.create_timer(0.5, self._publish_status)
        self.get_logger().info(f"fall_recovery started (도훈, mode={self.mode})")

    def _init_joint(self) -> None:
        from mpc_controller.rl_node import resolve_policy  # 정책 경로 규칙을 rl_node와 같게

        try:
            path = resolve_policy(self.get_parameter("policy").value, Path(get_package_share_directory("mpc_controller")))
            policy, self.cfg = load_recovery(path, sim2sim.load())
        except (FileNotFoundError, ValueError) as e:
            self.get_logger().error(str(e))
            raise SystemExit(1)
        self.runner = RecoveryRunner(policy, self.cfg)
        self.handover = Handover(self.get_parameter("handover_cap").value)
        self.pose_tol = self.get_parameter("pose_tol").value
        self.q = self.qd = None
        self.last_cmd = None
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.cmd_pub = self.create_publisher(Float64MultiArray, "/walk/joint_cmd", qos)
        self.create_subscription(Float64MultiArray, "/walk/joint_cmd", self._walk_cmd_cb, WALK_CMD_SUB_QOS)
        self.create_subscription(JointState, "/joint_states", self._joint_cb, 1)
        self.create_subscription(Imu, "/imu", self._imu_joint, 10)
        self.get_logger().info(f"기립 정책 {path} kp={self.cfg['kp']} kd={self.cfg['kd']}")

    def _joint_cb(self, msg: JointState) -> None:
        r = joints_by_name(msg.name, msg.position, msg.velocity)
        if r is not None:
            self.q, self.qd = r

    def _walk_cmd_cb(self, msg: Float64MultiArray) -> None:
        if len(msg.data) > 13 and is_walker_cmd(msg.data, self.cfg["kp"]):
            self.handover.seen()

    def _imu_joint(self, msg: Imu) -> None:
        """200 Hz: 상태 기계 → 발행. IMU 무효면 상태 기계는 그대로, 활성 구간이면 감쇠만."""
        now = self._now()
        o, av = msg.orientation, msg.angular_velocity
        grav = projected_gravity([o.x, o.y, o.z, o.w])
        if grav is not None:
            self.tilt = tilt_acos_deg(o.x, o.y, o.z, o.w)
            prev = self.sm.state
            if self.sm.update(now, self.tilt, pose_near_nominal(self.q, Q_NOM12, self.pose_tol)):
                self.runner.reset()
                self.get_logger().info(f"관절 기립 시도 {self.sm.retries}/{self.sm.max_retries}")
            if self.sm.state != prev:
                self.get_logger().info(f"상태 {prev} → {self.sm.state} (tilt {self.tilt:.1f}°)")
                self._publish_status()
                if self.sm.state == RECOVERED:
                    self.handover.start(now)
        policy_cmd = None
        if self.sm.state == RECOVERING and grav is not None and self.q is not None:
            policy_cmd = self.runner.step(np.array([av.x, av.y, av.z]), grav, self.q, self.qd)
        out = joint_command(self.sm.state, self.handover.active(now), self.q, policy_cmd, self.last_cmd, now)
        if out is None:
            return
        if policy_cmd is not None:
            self.last_cmd = out
        self.cmd_pub.publish(Float64MultiArray(data=out))

    def imu_cb(self, msg: Imu) -> None:
        q = msg.orientation
        self.tilt = tilt_deg(q.x, q.y, q.z, q.w)

    def odom_cb(self, msg: Odometry) -> None:
        self.odom_msg = msg

    def _publish_status(self) -> None:
        out = String()
        out.data = self.sm.state
        self.pub.publish(out)

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def reset_pose(self) -> bool:
        """제자리 기립: odom x, y, yaw 유지, z=reset_z(바닥이 올라온 곳이면 그 위). 성공 시 True."""
        # ponytail: gz CLI subprocess. 유니티가 물리 맡거나 서비스 브리지로 가면 이 함수만 교체
        if self.odom_msg is None:
            self.get_logger().warn("odom 없음, 리셋 보류")
            return False
        p = self.odom_msg.pose.pose.position
        q = self.odom_msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        world = self.get_parameter("world").value
        try:  # 몸체 z는 gz에만 있다(/odom·/tf는 2D). 실패하면 stand_z(평지 가정)
            body_z = model_z(subprocess.run(["gz", "model", "-m", "go2", "-p"], capture_output=True, text=True, timeout=5.0).stdout)
        except (subprocess.TimeoutExpired, OSError):
            body_z = None
        z = reset_z(self.get_parameter("stand_z").value, body_z)
        cmd = set_pose_cmd(world, set_pose_req(p.x, p.y, yaw, z))
        try:
            r = subprocess.run(cmd, capture_output=True, text=True, timeout=2.0)
        except (subprocess.TimeoutExpired, OSError) as e:
            self.get_logger().error(f"set_pose 호출 실패: {e}")
            return False
        ok = r.returncode == 0 and "true" in r.stdout.lower()
        if not ok:
            self.get_logger().error(
                f"set_pose 거부: rc={r.returncode} out={r.stdout.strip()} err={r.stderr.strip()}"
            )
        return ok

    def _tick(self) -> None:
        if self.tilt is None:
            return
        prev = self.sm.state
        need_reset = self.sm.update(self._now(), self.tilt)
        if need_reset:
            self.get_logger().info(f"포즈 리셋 시도 {self.sm.retries}/{self.sm.max_retries}")
            if not self.reset_pose():
                self.sm.reset_failed()
        if self.sm.state != prev:
            self.get_logger().info(f"상태 {prev} → {self.sm.state} (tilt {self.tilt:.1f}°)")
            self._publish_status()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FallRecoveryNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
