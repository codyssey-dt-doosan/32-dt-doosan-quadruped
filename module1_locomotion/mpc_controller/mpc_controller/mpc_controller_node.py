"""elevation map 위에서 goal(return_to_home > source_seeking > patrol)로 가는 /cmd_vel. planner=mpc(샘플링 MPC, 기본) | heading_scan(지평 1스텝 폴백)."""

import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32MultiArray, String
from mpc_controller.stability import StabilityGovernor, attitude


def wrap_angle(a: float) -> float:
    """(-pi, pi]로 감음."""
    r = a % (2 * math.pi)
    if r > math.pi:
        r -= 2 * math.pi
    return r


def wrap_angle_arr(a: np.ndarray) -> np.ndarray:
    """벡터판 wrap_angle: [-pi, pi)."""
    return (a + np.pi) % (2 * np.pi) - np.pi


def scan_offsets(scan_max: float, scan_step: float) -> list[float]:
    """후보 헤딩 오프셋 [0, +step, -step, +2step, -2step, …], |offset| <= scan_max. step<=0이면 [0]."""
    k_max = int(scan_max / scan_step + 1e-9) if scan_step > 0 else 0  # 35°/7° = 4.999… 방지
    return [0.0] + [s * k * scan_step for k in range(1, k_max + 1) for s in (1.0, -1.0)]


# 지평 1스텝 헤딩 스캔. planner=heading_scan 폴백·비교용
def pick_heading(
    grid: np.ndarray,
    goal_rel: float,
    resolution: float,
    size: float,
    lookahead: float,
    half_width: float,
    obstacle_h: float,
    scan_max: float,
    scan_step: float,
    prev: float | None = None,
    hysteresis: float = 0.0,
) -> float | None:
    """로봇 프레임 헤딩(rad) 반환. goal_rel에 가까운 순서로 후보 검사, 전부 막히면 None.
    prev(직전 선택 헤딩, 로봇 프레임)가 여전히 자유이고 goal 오차가 최적 후보보다 hysteresis 이상 나쁘지 않으면 prev 유지
    (좌/우 동률 후보가 틱마다 번갈아 뽑히는 채터링 방지). hysteresis 0이면 기존 동작.

    후보 = goal_rel + [0, +step, -step, +2step, -2step, ...] (|offset| <= scan_max).
    후보 h가 막힘 = 그리드 셀 중 (값이 NaN 아니고) 값 > obstacle_h 이고
      along = cx*cos(h) + cy*sin(h) 가 [0, lookahead] 이고
      |lateral| = |-cx*sin(h) + cy*cos(h)| <= half_width
    인 셀이 하나라도 있음. (cx, cy)는 셀 중심: x=(col+0.5)*res-size/2, y=(row+0.5)*res-size/2.
    """
    n = grid.shape[0]
    centers = (np.arange(n) + 0.5) * resolution - size / 2
    cx, cy = np.meshgrid(centers, centers)  # cx: col(전방 x), cy: row(좌우 y)
    occ = ~np.isnan(grid) & (grid > obstacle_h)
    cx_occ, cy_occ = cx[occ], cy[occ]

    def blocked(h: float) -> bool:
        along = cx_occ * math.cos(h) + cy_occ * math.sin(h)
        lateral = -cx_occ * math.sin(h) + cy_occ * math.cos(h)
        return bool(np.any((along >= 0) & (along <= lookahead) & (np.abs(lateral) <= half_width)))

    for off in scan_offsets(scan_max, scan_step):
        h = wrap_angle(goal_rel + off)
        if not blocked(h):
            if prev is not None:
                prev_off = abs(wrap_angle(prev - goal_rel))
                # 1e-9: 동률·hysteresis 0이면 새 후보(기존 동작)
                if prev_off <= scan_max and prev_off + 1e-9 < abs(off) + hysteresis and not blocked(prev):
                    return prev
            return h
    return None


def goal_to_cmd(
    dist: float, heading: float, v_max: float, w_max: float, k_ang: float, stop_dist: float
) -> tuple[float, float]:
    """(v, w). dist < stop_dist → (0, 0).
    w = clip(k_ang*heading, -w_max, w_max), v = v_max*max(0, cos(heading))."""
    if dist < stop_dist:
        return (0.0, 0.0)
    w = max(-w_max, min(w_max, k_ang * heading))
    v = v_max * max(0.0, math.cos(heading))
    return (v, w)


def blocked_cmd(goal_rel: float, w_max: float) -> tuple[float, float]:
    """헤딩 스캔이 전부 막혔을 때 제자리 선회 명령. goal_rel 부호 방향으로 w_max 선회(0이면 +)."""
    w = math.copysign(w_max, goal_rel if goal_rel != 0.0 else 1.0)
    return (0.0, w)


def grid_matches(grid: np.ndarray, resolution: float, size: float) -> bool:
    """elevation_map 셀 수가 이 노드의 resolution/size와 맞는지. 한쪽만 바꾸면 기하가 조용히 틀어지므로 거부용."""
    n = int(round(size / resolution))
    return grid.shape == (n, n)


def pick_goal_index(frame_ids: list[str | None], ages: list[float | None], timeout: float) -> int | None:
    """우선순위 순 goal 목록에서 첫 활성 goal 인덱스. 활성 = frame_id != "" 이고 age <= timeout. 없으면 None.
    frame_id 빈 값 = 발행자가 비활성(채현 스텁·임무 없음) 계약."""
    for i, (fid, age) in enumerate(zip(frame_ids, ages)):
        if fid and age is not None and age <= timeout:
            return i
    return None


HALT_STATES = frozenset({"fallen", "recovering", "failed"})


def halt_for_fall(status: str | None) -> bool:
    """fall_recovery 상태가 전도·회복 중이면 True. None(미수신)은 주행."""
    return status in HALT_STATES


def inflate(occ: np.ndarray, radius: float) -> np.ndarray:
    """bool 점유 그리드를 유클리드 반경 radius(셀 단위, 원판)만큼 팽창. 발자국 반경 보정용.
    정사각 창(체비쇼프)이면 대각선이 radius·√2까지 미쳐 0.9 m 통로를 닫았음(2026-09-21 corridor 실측)."""
    if radius <= 0:
        return occ.copy()
    cells = int(math.ceil(radius))
    n = occ.shape[0]
    pad = np.zeros((n + 2 * cells, n + 2 * cells), dtype=bool)
    pad[cells : cells + n, cells : cells + n] = occ
    out = np.zeros_like(occ, dtype=bool)
    for di in range(-cells, cells + 1):
        for dj in range(-cells, cells + 1):
            if di * di + dj * dj <= radius * radius:
                out |= pad[cells + di : cells + di + n, cells + dj : cells + dj + n]
    return out


def rollout(v: np.ndarray, w: np.ndarray, dt: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """유니사이클 롤아웃. v, w: (M, H) 스텝별 입력. 반환 x, y, theta: (M, H) 각 스텝 후 포즈, 시작 (0,0,0).
    스텝 k 이동은 스텝 시작 헤딩 theta_{k-1}로 계산."""
    theta = np.cumsum(w * dt, axis=1)
    theta_prev = np.concatenate([np.zeros((v.shape[0], 1)), theta[:, :-1]], axis=1)
    x = np.cumsum(v * np.cos(theta_prev) * dt, axis=1)
    y = np.cumsum(v * np.sin(theta_prev) * dt, axis=1)
    return x, y, theta


def reference_goal(dist: float, heading: float, lookahead: float) -> tuple[float, float]:
    """MPC 가상 goal: 헤딩 스캔이 준 자유 헤딩 방향으로 min(dist, lookahead) 지점(로봇 프레임).
    실제 goal을 직접 주면 2 s 지평이 근시안이라 장애물 앞 포켓에 갇힘(2026-09-17 corridor 실측)."""
    r = min(dist, lookahead)
    return (r * math.cos(heading), r * math.sin(heading))


def body_tilt_deg(qx: float, qy: float, qz: float, qw: float) -> float:
    """쿼터니언 → max(|roll|, |pitch|) [deg]. fall_recovery.tilt_deg와 같은 식 — 그 패키지를 import하면
    install을 source하지 않은 셸에서 pytest가 깨진다."""
    roll = math.atan2(2 * (qw * qx + qy * qz), 1 - 2 * (qx * qx + qy * qy))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (qw * qy - qz * qx))))
    return math.degrees(max(abs(roll), abs(pitch)))


def slope_state(tilt: float, on_slope: bool, enter_deg: float, exit_deg: float) -> bool:
    """경사 판정 히스테리시스. 꺼짐이면 tilt > enter_deg에서 켜짐, 켜짐이면 tilt >= exit_deg인 동안 유지."""
    return tilt >= exit_deg if on_slope else tilt > enter_deg


def front_clearance(grid: np.ndarray, resolution: float, size: float, obstacle_h: float) -> float:
    """로봇 프레임 전방 반평면(x >= 0) 점유 셀(NaN 아니고 > obstacle_h)까지 최근접 거리. 없으면 inf.
    셀 중심은 pick_heading과 같다."""
    n = grid.shape[0]
    centers = (np.arange(n) + 0.5) * resolution - size / 2
    cx, cy = np.meshgrid(centers, centers)
    occ = ~np.isnan(grid) & (grid > obstacle_h) & (cx >= 0)
    return float(np.hypot(cx[occ], cy[occ]).min()) if occ.any() else math.inf


def speed_cap(
    v_max: float,
    v_slow: float,
    on_slope: bool,
    heading: float,
    clearance: float,
    turn_lo: float,
    turn_hi: float,
    near_lo: float,
    near_hi: float,
    v_slope: float | None = None,
) -> tuple[float, str]:
    """상황별 속도 상한 (v_cap, 원인). 원인 "slope"|"turn"|"near", 전부 v_max면 "". 동률이면 slope → turn → near.
    회전: |heading| turn_lo → turn_hi에서 v_max → v_slow 선형, 근접: clearance near_hi → near_lo에서 같은 식.
    hi <= lo면 lo에서 바로 v_slow(계단) — 런타임 param set 오설정에 0 나눗셈으로 타이머가 죽지 않게."""
    v_slow = min(v_slow, v_max)

    def lerp(t: float) -> float:
        return v_max + (v_slow - v_max) * min(1.0, max(0.0, t))

    a = abs(heading)
    turn = lerp((a - turn_lo) / (turn_hi - turn_lo)) if turn_hi > turn_lo else (v_slow if a >= turn_lo else v_max)
    near = (
        lerp((near_hi - clearance) / (near_hi - near_lo))
        if near_hi > near_lo
        else (v_slow if clearance <= near_lo else v_max)
    )
    best, why = v_max, ""
    slope = v_slow if v_slope is None else min(v_max, max(0.0, v_slope))
    for v, name in ((slope if on_slope else v_max, "slope"), (turn, "turn"), (near, "near")):
        if v < best:
            best, why = v, name
    return best, why


# ponytail: 샘플링 MPC(2구간 입력 729시퀀스). 동역학·접지력 MPC 필요하면 planner 값 추가해 같은 계약으로 별도 함수
def plan_mpc(
    grid: np.ndarray,
    goal_xy: tuple[float, float],
    *,
    resolution: float,
    size: float,
    v_max: float,
    w_max: float,
    half_width: float,
    obstacle_h: float,
    horizon: int,
    dt: float,
    n_w: int,
    w_turn: float,
    w_head: float = 0.5,
    v_min: float = 0.0,
) -> tuple[float, float] | None:
    """로봇 프레임 goal_xy로 가는 (v, w) 첫 명령. 유니사이클 지평 horizon×dt, 2구간 (v,w) 샘플링.
    v 후보 {0, v_max/2, v_max} + (v_min < 0이면 후진 v_min). 기본 후진 없음 — 포켓 갇힘 재발 시 v_min=-0.25.
    충돌 = 원본 장애물 셀 위 포즈, 또는 발자국 반경(half_width) 원판 팽창 셀에 새로 진입. 정지 시퀀스 제외. 유효 시퀀스 없으면 None.
    비용 = 지평 goal 거리 평균 + w_head·|종단 heading 오차| + w_turn·Σ|w|dt."""
    n = grid.shape[0]
    raw = ~np.isnan(grid) & (grid > obstacle_h)
    occ = inflate(raw, half_width / resolution)

    vs = np.array([0.0, v_max / 2, v_max] + ([v_min] if v_min < 0 else []))
    ws = np.linspace(-w_max, w_max, n_w)
    V, W = np.meshgrid(vs, ws, indexing="ij")
    cand = np.stack([V.ravel(), W.ravel()], axis=1)  # (m, 2)
    m = len(cand)
    i1, i2 = np.meshgrid(np.arange(m), np.arange(m), indexing="ij")
    i1, i2 = i1.ravel(), i2.ravel()  # (m*m,)
    h1 = horizon // 2
    h2 = horizon - h1
    v_seq = np.concatenate([np.repeat(cand[i1, 0:1], h1, axis=1), np.repeat(cand[i2, 0:1], h2, axis=1)], axis=1)
    w_seq = np.concatenate([np.repeat(cand[i1, 1:2], h1, axis=1), np.repeat(cand[i2, 1:2], h2, axis=1)], axis=1)

    x, y, theta = rollout(v_seq, w_seq, dt)
    col = np.floor((x + size / 2) / resolution).astype(int)
    row = np.floor((y + size / 2) / resolution).astype(int)
    inside = (col >= 0) & (col < n) & (row >= 0) & (row < n)
    hit_raw = np.zeros(x.shape, dtype=bool)
    hit_raw[inside] = raw[row[inside], col[inside]]
    hit = np.zeros(x.shape, dtype=bool)
    hit[inside] = occ[row[inside], col[inside]]
    # 원본 장애물 셀은 항상 충돌. 팽창 셀은 '진입'만 금지 — 시작이 이미 팽창 안이면 나가는 시퀀스를 허용해야
    # 제자리 회전(None)으로 영구 갇히지 않음
    c0 = int(size / 2 / resolution)
    start_in = bool(occ[c0, c0]) if 0 <= c0 < n else False
    prev_hit = np.concatenate([np.full((hit.shape[0], 1), start_in), hit[:, :-1]], axis=1)
    entering = hit & ~prev_hit
    stationary = (cand[i1, 0] == 0.0) & (cand[i2, 0] == 0.0)
    valid = ~hit_raw.any(axis=1) & ~entering.any(axis=1) & ~stationary
    if not valid.any():
        return None

    gx, gy = goal_xy
    # 지평 평균 거리(종단 거리만 쓰면 goal 근처에서 '대기 후 전진'이 '전진 후 대기'와 동률 → 정지 명령 선택 → 영구 정지)
    # heading 항: goal이 뒤에 있으면 2 s 안엔 전진이 거리를 늘려 회전 페널티가 이김 → (0,0) 영구 정지. 회전을 보상해야 함
    head_err = np.abs(wrap_angle_arr(np.arctan2(gy - y[:, -1], gx - x[:, -1]) - theta[:, -1]))
    cost = (
        np.hypot(x - gx, y - gy).mean(axis=1)
        + w_head * head_err
        + w_turn * np.abs(w_seq).sum(axis=1) * dt
    )
    cost[~valid] = np.inf
    k = int(np.argmin(cost))
    return (float(v_seq[k, 0]), float(w_seq[k, 0]))


class MpcControllerNode(Node):
    def __init__(self) -> None:
        super().__init__("mpc_controller")
        self.declare_parameter("world", "corridor")  # launch가 넘김, 사용 안 함
        # 우선순위 순. frame_id 빈 PoseStamped = 비활성
        self.declare_parameter("goal_topics", ["/return_to_home/goal", "/source_seeking/goal", "/patrol/goal"])
        self.declare_parameter("v_max", 0.5)
        self.declare_parameter("w_max", 1.0)
        self.declare_parameter("k_ang", 1.5)
        self.declare_parameter("align_before_drive_deg", 180.0)
        self.declare_parameter("stability_guard", False)
        self.declare_parameter("stop_dist", 0.3)
        self.declare_parameter("lookahead", 1.5)
        self.declare_parameter("half_width", 0.35)
        self.declare_parameter("obstacle_h", 0.15)
        self.declare_parameter("scan_max_deg", 60.0)
        self.declare_parameter("scan_step_deg", 10.0)
        self.declare_parameter("hysteresis_deg", 15.0)  # 직전 헤딩이 이만큼 이상 나쁘지 않으면 유지(채터링 방지)
        self.declare_parameter("timeout", 1.0)
        self.declare_parameter("fall_timeout", 2.0)  # status 2 Hz. fall_recovery 죽으면 이 시간 후 주행 복귀
        self.declare_parameter("planner", "mpc")  # mpc | heading_scan
        self.declare_parameter("horizon", 10)
        self.declare_parameter("dt", 0.2)
        self.declare_parameter("n_w", 9)
        self.declare_parameter("w_turn", 0.1)
        self.declare_parameter("w_head", 0.5)
        self.declare_parameter("v_min", 0.0)  # <0이면 후진 후보 추가(예 -0.25). 기본 끔
        self.declare_parameter("resolution", 0.1)  # full_system map_resolution/map_size가 elevation_map과 같이 넘김
        self.declare_parameter("size", 4.0)
        # 상황별 속도 상한(옵트인): 경사·회전·전방 근접에서 v_slow, 평지 직진은 v_max
        self.declare_parameter("speed_schedule", False)
        self.declare_parameter("v_slow", 0.5)
        self.declare_parameter("v_slope", -1.0)  # 음수면 기존 v_slow를 경사에도 사용
        # false면 경사 감속만 끔(회전·근접은 유지) — 다리 구동 walk_node는 auto gait가 경사를 맡는다(crawl 전환·crawl 상한 0.2 m/s)
        self.declare_parameter("slope_cap", True)
        self.declare_parameter("slope_enter_deg", 4.0)  # 진입/해제 히스테리시스 — 평지 gait 흔들림 최대 2.2°
        self.declare_parameter("slope_exit_deg", 2.5)
        self.declare_parameter("turn_lo_deg", 15.0)  # 참조 헤딩 |h| 15→45°에서 v_max→v_slow
        self.declare_parameter("turn_hi_deg", 45.0)
        self.declare_parameter("near_lo", 0.55)  # 전방 최근접 장애물 0.75→0.55 m에서 v_max→v_slow
        self.declare_parameter("near_hi", 0.75)

        self.goal_topics: list[str] = list(self.get_parameter("goal_topics").value)
        self.goal_msgs: list[PoseStamped | None] = [None] * len(self.goal_topics)
        self.goal_times = [None] * len(self.goal_topics)
        self._goal_idx: int | None = None
        self.odom_msg: Odometry | None = None
        self.odom_time = None
        self.grid: np.ndarray | None = None
        self.grid_time = None
        self._blocked = False
        self._prev_h_world: float | None = None  # 직전 선택 헤딩(월드 프레임, 히스테리시스용)
        self._grid_warned = False
        self._plan_ms_sum = 0.0
        self._plan_ms_max = 0.0
        self._plan_count = 0
        self.fall_status: str | None = None
        self.fall_time = None
        self.imu_q: tuple[float, float, float, float] | None = None
        self.imu_time = None
        self.imu_attitude = None
        self._stability = StabilityGovernor()
        self._on_slope = False
        self._cap_ticks = {"": 0, "slope": 0, "turn": 0, "near": 0}

        for i, topic in enumerate(self.goal_topics):
            self.create_subscription(PoseStamped, topic, lambda msg, i=i: self.goal_cb(i, msg), 10)
        self.create_subscription(Odometry, "/odom", self.odom_cb, 10)
        self.create_subscription(Float32MultiArray, "/elevation_map", self.elevation_map_cb, 10)
        self.create_subscription(String, "/fall_recovery/status", self.fall_status_cb, 10)
        self.create_subscription(Imu, "/imu", self.imu_cb, 10)
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.stability_pub = self.create_publisher(String, "/locomotion/stability", 10)
        self.create_timer(0.1, self._tick)
        self.get_logger().info(f"mpc_controller started (도훈) planner={self.get_parameter('planner').value}")

    def goal_cb(self, i: int, msg: PoseStamped) -> None:
        self.goal_msgs[i] = msg
        self.goal_times[i] = self.get_clock().now()

    def odom_cb(self, msg: Odometry) -> None:
        self.odom_msg = msg
        self.odom_time = self.get_clock().now()

    def imu_cb(self, msg: Imu) -> None:
        q = (msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w)
        rates = (msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z)
        self.imu_attitude = attitude(q, rates)
        if self.imu_attitude is not None:
            self.imu_q = q
            self.imu_time = self.get_clock().now()
        else:
            self.imu_time = None

    def fall_status_cb(self, msg: String) -> None:
        if halt_for_fall(msg.data) != halt_for_fall(self.fall_status):
            self.get_logger().info(
                f"fall_recovery {msg.data}: " + ("정지" if halt_for_fall(msg.data) else "주행 재개")
            )
        self.fall_status = msg.data
        self.fall_time = self.get_clock().now()

    def elevation_map_cb(self, msg: Float32MultiArray) -> None:
        try:
            rows, cols = msg.layout.dim[0].size, msg.layout.dim[1].size
            grid = np.array(msg.data, dtype=np.float32).reshape(rows, cols)
        except Exception as e:
            if not self._grid_warned:
                self._grid_warned = True
                self.get_logger().warn(f"elevation_map 메시지 형식 오류, 무시: {e}")
            return  # grid/grid_time 갱신 안 함 → 기존 timeout 경로가 정지시킴
        if not grid_matches(grid, self.get_parameter("resolution").value, self.get_parameter("size").value):
            if not self._grid_warned:
                self._grid_warned = True
                self.get_logger().error(
                    f"elevation_map {grid.shape} ≠ resolution/size 기대 셀 수. 런치 map_resolution/map_size 확인. 정지"
                )
            return
        self.grid = grid
        self.grid_time = self.get_clock().now()

    def _age(self, t) -> float | None:
        if t is None:
            return None
        return (self.get_clock().now() - t).nanoseconds / 1e9

    def _stale(self, t, timeout: float) -> bool:
        age = self._age(t)
        return age is None or age > timeout

    def _tick(self) -> None:
        fall_timeout = self.get_parameter("fall_timeout").value
        if not self._stale(self.fall_time, fall_timeout) and halt_for_fall(self.fall_status):
            self._stability.stop()
            self.pub.publish(Twist())
            return
        timeout = self.get_parameter("timeout").value
        idx = pick_goal_index(
            [m.header.frame_id if m else None for m in self.goal_msgs],
            [self._age(t) for t in self.goal_times],
            timeout,
        )
        if idx != self._goal_idx:
            self._goal_idx = idx
            self.get_logger().info("goal 없음: 정지" if idx is None else f"goal 소스 {self.goal_topics[idx]}")
        if idx is None or self._stale(self.odom_time, timeout) or self._stale(self.grid_time, timeout):
            self._stability.stop()
            self.pub.publish(Twist())
            return
        goal_msg = self.goal_msgs[idx]

        if goal_msg.header.frame_id == "map_inspect_align":
            q = self.odom_msg.pose.pose.orientation
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            target = goal_msg.pose.orientation
            desired = math.atan2(2*(target.w*target.z+target.x*target.y), 1-2*(target.y*target.y+target.z*target.z))
            error = wrap_angle(desired-yaw)
            cmd = Twist()
            if abs(error) > math.radians(5):
                cmd.angular.z = max(-0.5, min(0.5, 1.2*error))
            self._stability.stop()
            self.pub.publish(cmd)
            return

        resolution = self.get_parameter("resolution").value
        size = self.get_parameter("size").value
        lookahead = self.get_parameter("lookahead").value
        half_width = self.get_parameter("half_width").value
        obstacle_h = self.get_parameter("obstacle_h").value
        scan_max = math.radians(self.get_parameter("scan_max_deg").value)
        scan_step = math.radians(self.get_parameter("scan_step_deg").value)
        hysteresis = math.radians(self.get_parameter("hysteresis_deg").value)
        v_max = self.get_parameter("v_max").value
        w_max = self.get_parameter("w_max").value
        k_ang = self.get_parameter("k_ang").value
        stop_dist = self.get_parameter("stop_dist").value

        x = self.odom_msg.pose.pose.position.x
        y = self.odom_msg.pose.pose.position.y
        q = self.odom_msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

        gx = goal_msg.pose.position.x
        gy = goal_msg.pose.position.y
        dist = math.hypot(gx - x, gy - y)
        goal_rel = wrap_angle(math.atan2(gy - y, gx - x) - yaw)

        planner = self.get_parameter("planner").value
        t0 = time.perf_counter()
        prev = None if self._prev_h_world is None else wrap_angle(self._prev_h_world - yaw)
        h = pick_heading(
            self.grid, goal_rel, resolution, size, lookahead, half_width, obstacle_h, scan_max, scan_step,
            prev=prev, hysteresis=hysteresis,
        )
        self._prev_h_world = None if h is None else yaw + h
        v_cap = v_max
        if self.get_parameter("speed_schedule").value:
            if h is not None:
                # /imu가 끊기면 경사로 본다(감속이 안전한 쪽). /odom은 2D라 roll·pitch가 없다
                self._on_slope = self._stale(self.imu_time, timeout) or slope_state(
                    body_tilt_deg(*self.imu_q),
                    self._on_slope,
                    self.get_parameter("slope_enter_deg").value,
                    self.get_parameter("slope_exit_deg").value,
                )
                v_cap, reason = speed_cap(
                    v_max,
                    self.get_parameter("v_slow").value,
                    self._on_slope and self.get_parameter("slope_cap").value,
                    h,
                    front_clearance(self.grid, resolution, size, obstacle_h),
                    math.radians(self.get_parameter("turn_lo_deg").value),
                    math.radians(self.get_parameter("turn_hi_deg").value),
                    self.get_parameter("near_lo").value,
                    self.get_parameter("near_hi").value,
                    v_slope=(self.get_parameter("v_slope").value if self.get_parameter("v_slope").value >= 0 else None),
                )
                self._cap_ticks[reason] += 1
        elif self._on_slope or any(self._cap_ticks.values()):
            self._on_slope = False
            self._cap_ticks = dict.fromkeys(self._cap_ticks, 0)
        if planner == "mpc":
            if dist < stop_dist:
                res: tuple[float, float] | None = (0.0, 0.0)
            elif h is None:
                res = None
            else:
                res = plan_mpc(
                    self.grid,
                    reference_goal(dist, h, lookahead),
                    resolution=resolution,
                    size=size,
                    v_max=v_cap,
                    w_max=w_max,
                    half_width=half_width,
                    obstacle_h=obstacle_h,
                    horizon=self.get_parameter("horizon").value,
                    dt=self.get_parameter("dt").value,
                    n_w=self.get_parameter("n_w").value,
                    w_turn=self.get_parameter("w_turn").value,
                    w_head=self.get_parameter("w_head").value,
                    v_min=self.get_parameter("v_min").value,
                )
            blocked = res is None
            v, w = blocked_cmd(goal_rel, w_max) if blocked else res  # 막히면 제자리에서 goal 쪽으로 선회
        else:
            blocked = h is None
            v, w = blocked_cmd(goal_rel, w_max) if blocked else goal_to_cmd(dist, h, v_cap, w_max, k_ang, stop_dist)
        # A legged robot can keep pushing into a wall while a curved rollout
        # assumes instant yaw response. Align first when the free heading is far away.
        if h is not None and v > 0 and abs(h) > math.radians(self.get_parameter("align_before_drive_deg").value):
            v = 0.0
            w = math.copysign(w_max, h)
        ms = (time.perf_counter() - t0) * 1e3
        self._plan_ms_sum += ms
        self._plan_ms_max = max(self._plan_ms_max, ms)
        self._plan_count += 1
        if self._plan_count % 100 == 0:
            caps = ""
            n_cap = sum(self._cap_ticks.values())
            if n_cap:
                pct = {k: 100 * c / n_cap for k, c in self._cap_ticks.items()}
                caps = (
                    f", 속도 상한 비율 평지 {pct['']:.0f}% 경사 {pct['slope']:.0f}% "
                    f"회전 {pct['turn']:.0f}% 근접 {pct['near']:.0f}%"
                )
                self._cap_ticks = dict.fromkeys(self._cap_ticks, 0)
            self.get_logger().info(
                f"{planner} 계산 평균 {self._plan_ms_sum / 100:.1f} ms, 최대 {self._plan_ms_max:.1f} ms{caps}"
            )
            self._plan_ms_sum = 0.0
            self._plan_ms_max = 0.0

        if blocked != self._blocked:
            self._blocked = blocked
            if blocked:
                self.get_logger().info("경로 막힘: 제자리 회전으로 전환")
            else:
                self.get_logger().info("경로 재탐색: 계획 재개")

        if self.get_parameter("stability_guard").value:
            sample = None if self._stale(self.imu_time, 0.3) else self.imu_attitude
            v, w, status = self._stability.update(v, w, self.get_clock().now().nanoseconds / 1e9, sample)
            self.stability_pub.publish(String(data=status))
        cmd = Twist()
        cmd.linear.x = v
        cmd.angular.z = w
        self.pub.publish(cmd)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MpcControllerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
