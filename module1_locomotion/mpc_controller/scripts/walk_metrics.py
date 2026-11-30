#!/usr/bin/env python3
"""지평 MPC 보행 지표. walk.launch.py(gui:=false)가 뜨고 기동(≈6 s)이 끝난 뒤 실행.

  --cmd V W [S]     : (v, w)를 20 Hz로 S초 발행하며 pose/info 캡처 → 속도 추종·기울기·z 표준편차 (기준 1)
  --record F.csv S  : /cmd_vel을 S초 기록 (sim 시각 기준, 기본 구동 full_system 순찰 중 실행)
  --replay F.csv    : 기록을 sim 시각에 맞춰 재발행 → 보폭 창 평균 속도 추종 RMS(명령 변화 후 0.5 s 제외)·종점 오차 (기준 2)
  --replay-window S D : --replay 파일에서 S ≤ t < S+D 구간만 잘라 재영점(t -= S) 후 재생
  --slope DEG LEN   : x 구간(오르막/평지/내리막)별 속도·pitch·최대 기울기·횡 드리프트 (기준 3~5, --cmd와 같이)
  --course KIND [N] : stairs|pipes|plate 시험 코스 완주·횡 드리프트 (스펙 §5, --cmd와 같이, --slope와 배타). N = stairs_n·pipes_n
  --push N S [T]    : 걷는 중 T초(기본 5, sim)에 +y N을 S초 → 전도 0·최대 기울기 < 10°·clear 2 s 뒤 속도 오차 < 10% (--cmd와 같이)
판정 공통: hold 0, fail(첫 3틱 제외) 0, sat ≤ 50, mpc 평균 < 5 ms·p99 < 10 ms, 전도(tilt > 45°) 0, servo_stale 0.
"""
import argparse
import csv
import math
import os
import re
import sys
import tempfile
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import balance_metrics as bm  # noqa: E402
import trot_metrics as tm  # noqa: E402

SPAWN_X = -20.0
MPC_WARMUP_FAILS = 3
SAT_MAX = 50  # 1 kHz 틱 0.25%: 복합 최대 명령(0.5, 1.0)에서 27틱, 낙상·hold 무관(실측)


def parse_rows(text: str) -> list:
    return bm.parse_feet(text)


def _unwrap_deg(a: list) -> list:
    out = [a[0]]
    for v in a[1:]:
        d = v - out[-1]
        out.append(out[-1] + (d + 180.0) % 360.0 - 180.0)
    return out


def velocity_track(rows: list, v: float, w: float, after: float) -> dict:
    """행 (x, y, z, tilt, pitch, yaw, feet, t). after초 이후 몸체 헤딩 방향 속도·yaw 속도 평균."""
    t0 = rows[0][7]
    r = [q for q in rows if q[7] - t0 >= after]
    yaw = _unwrap_deg([q[5] for q in r])
    vs, ws = [], []
    for a, b, ya, yb in zip(r[:-1], r[1:], yaw[:-1], yaw[1:]):
        dt = b[7] - a[7]
        if dt <= 0:
            continue
        h = math.radians(ya)
        vs.append(((b[0] - a[0]) * math.cos(h) + (b[1] - a[1]) * math.sin(h)) / dt)
        ws.append(math.radians(yb - ya) / dt)
    z = [q[2] for q in r]
    zm = sum(z) / len(z)
    v_meas, w_meas = sum(vs) / len(vs), sum(ws) / len(ws)
    return {
        "v_meas": v_meas, "w_meas": w_meas,
        "err_v": abs(v_meas - v) / max(abs(v), 1e-9) if abs(v) > 1e-9 else abs(v_meas),
        "err_w": abs(w_meas - w) / max(abs(w), 1e-9) if abs(w) > 1e-9 else abs(w_meas),
        "tilt_max": max(q[3] for q in r), "z_mean": zm, "z_std": (sum((a - zm) ** 2 for a in z) / len(z)) ** 0.5,
    }


def servo_stats(lines: list) -> dict:
    """walk status 줄의 joint_servo 필드 → 루프 간격 p99 최댓값(기동 3줄 제외)·끊김·거부(마지막 줄)."""
    rows = [re.search(r"servo_gap_ms=[\d.]+/([\d.]+)/[\d.]+ servo_stale=(\d+) servo_reject=(\d+)", l) for l in lines]
    rows = [m for m in rows if m]
    if not rows:
        return {}
    tail = rows[3:] or rows
    return {"servo_gap_p99_max": max(float(m.group(1)) for m in tail), "servo_stale": int(rows[-1].group(2)), "servo_reject": int(rows[-1].group(3))}


def log_stats(path: str) -> dict:
    st = bm.log_stats(path)
    lines = [l for l in Path(path).read_text(encoding="utf-8", errors="ignore").splitlines() if "status mode=" in l]
    if lines:
        st.update(servo_stats(lines))
        m = re.search(r"ik_fail=(\d+) ik_clamp=(\d+) phase=([\d.]+) active=(\d)", lines[-1])
        if m:
            st.update({"ik_fail": int(m.group(1)), "ik_clamp": int(m.group(2)), "active": int(m.group(4))})
        t = re.search(r"td_ms=(\S+) scuff=(\d+) hjump=(\d+)", lines[-1])
        if t:
            st.update({"td_ms": t.group(1), "scuff": int(t.group(2)), "hjump": int(t.group(3))})
    return st


def window_stats(pre: str, post: str) -> dict:
    """--since-cmd(전도 시험) 판정 창: 로그를 cmd 시작 시점에서 나눠 그 뒤 증가분만. sat는 joint_servo 'servo status' 줄
    (walk status의 sat는 서보 한 주기 늦어 기립 비용이 섞임), fail·ik_fail는 walk status, hold·resume은 창 안 줄 수.
    로그 전체로 보면 전도 시험은 언제나 hold ≥ 1, sat에 관절 기립 비용(≈72)이 들어가 보행과 무관하게 FAIL이다."""
    def last(text: str, pat: str, key: str) -> int:
        v = 0
        for line in text.splitlines():
            if pat in line and (m := re.search(rf"\b{key}=(\d+)", line)):
                v = int(m.group(1))
        return v

    out = {}
    for key, pat in (("sat", "servo status"), ("stale", "servo status"), ("fail", "status mode="), ("ik_fail", "status mode=")):
        out[key] = last(pre + "\n" + post, pat, key) - last(pre, pat, key)
    lines = post.splitlines()
    out["hold"] = sum("hold:" in line for line in lines)
    out["resume"] = sum("resume:" in line for line in lines)
    out["sat_before"] = last(pre, "servo status", "sat")
    return out


def compute_ok(st: dict) -> bool:
    """추론/QP 시간 판정 — qp_ms(MPC) 또는 inf_ms(rl) 중 있는 것. 둘 다 없으면 False."""
    if "qp_ms" in st:
        return st["qp_ms"] < 5.0 and st["qp_p99"] < 10.0
    if "inf_ms" in st:
        return st["inf_ms"] < 5.0 and st["inf_p99"] < 10.0
    return False


def track_floor(v_cmd: float, w_cmd: float, v_meas: float, w_meas: float, frac: float = 0.5) -> bool:
    """G2 최소 추종: 0이 아닌 명령 성분마다 명령 방향 실측이 frac·|cmd| 이상."""
    return all(c == 0 or m * math.copysign(1, c) >= frac * abs(c) for c, m in ((v_cmd, v_meas), (w_cmd, w_meas)))


def _publish(v: float, w: float, seconds: float) -> None:
    import rclpy
    from geometry_msgs.msg import Twist

    rclpy.init()
    node = rclpy.create_node("walk_cmd")
    pub = node.create_publisher(Twist, "/cmd_vel", 10)
    msg = Twist()
    msg.linear.x, msg.angular.z = float(v), float(w)
    end = time.time() + seconds
    while time.time() < end:
        pub.publish(msg)
        time.sleep(0.05)
    node.destroy_node()
    rclpy.shutdown()


def _record(path: str, seconds: float) -> None:
    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.parameter import Parameter

    rclpy.init()
    node = rclpy.create_node("walk_rec")
    node.set_parameters([Parameter("use_sim_time", Parameter.Type.BOOL, True)])
    rows, t0 = [], [None]

    def cb(m):
        t = node.get_clock().now().nanoseconds * 1e-9
        t0[0] = t0[0] if t0[0] is not None else t
        rows.append((t - t0[0], m.linear.x, m.angular.z))

    node.create_subscription(Twist, "/cmd_vel", cb, 10)
    end = time.time() + seconds
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    with open(path, "w", newline="") as f:
        csv.writer(f).writerows(rows)
    print(f"recorded {len(rows)} rows → {path}")
    node.destroy_node()
    rclpy.shutdown()


def window_rows(rows: list, s: float, d: float) -> list:
    """(t, v, w) 행에서 s ≤ t < s+d만 골라 t -= s로 재영점(재생 구간을 잘라 쓰기 위함)."""
    return [(t - s, v, w) for t, v, w in rows if s <= t < s + d]


def _replay(path: str, start_sim: list) -> None:
    """CSV (t, v, w)를 sim 시각에 맞춰 재발행. start_sim[0]에 첫 발행 sim 시각을 남긴다."""
    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.parameter import Parameter

    rows = [(float(t), float(v), float(w)) for t, v, w in csv.reader(open(path))]
    rclpy.init()
    node = rclpy.create_node("walk_replay")
    node.set_parameters([Parameter("use_sim_time", Parameter.Type.BOOL, True)])
    pub = node.create_publisher(Twist, "/cmd_vel", 10)
    while node.get_clock().now().nanoseconds == 0:
        rclpy.spin_once(node, timeout_sec=0.05)
    t0 = node.get_clock().now().nanoseconds * 1e-9
    start_sim[0] = t0
    for t, v, w in rows:
        while node.get_clock().now().nanoseconds * 1e-9 < t0 + t:
            rclpy.spin_once(node, timeout_sec=0.005)
        m = Twist()
        m.linear.x, m.angular.z = v, w
        pub.publish(m)
    node.destroy_node()
    rclpy.shutdown()


def replay_errors(rows: list, cmd_path: str, t_start: float, win: float = 1 / 3.0, settle: float = 0.5) -> dict:
    """추종 RMS(v, w)·종점 오차/경로 길이. 명령은 sim 시각 t_start + t.

    속도는 보폭 창(win = 1/stride_hz) 평균 — 틱별 미분은 trot 흔들림이 그대로 들어가 일정 명령에서도 rms_v ≈0.07(실측).
    명령이 바뀐 뒤 settle초 안(시작 포함)에 걸친 창은 가속 구간이라 제외, 마지막 명령 이후(캡처 여유 구간, 로봇은 cmd_timeout으로 정지)도 제외. n_win = 채점 창 수."""
    cmd = [(float(t) + t_start, float(v), float(w)) for t, v, w in csv.reader(open(cmd_path))]
    r = [q for q in rows if q[7] >= t_start]
    yaw = _unwrap_deg([q[5] for q in r])
    changes = [t_start] + [b[0] for a, b in zip(cmd[:-1], cmd[1:]) if (a[1], a[2]) != (b[1], b[2])]

    def cmd_at(t):
        prev = (0.0, 0.0)
        for ct, v, w in cmd:
            if ct > t:
                break
            prev = (v, w)
        return prev

    ev, ew, n, i = 0.0, 0.0, 0, 0
    while i < len(r):
        j = next((k for k in range(i + 1, len(r)) if r[k][7] - r[i][7] >= win), None)
        if j is None:
            break
        a, b = r[i], r[j]
        if b[7] <= cmd[-1][0] and not any(a[7] - settle < c <= b[7] for c in changes):
            dt = b[7] - a[7]
            h = math.radians((yaw[i] + yaw[j]) / 2)
            vm = ((b[0] - a[0]) * math.cos(h) + (b[1] - a[1]) * math.sin(h)) / dt
            wm = math.radians(yaw[j] - yaw[i]) / dt
            v, w = cmd_at(a[7])
            ev, ew, n = ev + (vm - v) ** 2, ew + (wm - w) ** 2, n + 1
        i = j
    x, y, th, length = r[0][0], r[0][1], math.radians(r[0][5]), 0.0
    for (ta, v, w), (tb, _, _) in zip(cmd[:-1], cmd[1:]):
        dt = tb - ta
        x, y, th, length = x + v * math.cos(th) * dt, y + v * math.sin(th) * dt, th + w * dt, length + abs(v) * dt
    end_err = math.hypot(r[-1][0] - x, r[-1][1] - y)
    return {"rms_v": (ev / n) ** 0.5 if n else float("nan"), "rms_w": (ew / n) ** 0.5 if n else float("nan"),
            "end_err": end_err, "path_len": length, "n_win": n}


def push_track(rows: list, v: float, t_push: float, push_s: float, settle: float = 2.0, lead: float = 1.0) -> dict:
    """걷는 중 밀기: 밀기 lead초 전 y 대비 최대 횡 이탈, 전체 최대 기울기, clear + settle초 뒤 전진 속도 오차.

    밀기는 벽시계(push_t/rtf)로 걸리고 실제 RTF가 목표보다 낮으면 sim상 일찍 걸린다 — y 기준을 lead초 앞에서 잡는다."""
    t0 = rows[0][7]
    pre = [q for q in rows if q[7] - t0 < t_push - lead]
    y0 = pre[-1][1] if pre else rows[0][1]
    after = [q for q in rows if q[7] - t0 >= t_push + push_s + settle]
    return {"tilt_all": max(q[3] for q in rows), "y_exc": max(abs(q[1] - y0) for q in rows if q[7] - t0 >= t_push - lead),
            "err_v_after": velocity_track(after, v, 0.0, 0.0)["err_v"] if len(after) >= 2 else float("nan")}


def push_ok(m: dict) -> bool:
    return m["tilt_all"] < 10.0 and m["err_v_after"] < 0.10


def slope_segments(rows: list, deg: float, L: float) -> dict:
    """기준 3·5: 경사로 구간별 속도·기울기·최대 기울기·횡 드리프트.

    y_drift = 코스(x0~x3) 안 진입 y 대비 최대 횡 이탈 (기준 3·5), y_max = 캡처 전체 절대 y (정보).
    """
    th = math.radians(deg)
    x0 = SPAWN_X + 2.0
    x1, x2, x3 = x0 + L * math.cos(th), x0 + L * math.cos(th) + 2.0, x0 + 2 * L * math.cos(th) + 2.0
    out = {"completed": max(q[0] for q in rows) >= x3 + 0.3, "tilt_max": max(q[3] for q in rows), "y_max": max(abs(q[1]) for q in rows)}
    course = [q for q in rows if x0 <= q[0] <= x3]
    out["y_drift"] = max(abs(q[1] - course[0][1]) for q in course) if len(course) >= 2 else None
    for name, lo, hi, exp_pitch in (("up", x0, x1, -deg), ("flat", x1, x2, 0.0), ("down", x2, x3, deg)):
        seg = [q for q in rows if lo + 0.2 <= q[0] < hi - 0.2]
        if len(seg) < 2:
            out[name] = None
            continue
        dt = seg[-1][7] - seg[0][7]
        out[name] = {"v": (seg[-1][0] - seg[0][0]) / max(dt, 1e-6), "pitch_err": sum(q[4] for q in seg) / len(seg) - exp_pitch,
                     "tilt_max": max(q[3] for q in seg), "v_max": max((b[0] - a[0]) / max(b[7] - a[7], 1e-6) for a, b in zip(seg[:-1], seg[1:]))}
    return out


def slope_ok(s: dict, deg: float) -> bool:
    """--slope 판정(기준 3~5). 내리막 최대 기울기 문턱은 지형각 + 5° — 20° 내리막은 지형과 평행해도 ≈20°다."""
    min_up = 0.15 if deg >= 20 else 0.05  # 기준 3은 20°에서만 속도 하한
    return (s["completed"] and s["y_drift"] is not None and s["y_drift"] < 0.3
            and all(seg is None or abs(seg["pitch_err"]) < 5.0 for seg in (s["up"], s["down"]))
            and s["up"] is not None and s["up"]["v"] >= min_up
            and (s["down"] is None or (s["down"]["tilt_max"] < deg + 5.0 and s["down"]["v_max"] <= 0.4)))


def course_len(kind: str, n: int | None) -> float:
    """시험 코스 x 길이 [m]. n 없으면 시험 기본(계단 3단·파이프 5개)."""
    from mpc_controller.legged_model import PLATE_LEN, pipes_len, stairs_len  # 런치가 쓰는 설치 패키지 — --course만 필요

    if kind == "stairs":
        return stairs_len(n or 3)
    if kind == "pipes":
        return pipes_len(n or 5)
    if kind == "plate":
        return PLATE_LEN
    raise ValueError(f"코스 {kind!r} — stairs|pipes|plate")


def course_segments(rows: list, length: float) -> dict:
    """스펙 §5 코스(x0 = 스폰 + 2 m ~ x1 = x0 + length): 완주(x1 + 0.3 m)·횡 드리프트·통과 시간·평균 속도.

    y_drift·tilt_max는 코스 안 행만(2행 미만이면 None). t_course = x0 첫 통과 → x1 첫 통과, 미완주면 None.
    """
    x0 = SPAWN_X + 2.0
    x1 = x0 + length
    out = {"completed": max(q[0] for q in rows) >= x1 + 0.3}
    course = [q for q in rows if x0 <= q[0] <= x1]
    out["y_drift"] = max(abs(q[1] - course[0][1]) for q in course) if len(course) >= 2 else None
    out["tilt_max"] = max(q[3] for q in course) if len(course) >= 2 else None
    t = None
    if out["completed"]:
        t = next(q[7] for q in rows if q[0] >= x1) - next(q[7] for q in rows if q[0] >= x0)
    out["t_course"] = t
    out["v_course"] = length / t if t else None
    return out


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--world", default="corridor")
    ap.add_argument("--log", required=True)
    ap.add_argument("--after", type=float, default=2.0)
    ap.add_argument("--rtf", type=float, default=1.0, help="walk.launch real_time_factor와 같게 — 벽시계 기준 발행·캡처 시간을 1/rtf로 늘림")
    ap.add_argument("--cmd", nargs="+", type=float, metavar="V W [S]")
    ap.add_argument("--record", nargs=2, metavar=("F", "S"))
    ap.add_argument("--replay", metavar="F")
    ap.add_argument("--replay-window", nargs=2, type=float, metavar=("S", "D"))
    ap.add_argument("--slope", nargs=2, type=float, metavar=("DEG", "LEN"))
    ap.add_argument("--course", nargs="+", metavar=("KIND", "N"), help="stairs|pipes|plate, N = 런치 stairs_n·pipes_n(기본 3·5)")
    ap.add_argument("--push", nargs="+", type=float, metavar=("N", "S"), help="+y N을 S초, T초(기본 5, sim)에 — --cmd와 같이")
    ap.add_argument("--since-cmd", action="store_true", help="hold·resume·sat·fail을 cmd 시작 뒤 증가분으로 판정(전도 시험 뒤 재보행용)")
    a = ap.parse_args()
    if a.push and (not a.cmd or a.slope or a.course or len(a.push) not in (2, 3)):
        ap.error("--push N S [T]는 --cmd와 같이, --slope·--course와는 따로")
    push_t = a.push[2] if a.push and len(a.push) > 2 else 5.0
    if a.push and push_t + a.push[1] + 2.0 >= (a.cmd[2] if len(a.cmd) > 2 else 15.0):
        ap.error("--push T + S + 2 s(clear 뒤 속도 창)가 --cmd 측정 시간 안에 들어가야 함 — 넘으면 clear 전에 끝나 렌치가 남는다")
    if a.course:
        if not a.cmd or a.slope or len(a.course) > 2:
            ap.error("--course KIND [N]은 --cmd와 같이, --slope와는 따로")
        try:
            course_L = course_len(a.course[0], int(a.course[1]) if len(a.course) > 1 else None)
        except ValueError as e:
            ap.error(f"--course: {e}")
    if a.record:
        _record(a.record[0], float(a.record[1]))
        return 0
    start_sim = [None]
    replay_path = a.replay
    if a.replay and a.replay_window:
        s, d = a.replay_window
        raw = [(float(t), float(v), float(w)) for t, v, w in csv.reader(open(a.replay))]
        tmp = tempfile.NamedTemporaryFile(mode="w", delete=False, suffix=".csv", newline="")
        csv.writer(tmp).writerows(window_rows(raw, s, d))
        tmp.close()
        replay_path = tmp.name
    try:
        if a.cmd:
            v, w = a.cmd[0], a.cmd[1]
            dur = a.cmd[2] if len(a.cmd) > 2 else 15.0
            if v < 0 and -v * dur > 2.0:
                print(f"경고: 후진 {-v * dur:.1f} m — corridor 스폰에서 서쪽 벽까지 약 2.2 m라 벽에 닿는다(후진은 8 s 권장)")
            log_off = Path(a.log).stat().st_size  # --since-cmd 창 시작
            threading.Thread(target=_publish, args=(v, w, (dur + 1.0) / a.rtf), daemon=True).start()
            if a.push:  # 벽시계 지연·지속을 1/rtf로 — sim 기준 push_t에 a.push[1]초
                threading.Thread(target=bm._push, args=(a.world, a.push[0], a.push[1] / a.rtf, push_t / a.rtf), daemon=True).start()
        elif a.replay:
            dur = (a.replay_window[1] if a.replay_window else float(list(csv.reader(open(replay_path)))[-1][0])) + 2.0
            threading.Thread(target=_replay, args=(replay_path, start_sim), daemon=True).start()
        else:
            dur = 15.0
        rows = parse_rows(tm.capture(a.world, dur / a.rtf))
        if len(rows) < 10:
            print(f"포즈 {len(rows)}건 — 시뮬·GZ_IP 확인")
            return 1
        st = log_stats(a.log)
        if a.since_cmd and a.cmd:
            raw = Path(a.log).read_bytes()
            win = window_stats(raw[:log_off].decode("utf-8", "ignore"), raw[log_off:].decode("utf-8", "ignore"))
            st.update(sat=win["sat"], servo_stale=win["stale"], fail=win["fail"], ik_fail=win["ik_fail"], hold=win["hold"] + win["resume"],
                      win_resume=win["resume"], sat_before_cmd=win["sat_before"])
        fell = any(q[3] > 45.0 for q in rows)
        ok = st.get("mode") == "run" and st.get("hold", 1) == 0 and st.get("fail", 99) <= MPC_WARMUP_FAILS and st.get("sat", 99) <= SAT_MAX
        ok &= compute_ok(st) and not fell
        ok &= st.get("servo_stale", 0) == 0
        common = ok
        out = f"n={len(rows)} fell={fell} " + " ".join(f"{k}={v}" for k, v in st.items())
        if a.cmd:
            m = velocity_track(rows, v, w, a.after)
            out += " " + " ".join(f"{k}={val:.3f}" for k, val in m.items())
            if a.slope:
                s = slope_segments(rows, *a.slope)
                out += f" slope={s}"
                ok &= slope_ok(s, a.slope[0])
            elif a.course:
                c = course_segments(rows, course_L)
                out += f" course={c}"
                ok &= c["completed"] and c["y_drift"] is not None and c["y_drift"] < 0.3  # tilt·시간·속도는 정보용
            elif a.push:
                p = push_track(rows, v, push_t, a.push[1])
                out += " " + " ".join(f"{k}={val:.3f}" for k, val in p.items())
                ok &= push_ok(p)
            else:
                ok &= m["err_v"] < 0.10 and m["err_w"] < 0.10 and m["tilt_max"] < 3.0 and m["z_std"] < 0.01
        elif a.replay:
            t_wait = time.monotonic()
            while start_sim[0] is None:
                if time.monotonic() - t_wait > 30.0:
                    print("재생 시작 sim 시각을 30 s 안에 못 받음 — /clock·rclpy 확인", file=sys.stderr)
                    return 1
                time.sleep(0.1)
            e = replay_errors(rows, replay_path, start_sim[0])
            out += " " + " ".join(f"{k}={val:.3f}" for k, val in e.items() if k != "n_win") + f" n_win={e['n_win']}"
            ok &= e["n_win"] > 0 and e["rms_v"] < 0.05 and e["rms_w"] < 0.10 and e["end_err"] < 0.10 * e["path_len"]
        print(out)
        print("PASS" if ok else "FAIL")
        if a.cmd and not a.slope and not a.course and not a.push:
            gate = common and track_floor(v, w, m["v_meas"], m["w_meas"])
            print("GATE PASS" if gate else "GATE FAIL")
        return 0 if ok else 1
    finally:
        if a.replay and a.replay_window:
            os.unlink(replay_path)


if __name__ == "__main__":
    sys.exit(main())
