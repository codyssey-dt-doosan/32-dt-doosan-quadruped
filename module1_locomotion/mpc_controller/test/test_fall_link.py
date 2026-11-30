from mpc_controller.fall_link import SelfRelease, fall_resume, yields


def test_yields_only_in_joint_mode_and_fall_states():
    assert yields("joint", "fallen") and yields("joint", "recovering") and yields("joint", "failed")
    assert not yields("joint", "idle") and not yields("joint", "recovered")
    assert not yields("set_pose", "fallen")


def test_fall_resume_recovering_without_fallen_sets_seen():
    assert fall_resume("recovering", False) == (False, True)
    assert fall_resume("recovered", True) == (True, True)


def test_fall_resume_failed_sets_seen():
    assert fall_resume("failed", False) == (False, True)


def test_fall_resume_recovered_without_fall_is_ignored():
    assert fall_resume("recovered", False) == (False, False)


def test_self_release_needs_continuous_hold():
    s = SelfRelease(20.0, 0.5)
    assert not s.update(0.0, 10.0, True)
    assert not s.update(0.3, 25.0, True)  # 끊김 → 처음부터
    assert not s.update(0.4, 10.0, True)
    assert not s.update(0.8, 10.0, True)
    assert s.update(0.9, 10.0, True)


def test_self_release_requires_fresh_sensors():
    s = SelfRelease(20.0, 0.5)
    s.update(0.0, 5.0, True)
    assert not s.update(0.6, 5.0, False)


def test_self_release_reset_restarts_window():
    s = SelfRelease(20.0, 0.5)
    s.update(0.0, 5.0, True)
    s.reset()
    assert not s.update(0.6, 5.0, True)


# ---- walk_node 연동(가짜 self, rclpy.init 안 함) ----
from collections import deque  # noqa: E402
from types import SimpleNamespace  # noqa: E402

import numpy as np  # noqa: E402
from std_msgs.msg import String  # noqa: E402

from mpc_controller.balance_node import STANDUP_S  # noqa: E402
from mpc_controller.walk_node import Q_NOM12, WalkNode, walk_hold_cause  # noqa: E402


def test_walk_hold_cause_solver_first():
    assert walk_hold_cause(0.1, 50.0, 0.0, 0.0, 0) == "solver"  # QP 실패 > 50 ms가 기울기보다 먼저
    assert walk_hold_cause(0.0, 50.0, 0.0, 0.0, 21) == "solver"
    assert walk_hold_cause(0.0, 10.0, 0.5, 0.0, 0) == "sensor"
    assert walk_hold_cause(0.0, 50.0, 0.0, 0.0, 0) == "tilt"
    assert walk_hold_cause(0.0, 10.0, 0.0, 0.0, 0) is None


def _walk_fake(**kw):
    log = SimpleNamespace(info=lambda *_: None)
    n = SimpleNamespace(mode="hold", t0=1.0, fall_seen=False, fall_mode="joint", yielding=False, hold_cause="solver",
                        release=SelfRelease(), tilt_deg=3.0, _now=lambda: 50.0, get_logger=lambda: log,
                        p={"stride_hz": 2.0, "duty": 0.5, "crawl_hz": 1.5, "crawl_duty": 0.75, "gait_mode": "trot", "height": 0.30}, memory="old", history="old", n_f=np.ones(3),
                        vz_f=1.0, gait="old", v_cmd=0.3, w_cmd=0.2, mpc_fail_since=40.0, ik_fail_run=25, f_prev=np.ones(12),
                        tau_ff=np.ones(12), q_sw=np.zeros(12), stance=np.zeros(4, bool), h_ref=0.1, h_prev=1.0, h_tgt_prev=1.0,
                        land_tgt=np.ones((4, 3)), joint_stamp=50.0, fh_bypass=True, fh_slope_on=True, fh_cells="old", fh_map_stamp=49.0, slope_below=0.2, fh_iy=np.ones(4), fh_trk=[True] * 4, fh_yg=[1.0] * 4, dbg=deque())
    n.__dict__.update(kw)
    n._resume = lambda reason: WalkNode._resume(n, reason)
    return n


def test_walk_resume_after_solver_hold_resets_estimates():
    n = _walk_fake()
    for s in ("fallen", "recovering", "recovered"):
        WalkNode._fall_cb(n, String(data=s))
    assert n.mode == "run" and not n.fall_seen and not n.yielding and n.t0 == 50.0 - STANDUP_S
    assert n.n_f is None and n.vz_f == 0.0 and n.v_cmd == n.w_cmd == 0.0 and n.mpc_fail_since is None
    assert n.ik_fail_run == 0 and n.f_prev is None and n.h_prev is None and n.h_tgt_prev is None and n.land_tgt is None
    assert not n.tau_ff.any() and np.allclose(n.q_sw, Q_NOM12) and n.stance.all() and n.h_ref == 0.30
    assert n.memory != "old" and n.history != "old" and n.gait != "old"
    assert n.fh_bypass is False and n.fh_sel == [None] * 4  # 연속 경사 우회 플래그도 재개 때 초기화
    assert n.fh_slope_on is False and n.fh_cells is None and n.fh_map_stamp is None  # 전도 중 받은 지도는 버림
    assert n.slope_below == 0.0 and not n.fh_iy.any() and n.fh_trk == [False] * 4  # 이탈 디바운스·측방 재조정 상태도 리셋


def test_walk_fall_cb_yields_only_in_joint_mode():
    n = _walk_fake(mode="run")
    WalkNode._fall_cb(n, String(data="fallen"))
    assert n.yielding and n.mode == "hold"
    m = _walk_fake(fall_mode="set_pose")
    WalkNode._fall_cb(m, String(data="fallen"))
    assert not m.yielding and m.fall_seen


def test_walk_set_pose_mode_still_resumes():
    n = _walk_fake(fall_mode="set_pose")
    for s in ("fallen", "recovering", "recovered"):
        WalkNode._fall_cb(n, String(data=s))
    assert n.mode == "run"


def test_walk_self_release_tilt_and_sensor_hold():
    for cause in ("tilt", "sensor"):  # sensor: 선 채로 imu_age > 0.1 s hold면 fall_recovery가 안 돌아 여기서 못 풀면 영구 정지
        n = _walk_fake(hold_cause=cause, dbg=deque([1]))
        WalkNode._hold_tick(n, 10.0, 0.0)
        WalkNode._hold_tick(n, 10.6, 0.0)
        assert n.mode == "run" and not n.dbg  # 재개 때 덤프 버퍼도 비움
    s = _walk_fake(hold_cause="sensor")
    WalkNode._hold_tick(s, 10.0, 0.5)  # 관절 상태가 아직 끊겨 있으면 풀지 않음
    WalkNode._hold_tick(s, 10.6, 0.5)
    assert s.mode == "hold"
    m = _walk_fake(hold_cause="solver")
    WalkNode._hold_tick(m, 10.0, 0.0)
    WalkNode._hold_tick(m, 10.6, 0.0)
    assert m.mode == "hold"
