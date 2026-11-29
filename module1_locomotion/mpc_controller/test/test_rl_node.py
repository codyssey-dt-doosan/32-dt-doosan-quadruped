"""rl_node 순수 함수: 관절 재정렬, 투영 중력, 관측 배치, 명령 끊김, 기동 램프, hold, 정책 경로, 서보 명령 배치."""
import copy
import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from std_msgs.msg import String

from mpc_controller import rl_policy, sim2sim
from mpc_controller.balance_node import KD_START, KP_START, STANDUP_S, blend
from mpc_controller.joint_servo import pack_cmd, unpack_cmd
from mpc_controller.leg_kinematics import LIMITS
from mpc_controller.legged_model import JOINTS
from mpc_controller.fall_link import SelfRelease
from mpc_controller.rl_node import RlNode, fall_resume, hold_cause, resolve_policy, rl_supervise, startup_gains, status_line
from mpc_controller.rl_obs import action_to_q, build_obs, cmd_or_zero, joints_by_name, projected_gravity

CFG = sim2sim.load(Path(__file__).resolve().parents[1] / "config/sim2sim.json")


def test_joints_by_name_reorders_and_rejects_missing():
    names = list(reversed(JOINTS)); pos = np.arange(12.0)
    q, qd = joints_by_name(names, pos, [])
    assert np.allclose(q, pos[::-1]) and np.allclose(qd, 0.0)
    assert joints_by_name(names[:-1], pos[:-1], []) is None
    assert joints_by_name(names, pos, np.ones(12))[1].tolist() == [1.0] * 12
    assert joints_by_name(names, pos, np.ones(5)) is None      # 속도 길이 불일치는 버린다


def test_projected_gravity():
    assert np.allclose(projected_gravity([0, 0, 0, 1]), [0, 0, -1])
    s = math.sqrt(0.5)
    assert np.allclose(projected_gravity([0, s, 0, s]), [1, 0, 0], atol=1e-9)   # y축 +90°: 몸체 x가 아래


def test_zero_quat_not_ready():                  # Review Focus 3
    assert projected_gravity([0, 0, 0, 0]) is None and projected_gravity([float("nan"), 0, 0, 1]) is None


def test_build_obs_layout():
    obs = build_obs(CFG, [1, 2, 3], [0, 0, -1], (0.3, 0.5), np.array(CFG["q_nom"]) + 0.1, np.ones(12), np.full(12, 0.2))
    assert obs.shape == (45,)
    assert np.allclose(obs[0:3], np.array([1, 2, 3]) * 0.25) and np.allclose(obs[6:9], [0.3 * 2.0, 0.0, 0.5 * 0.25])
    assert np.allclose(obs[9:21], 0.1) and np.allclose(obs[21:33], 0.05) and np.allclose(obs[33:45], 0.2)


def test_cmd_timeout_and_clip():                 # Review Focus 2
    assert cmd_or_zero((0.3, 0.5), 0.6, CFG) == (0.0, 0.0)
    assert cmd_or_zero((0.9, -2.0), 0.1, CFG) == (0.5, -1.0)


def test_startup_gains_phases():
    q, kp, kd = startup_gains(0.0, CFG); assert np.allclose(q, 0.0) and (kp, kd) == (120.0, 2.0)
    q, kp, kd = startup_gains(2.5, CFG); assert np.allclose(q, CFG["q_nom"]) and kp == pytest.approx(120 + (CFG["kp"] - 120) * blend(2.5))
    assert startup_gains(3.0, CFG) is None


def test_nonfinite_holds():                      # Review Focus 3
    assert rl_supervise(1.0, 0.0, 0.0, False, CFG) == "hold"
    assert rl_supervise(1.0, 0.0, 0.0, True, CFG) == "run" and rl_supervise(46.0, 0.0, 0.0, True, CFG) == "hold"


def test_fall_resume_needs_fall_then_recovered():
    seen = False
    for s in ["idle", "recovered"]:              # hold 뒤 전도 없이 온 recovered(센서 끊김 hold·지난 전도의 잔상)는 무시
        resume, seen = fall_resume(s, seen); assert not resume
    for s in ["fallen", "fallen", "recovering"]:
        resume, seen = fall_resume(s, seen); assert not resume and seen
    assert fall_resume("recovered", seen) == (True, True)
    assert fall_resume("failed", True) == (False, True) and fall_resume("", True) == (False, True)


def test_fall_cb_resumes_at_blend():             # Node 없이 _fall_cb만: 가짜 self(rclpy.init 안 함)
    log = SimpleNamespace(info=lambda *_: None)
    n = SimpleNamespace(mode="hold", t0=1.0, fall_seen=False, k=7, last_action=np.ones(12), tilt=3.0,
                        _now=lambda: 50.0, get_logger=lambda: log, fall_mode="set_pose", yielding=False,
                        release=SelfRelease())
    n._resume = lambda reason: RlNode._resume(n, reason)
    for s in ["recovered", "fallen", "recovering"]:
        RlNode._fall_cb(n, String(data=s)); assert n.mode == "hold"
    RlNode._fall_cb(n, String(data="recovered"))
    assert n.mode == "run" and not n.fall_seen and n.k == 0 and not n.last_action.any()
    q, kp, kd = startup_gains(50.0 - n.t0, CFG)  # 기립 생략, 블렌드 λ=0(hold 게인)부터
    assert np.allclose(q, CFG["q_nom"]) and (kp, kd) == (KP_START, KD_START)
    n.mode = "hold"; RlNode._fall_cb(n, String(data="recovered")); assert n.mode == "hold"  # 같은 전도의 잔상은 무시
    n.mode, n.t0 = "run", 0.0; RlNode._fall_cb(n, String(data="fallen")); assert not n.fall_seen  # run 중엔 무시


def test_policy_mismatch_lists_keys():           # Review Focus 4
    other = copy.deepcopy(CFG); other["kp"] += 5.0
    assert sim2sim.split_diff(other, CFG) == (["kp"], [])


def test_committed_policy_meets_contract():      # 학습 전용 키를 바꿔도 커밋된 정책은 기동한다(계약 ①)
    for p in (Path(__file__).resolve().parents[1] / "policies").glob("*.npz"):
        contract = sim2sim.split_diff(rl_policy.load(p)[1], CFG)[0]
        if rl_policy.load_meta(p).get("task") == "recovery":  # 기립 정책(fall_recovery joint_recovery.GAIN_KEYS)만 게인·scale이 다를 수 있다
            assert set(contract) <= {"kp", "kd", "action_scale"}, p.name
        else:
            assert contract == [], p.name


def test_resolve_policy_missing(tmp_path):       # Review Focus 5
    with pytest.raises(FileNotFoundError, match="policy:="):
        resolve_policy("", tmp_path)
    with pytest.raises(FileNotFoundError, match="policy:="):
        resolve_policy("flat_v3.npz", tmp_path)


def test_resolve_policy_name_or_path(tmp_path):
    (tmp_path / "policies").mkdir(); (tmp_path / "policies" / "a.npz").write_bytes(b"x")
    (tmp_path / "b.npz").write_bytes(b"x")
    assert resolve_policy("a.npz", tmp_path) == tmp_path / "policies" / "a.npz"
    assert resolve_policy(str(tmp_path / "b.npz"), tmp_path) == tmp_path / "b.npz"


def test_status_line_without_servo_is_not_zero():  # 0이면 서보가 안 떠도 walk_metrics가 통과
    line = status_line("run", (0.2, 0.3), 0, None, 0.5)
    assert "sat=99 " in line and "servo_stale=99 " in line
    assert "sat=3 " in status_line("run", (0.2, 0.3), 0, [3, 0, 0, 1.0, 3.1, 4.0, 0.5], 0.5)


def test_cmd_roundtrip_layout():
    a = np.linspace(-1, 1, 12)
    t, q, kp, kd, tau = unpack_cmd(pack_cmd(1.0, action_to_q(CFG, a), CFG["kp"], CFG["kd"], 0.0))
    assert np.allclose(q, np.array(CFG["q_nom"]) + 0.25 * a) and np.allclose(tau, 0.0)


def test_action_to_q_clips_to_limits():
    q = action_to_q(CFG, np.full(12, 100.0)).reshape(4, 3)
    assert np.allclose(q, [hi for _, hi in LIMITS])


def _fake(**kw):
    log = SimpleNamespace(info=lambda *_: None)
    n = SimpleNamespace(mode="hold", t0=1.0, fall_seen=False, k=7, last_action=np.ones(12), tilt=3.0, cfg=CFG,
                        _now=lambda: 50.0, get_logger=lambda: log, fall_mode="joint", yielding=False,
                        release=SelfRelease(), hold_cause="tilt")
    n.__dict__.update(kw)
    n._resume = lambda reason: RlNode._resume(n, reason)
    return n


def test_hold_cause_separates_tilt_from_sensor():
    assert hold_cause(50.0, 0.0, 0.0, True, CFG) == "tilt"
    assert hold_cause(10.0, 0.5, 0.0, True, CFG) == "sensor"
    assert hold_cause(50.0, 0.0, 0.0, False, CFG) == "sensor"
    assert hold_cause(10.0, 0.0, 0.0, True, CFG) is None


def test_fall_cb_joint_mode_yields_then_resumes():
    n = _fake(mode="run")
    RlNode._fall_cb(n, String(data="fallen"))
    assert n.mode == "hold" and n.yielding and n.fall_seen
    RlNode._fall_cb(n, String(data="recovered"))
    assert n.mode == "run" and not n.yielding


def test_fall_cb_set_pose_mode_never_yields():
    n = _fake(fall_mode="set_pose")
    RlNode._fall_cb(n, String(data="fallen"))
    assert not n.yielding and n.fall_seen


def test_self_release_only_for_tilt_hold_in_joint_mode():
    n = _fake()
    RlNode._hold_tick(n, 10.0, 0.0, 0.0)
    RlNode._hold_tick(n, 10.6, 0.0, 0.0)
    assert n.mode == "run"
    for kw in ({"hold_cause": "sensor"}, {"fall_mode": "set_pose"}, {"fall_seen": True}):
        m = _fake(**kw)
        RlNode._hold_tick(m, 10.0, 0.0, 0.0)
        RlNode._hold_tick(m, 10.6, 0.0, 0.0)
        assert m.mode == "hold", kw


def test_self_release_needs_fresh_sensors():
    n = _fake()
    RlNode._hold_tick(n, 10.0, 0.0, 0.0)
    RlNode._hold_tick(n, 10.6, 0.5, 0.0)
    assert n.mode == "hold"
