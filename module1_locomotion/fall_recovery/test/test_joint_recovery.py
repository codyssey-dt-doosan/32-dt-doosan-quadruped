import numpy as np
import pytest

from mpc_controller import rl_policy, sim2sim
from mpc_controller.joint_servo import pack_cmd, unpack_cmd
from mpc_controller.rl_obs import Q_NOM12

from fall_recovery.joint_recovery import Handover, RecoveryRunner, damp_cmd, is_walker_cmd, load_recovery

CFG = sim2sim.load()
LAYERS = [(np.zeros((12, sim2sim.obs_dim(CFG))), np.full(12, 0.1))]
W = np.zeros(3)
G_UP = np.array([0.0, 0.0, -1.0])
ZERO = np.zeros(12)


class CountingPolicy:
    def __init__(self):
        self.calls = 0

    def act(self, obs):
        self.calls += 1
        return np.zeros(12)


def test_load_recovery_allows_kp_kd_override(tmp_path):
    cfg = {**sim2sim.load(), "kp": 45.0, "kd": 1.0}
    p = tmp_path / "r.npz"
    rl_policy.save(p, LAYERS, cfg)
    _, got = load_recovery(p, sim2sim.load())
    assert got["kp"] == 45.0 and got["kd"] == 1.0


def test_load_recovery_allows_action_scale_override(tmp_path):  # 기립 정책은 0.5(탐색 폭·한계 부근 토크), 보행 JSON은 0.25 그대로
    cfg = {**sim2sim.load(), "kp": 45.0, "kd": 1.5, "action_scale": 0.5}
    p = tmp_path / "r.npz"
    rl_policy.save(p, LAYERS, cfg)
    _, got = load_recovery(p, sim2sim.load())
    assert got["action_scale"] == 0.5


def test_load_recovery_rejects_other_contract_change(tmp_path):
    cfg = {**sim2sim.load(), "clip_actions": 50.0}
    p = tmp_path / "r.npz"
    rl_policy.save(p, LAYERS, cfg)
    with pytest.raises(ValueError):
        load_recovery(p, sim2sim.load())


def test_runner_infers_every_fourth_step_and_holds_between():
    r = RecoveryRunner(CountingPolicy(), CFG)
    outs = [r.step(W, G_UP, Q_NOM12, ZERO) for _ in range(8)]
    assert r.policy.calls == 2
    assert outs[1][1] == CFG["kp"] and np.allclose(outs[1][0], outs[0][0])


def test_runner_reset_infers_next_step():
    r = RecoveryRunner(CountingPolicy(), CFG)
    r.step(W, G_UP, Q_NOM12, ZERO)
    r.reset()
    r.step(W, G_UP, Q_NOM12, ZERO)
    assert r.policy.calls == 2


def test_runner_returns_none_on_nonfinite():
    r = RecoveryRunner(CountingPolicy(), CFG)
    assert r.step(W, G_UP, np.full(12, np.nan), ZERO) is None


def test_damp_cmd_is_pure_damping():
    _, _, kp, kd, tau = unpack_cmd(damp_cmd(1.0))
    assert np.all(kp == 0.0) and np.all(kd == 2.0) and np.all(tau == 0.0)


def test_walker_cmd_detected_by_kp_not_stamp():
    walker = pack_cmd(5.0, Q_NOM12, 120.0, 2.0, 0.0)
    ours = pack_cmd(5.0, Q_NOM12, 45.0, 1.0, 0.0)
    assert is_walker_cmd(walker, 45.0) and not is_walker_cmd(ours, 45.0) and not is_walker_cmd(damp_cmd(5.0), 45.0)


def test_handover_ends_on_seen_or_cap():
    h = Handover(0.2)
    assert not h.active(1.0)
    h.start(1.0)
    assert h.active(1.1)
    h.seen()
    assert not h.active(1.1)
    h2 = Handover(0.2)
    h2.start(1.0)
    assert not h2.active(1.21)
