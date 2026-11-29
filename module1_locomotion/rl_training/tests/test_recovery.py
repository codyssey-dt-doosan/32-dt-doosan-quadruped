"""기립 정책 학습 환경(RecoveryEnv)·설정: 버킷·보상 식·게인 사본·조기 종료 없음·포즈 풀."""
import copy
import math
import sys
from pathlib import Path

import pytest
import torch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import genesis as gs  # noqa: E402

import cfgs  # noqa: E402
from recovery_env import RecoveryEnv, bucket_of, upright_reward  # noqa: E402

S2S = cfgs.load_sim2sim()


def test_bucket_of_edges():
    assert bucket_of(10) == 0 and bucket_of(90) == 1 and bucket_of(170) == 2 and bucket_of(128) is None
    assert bucket_of(60) == 1 and bucket_of(120) == 1 and bucket_of(135.5) == 2


def test_upright_reward_values():
    g = torch.tensor([-1.0, 0.0, 1.0, -math.cos(math.radians(135))])
    assert torch.allclose(upright_reward(g), torch.tensor([1.0, 0.5, 0.0, 0.25]), atol=1e-6)


def test_recovery_sim2sim_only_gains_and_no_mutation():
    s = cfgs.load_sim2sim()
    before = copy.deepcopy(s)
    r = cfgs.recovery_sim2sim(s)
    assert s == before and r["kp"] == cfgs.RECOVERY["kp"] and r["kd"] == cfgs.RECOVERY["kd"]
    assert {k for k in s if s[k] != r[k]} <= {"kp", "kd"}


def test_recovery_cfgs_zero_commands_no_push_no_fall_termination():
    env_cfg, _, reward_cfg, command_cfg = cfgs.get_recovery_cfgs(S2S, dr=True)
    assert env_cfg["episode_length_s"] == 6.0 and env_cfg["terminate_on_fall"] is False
    assert env_cfg["dr"]["push_vel"] == 0.0 and S2S["dr"]["push_vel"] > 0  # 원본 dr은 그대로
    assert command_cfg["lin_vel_x_range"] == command_cfg["ang_vel_range"] == [0.0, 0.0]
    assert "upright" in reward_cfg["reward_scales"] and "tracking_lin_vel" not in reward_cfg["reward_scales"]


@pytest.fixture(scope="module")
def env():
    if not gs._initialized:
        gs.init(backend=gs.cpu, logging_level="warning")
    env_cfg, obs_cfg, reward_cfg, command_cfg = cfgs.get_recovery_cfgs(S2S, dr=True)
    env_cfg["recovery"]["bank_per_bucket"] = 4
    return RecoveryEnv(8, env_cfg, obs_cfg, reward_cfg, command_cfg)


def test_recovery_env_obs_and_bank(env):
    obs = env.get_observations()
    assert obs["policy"].shape == (8, 45) and obs["privileged"].shape == (8, 5)
    assert set(env.bank_counts) == {0, 1, 2} and all(c >= 1 for c in env.bank_counts.values())
    assert all(len(env.pose_bank[k]) >= 12 for k in ("base_pos", "base_quat", "dof_pos"))


def test_recovery_env_restores_gains_after_settle(env):
    kp = env.robot.get_dofs_kp(env.motors_dof_idx)
    assert torch.allclose(kp[:, 0], env.env_cfg["kp"] * env.kp_scale, atol=1e-4)


def test_recovery_env_starts_fallen_and_never_terminates_early(env):
    env.reset()
    tilt = torch.rad2deg(torch.acos(torch.clamp(-env.projected_gravity[:, 2], -1, 1)))
    assert (tilt > 30).any()  # 기립 자세(init_qpos)가 아니라 포즈 풀에서 시작
    for _ in range(50):
        env.step(torch.zeros(8, 12))
    assert not env.reset_buf.any()


# ---- Task 8: --task recovery(train·export)·eval_recovery ----
import json  # noqa: E402

import export  # noqa: E402
from eval_recovery import recovered_within  # noqa: E402
from export import drift, make_runner, task_sim2sim  # noqa: E402
from mpc_controller import rl_policy  # noqa: E402
from train import code_drift, provenance  # noqa: E402


def test_task_sim2sim():
    assert task_sim2sim("walk") == S2S and task_sim2sim("recovery") == cfgs.recovery_sim2sim(S2S)


def test_drift_recovery_uses_recovery_gains(tmp_path, monkeypatch):
    monkeypatch.setitem(cfgs.RECOVERY, "kp", 45.0)
    monkeypatch.setitem(cfgs.RECOVERY, "kd", 1.0)
    (tmp_path / "sim2sim.json").write_text(json.dumps(task_sim2sim("recovery")))
    assert drift(tmp_path, task="recovery") == []
    assert set(drift(tmp_path, task="walk")) >= {"kp", "kd"}


def test_code_drift_flags_task_change(tmp_path):
    (tmp_path / "provenance.json").write_text(json.dumps({**provenance(), "task": "walk"}))
    assert "--task" in code_drift(tmp_path, task="recovery") and code_drift(tmp_path, task="walk") == []
    (tmp_path / "provenance.json").write_text(json.dumps(provenance()))  # task 키 없는 옛 run = walk
    assert code_drift(tmp_path) == [] and "--task" in code_drift(tmp_path, task="recovery")


def test_export_recovery_embeds_recovery_gains(tmp_path, monkeypatch, env):  # env: gs.init 먼저
    monkeypatch.setitem(cfgs.RECOVERY, "kp", 45.0)
    run = tmp_path / "rec_x"
    run.mkdir()
    (run / "sim2sim.json").write_text(json.dumps(task_sim2sim("recovery")))
    (run / "provenance.json").write_text(json.dumps({"git": "abc", "dirty": False, "code": {}, "task": "recovery"}))
    runner = make_runner(num_envs=2, cpu=True, task="recovery", recovery={**cfgs.RECOVERY, "bank_per_bucket": 0})
    runner.save(str(run / "model_0.pt"))
    out = tmp_path / "r.npz"
    assert export.main(["--task", "recovery", "--run-dir", str(run), "--ckpt", "model_0.pt", "--out", str(out)]) == 0
    _, cfg = rl_policy.load(out)
    assert cfg["kp"] == 45.0 and rl_policy.load_meta(out)["task"] == "recovery"


def test_recovered_window_needs_pose_and_hold():
    assert not recovered_within(tilt=[10] * 20, pose_err=[0.6] * 20, z=[0.3] * 20, dt=0.02, hold_s=0.5)  # 자세 미달
    assert not recovered_within(tilt=[10] * 20, pose_err=[0.3] * 20, z=[0.3] * 20, dt=0.02, hold_s=0.5)  # 0.4 s뿐
    assert recovered_within(tilt=[10] * 30, pose_err=[0.3] * 30, z=[0.3] * 30, dt=0.02, hold_s=0.5)
    assert not recovered_within(tilt=[10] * 30, pose_err=[0.3] * 30, z=[0.2] * 30, dt=0.02, hold_s=0.5)  # 낮음


# ---- 최종 리뷰 수정 ----
@pytest.mark.skipif(not torch.backends.mps.is_available(), reason="다른 장치 텐서를 만들 MPS 없음")
def test_settle_accepts_roll_on_other_device(env):  # I-1: eval이 CPU roll을 GPU env에 넘기면 장치 혼용으로 죽던 것
    out = env._settle(torch.full((env.num_envs,), 90.0, device="mps"))
    assert out[3].shape == (env.num_envs,)


def test_place_sets_poses_in_env_order(env):  # M-2: eval이 안착 포즈를 무작위 복원추출하지 않고 env 순서대로 둔다
    pos, quat, dof, tilt, _ = env._settle(torch.tensor([90.0, -90.0, 180.0, 60.0, -60.0, 120.0, -120.0, 0.0]))
    env.reset()
    env._place(torch.arange(env.num_envs), pos, quat, dof)
    env._update_observation()
    got = torch.rad2deg(torch.acos(torch.clamp(-env.projected_gravity[:, 2], -1, 1)))
    assert torch.allclose(got, tilt, atol=1e-3)


# ---- Task 9 스모크 진단 수정 ----
def test_settle_joints_near_nominal(env):
    # URDF 한계 안 균등이면 thigh가 등 위로 접힌(2.6 rad) 비현실 자세가 대부분 — Gazebo 전도는 hold(Q_NOM)에서 시작한다
    torch.manual_seed(0)
    env.robot.set_dofs_position(env.default_dof_pos.repeat(env.num_envs, 1), env.motors_dof_idx, zero_velocity=True)
    dof = env._sample_dofs(env.num_envs)
    spread = cfgs.RECOVERY["joint_spread"]
    assert (dof - env.default_dof_pos).abs().max() <= spread + 1e-6
    assert torch.all(dof >= env.dof_lower - 1e-6) and torch.all(dof <= env.dof_upper + 1e-6)


def test_height_reward_signal_when_lying(env):  # 엎드린 z ≈ 0.1에서도 높이 보상 신호가 남는다(σ² 0.01이면 0.004)
    env.base_pos[:, 2] = 0.1
    env.projected_gravity[:] = torch.tensor([0.0, 0.0, -1.0])
    assert env._reward_height().min() > 0.2
