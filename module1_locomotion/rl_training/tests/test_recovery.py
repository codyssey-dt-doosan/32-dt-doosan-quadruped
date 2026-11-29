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
