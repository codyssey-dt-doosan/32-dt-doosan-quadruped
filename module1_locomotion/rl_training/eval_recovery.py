"""기립 정책 Genesis 관문. 사용: python eval_recovery.py --run-dir DIR --ckpt model_N.pt [--n 64] [--rolls 60 -60 90 -90 120 -120 180] [--cpu]
조건(초기 roll)마다 그 roll로 감쇠 안착시킨 포즈에서 시작(DR 없음), 5 s 안에 Gazebo recovered와 같은 조건 —
기울기 < 20°이고 max|q − q_nom| ≤ pose_tol이 0.5 s 이어지고 그때 z > 0.28 m — 이 되면 성공.
조건별 성공률, 마지막 줄 GATE PASS(모두 ≥ 95%)/FAIL, 종료 코드 0/1."""
import argparse
import math
import sys
from pathlib import Path

import torch

import cfgs
from export import drift, make_runner, torch_actor_mean
from recovery_env import bucket_of, tilt_of

ROLLS = (60.0, -60.0, 90.0, -90.0, 120.0, -120.0, 180.0)
HORIZON_S, GATE = 5.0, 0.95


def recovered_within(tilt, pose_err, z, dt, hold_s=0.5, tilt_deg=20.0, pose_tol=cfgs.RECOVERY["pose_tol"], z_min=0.28):
    """시계열 (T,) 또는 (T, n) → 성공 여부(텐서). 조건(기울기·자세)이 hold_s 동안 끊김 없이 이어진 시점에 z > z_min."""
    tilt, pose_err, z = (torch.as_tensor(x, dtype=torch.float32) for x in (tilt, pose_err, z))
    ok = (tilt < tilt_deg) & (pose_err <= pose_tol)
    need = math.ceil(hold_s / dt - 1e-9)
    run = torch.zeros(ok.shape[1:], dtype=torch.int32)
    done = torch.zeros(ok.shape[1:], dtype=torch.bool)
    for t in range(ok.shape[0]):
        run = (run + 1) * ok[t]
        done |= (run >= need) & (z[t] > z_min)
    return done


def rollout(runner, roll_deg: float) -> torch.Tensor:
    env = runner.env
    n = env.num_envs
    pos, quat, dof, settled, ok = env._settle(torch.full((n,), roll_deg))
    failed = ~ok.cpu()  # 안착 중 시뮬 오류 env는 실패
    env._randomize(None)  # 안착용 감쇠 → 공칭 게인
    env.reset()
    env._place(torch.arange(n, device=env.device), pos, quat, dof)  # 안착 포즈를 env 순서대로(무작위 복원추출 없이)
    env._update_observation()
    b = [bucket_of(float(t)) for t in settled]
    print(f"roll {roll_deg:+.0f}° 안착 후 기울기: 엎드림 {b.count(0)} · 옆 {b.count(1)} · 뒤집힘 {b.count(2)} · 그 사이 {b.count(None)}")
    tilt, err, z = [], [], []
    for _ in range(round(HORIZON_S / env.dt)):
        a = torch_actor_mean(runner, env.get_observations()["policy"]).to(env.device)
        _, _, dones, _ = env.step(a)
        failed |= dones.cpu()  # 지평 5 s < 에피소드 6 s라 리셋 = 시뮬 오류 — 풀 없이 기립 자세로 리셋되니 실패로 센다
        tilt.append(tilt_of(env.projected_gravity).cpu())
        err.append((env.dof_pos - env.default_dof_pos).abs().max(dim=1).values.cpu())
        z.append(env.base_pos[:, 2].cpu())
    return recovered_within(torch.stack(tilt), torch.stack(err), torch.stack(z), env.dt) & ~failed


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--run-dir", type=Path, required=True)
    ap.add_argument("--ckpt", required=True)
    ap.add_argument("--n", type=int, default=64)
    ap.add_argument("--rolls", type=float, nargs="+", default=list(ROLLS))
    ap.add_argument("--cpu", action="store_true")
    a = ap.parse_args(argv)
    if keys := drift(a.run_dir, "recovery"):
        print("sim2sim이 학습 때와 다르다:", ", ".join(keys))
        return 1
    runner = make_runner(a.n, cpu=a.cpu, dr=False, task="recovery", recovery={**cfgs.RECOVERY, "bank_per_bucket": 0})
    runner.load(str(a.run_dir / a.ckpt), map_location=runner.device)
    torch.manual_seed(0)
    rates = {}
    for r in a.rolls:
        rates[r] = float(rollout(runner, r).float().mean())
        print(f"roll {r:+.0f}°: {rates[r] * 100:.1f}% ({a.n} env)")
    ok = all(v >= GATE for v in rates.values())
    print(f"GATE {'PASS' if ok else 'FAIL'} (≥ {GATE * 100:.0f}% 모든 조건)")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
