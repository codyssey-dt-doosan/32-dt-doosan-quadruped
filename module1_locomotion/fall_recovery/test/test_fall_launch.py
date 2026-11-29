import importlib.util
from pathlib import Path

import pytest

LAUNCH = Path(__file__).resolve().parents[1] / "launch" / "fall_recovery.launch.py"


def load_launch(path):
    spec = importlib.util.spec_from_file_location("fall_launch_under_test", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_default_mode_keeps_current_values():
    p = load_launch(LAUNCH).node_params("set_pose", "corridor")
    assert (p["fall_deg"], p["recover_delay"], p["reset_timeout"], p["mode"]) == (60.0, 1.5, 5.0, "set_pose")


def test_joint_mode_values():
    p = load_launch(LAUNCH).node_params("joint", "corridor")
    assert (p["fall_deg"], p["recover_delay"], p["reset_timeout"], p["mode"]) == (45.0, 0.5, 6.0, "joint")
    assert p["max_retries"] == 3 and p["upright_deg"] == 20.0 and p["pose_tol"] == 0.45


def test_unknown_mode_rejected():
    with pytest.raises(ValueError):
        load_launch(LAUNCH).node_params("bogus", "corridor")
