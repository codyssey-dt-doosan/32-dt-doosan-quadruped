import importlib.util
from pathlib import Path

import pytest
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument

LAUNCH = Path(__file__).resolve().parents[1] / "launch" / "walk.launch.py"


def load_launch(path):
    spec = importlib.util.spec_from_file_location("walk_launch_under_test", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def default_text(arg):
    return arg.default_value[0].text


def test_controller_default_is_mpc():
    ld = load_launch(LAUNCH).generate_launch_description()
    args = {e.name: e for e in ld.entities if isinstance(e, DeclareLaunchArgument)}
    assert default_text(args["controller"]) == "mpc" and default_text(args["policy"]) == "flat_v3.npz"


def test_controller_rejects_unknown_value():
    ctx = LaunchContext()
    ctx.launch_configurations["controller"] = "bogus"
    with pytest.raises(ValueError):
        load_launch(LAUNCH)._launch_setup(ctx)


def test_course_args_default_off():
    ld = load_launch(LAUNCH).generate_launch_description()
    args = {e.name: default_text(e) for e in ld.entities if isinstance(e, DeclareLaunchArgument)}
    want = {"stairs_h": "0.0", "stairs_n": "3", "pipes_d": "0.0", "pipes_n": "5", "plate_mu": "0.0"}
    assert {k: args.get(k) for k in want} == want


def test_payload_args_default_off():
    ld = load_launch(LAUNCH).generate_launch_description()
    args = {e.name: default_text(e) for e in ld.entities if isinstance(e, DeclareLaunchArgument)}
    assert args.get("payload_kg") == "0.0" and args.get("payload_xyz") == "0,0,0"


def test_fall_mode_default_set_pose():
    ld = load_launch(LAUNCH).generate_launch_description()
    args = {e.name: e for e in ld.entities if isinstance(e, DeclareLaunchArgument)}
    assert default_text(args["fall_mode"]) == "set_pose" and default_text(args["fall_recovery"]) == "false"


def test_fall_mode_rejects_unknown_value():
    ctx = LaunchContext()
    ctx.launch_configurations["controller"] = "mpc"
    ctx.launch_configurations["fall_mode"] = "bogus"
    with pytest.raises(ValueError, match="fall_mode"):
        load_launch(LAUNCH)._launch_setup(ctx)


def test_gait_args_default_trot():
    ld = load_launch(LAUNCH).generate_launch_description()
    args = {e.name: default_text(e) for e in ld.entities if isinstance(e, DeclareLaunchArgument)}
    assert args["gait_mode"] == "trot" and args["crawl_hz"] == "1.5" and args["crawl_v_max"] == "0.20"


def test_gait_mode_rejects_unknown_value():
    ctx = LaunchContext()
    ctx.launch_configurations.update(controller="mpc", fall_mode="set_pose", gait_mode="gallop")
    with pytest.raises(ValueError):
        load_launch(LAUNCH)._launch_setup(ctx)


def test_gait_slope_dir_default_any_and_rejects_unknown():
    ld = load_launch(LAUNCH).generate_launch_description()
    args = {e.name: default_text(e) for e in ld.entities if isinstance(e, DeclareLaunchArgument)}
    assert args["gait_slope_dir"] == "any"
    ctx = LaunchContext()
    ctx.launch_configurations.update(controller="mpc", fall_mode="set_pose", gait_mode="auto", gait_slope_dir="up")
    with pytest.raises(ValueError):
        load_launch(LAUNCH)._launch_setup(ctx)


def test_foothold_and_calf_min_default_off():
    ld = load_launch(LAUNCH).generate_launch_description()
    args = {e.name: default_text(e) for e in ld.entities if isinstance(e, DeclareLaunchArgument)}
    assert args["foothold"] == "false" and args["calf_min"] == "" and args["foothold_map"] == "lidar"


def test_foothold_rejects_rl_controller():
    ctx = LaunchContext()
    ctx.launch_configurations.update(controller="rl", fall_mode="set_pose", gait_mode="trot", gait_slope_dir="any", foothold="true", foothold_map="lidar", calf_min="", world="corridor", gui="false")
    with pytest.raises(ValueError, match="foothold"):
        load_launch(LAUNCH)._launch_setup(ctx)
