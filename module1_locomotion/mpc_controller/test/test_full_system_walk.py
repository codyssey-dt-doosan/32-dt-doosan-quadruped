"""full_system.launch.py locomotion:=walk 배선 — gz·브리지는 walk.launch가, 모듈은 walk 전용 인자를 받는다."""
import importlib.util
from pathlib import Path

import pytest
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch_ros.actions import Node

FULL = Path(__file__).resolve().parents[3] / "simulation" / "launch" / "full_system.launch.py"


def setup(**over):
    spec = importlib.util.spec_from_file_location("full_system_under_test", FULL)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    ctx = LaunchContext()
    for e in mod.generate_launch_description().entities:
        if isinstance(e, DeclareLaunchArgument):
            ctx.launch_configurations[e.name] = e.default_value[0].text
    ctx.launch_configurations.update(gui="false", **over)
    return ctx, mod._launch_setup(ctx)


def text(ctx, x):
    return x if isinstance(x, str) else "".join(s if isinstance(s, str) else s.perform(ctx) for s in x)


def args_of(ctx, inc):
    return {text(ctx, k): text(ctx, v) for k, v in inc.launch_arguments}


def includes(ctx, ents):
    out = {}
    for e in ents:
        if isinstance(e, IncludeLaunchDescription):
            src = e.launch_description_source
            src.get_launch_description(ctx)  # 위치 치환을 펼친다(설치된 패키지 share)
            out[Path(src.location).name] = args_of(ctx, e)
    return out


def test_walk_uses_walk_launch_stack_and_no_own_gz():
    ctx, ents = setup(locomotion="walk", inspection="false", gas_safety="false", real_time_factor="0.5")
    assert not any(isinstance(e, ExecuteProcess) and not isinstance(e, Node) for e in ents)  # gz GUI 없음
    assert not any(isinstance(e, Node) and e.node_executable == "parameter_bridge" for e in ents)
    inc = includes(ctx, ents)
    assert "gz_sim.launch.py" not in inc
    w = inc["walk.launch.py"]
    assert (w["gait_mode"], w["foothold"], w["gait_slow_enter"], w["fall_mode"], w["fall_recovery"], w["fh_node"], w["real_time_factor"]) == (
        "auto", "true", "0.0", "joint", "false", "false", "0.5")
    assert inc["elevation_map.launch.py"]["foothold_map"] == "true"
    m = inc["mpc_controller.launch.py"]
    assert (m["speed_schedule"], m["v_slow"], m["slope_cap"], m["locomotion"]) == ("true", "0.3", "false", "walk")
    assert inc["fall_recovery.launch.py"]["mode"] == "joint"
    assert "gauge_ocr.launch.py" not in inc and "plume_sim.launch.py" not in inc


def test_walk_foothold_false_reaches_walk_and_map():
    """foothold:=false가 walk_node 발 디딤과 elevation_map /foothold_map에 같이 닿는다(하드코딩 true였던 것)."""
    ctx, ents = setup(locomotion="walk", inspection="false", gas_safety="false", foothold="false")
    inc = includes(ctx, ents)
    assert inc["walk.launch.py"]["foothold"] == "false" and inc["elevation_map.launch.py"]["foothold_map"] == "false"


def test_velocity_default_unchanged():
    ctx, ents = setup(inspection="false", gas_safety="false")
    inc = includes(ctx, ents)
    assert "gz_sim.launch.py" in inc and "walk.launch.py" not in inc
    assert "foothold_map" not in inc["elevation_map.launch.py"] and "slope_cap" not in inc["mpc_controller.launch.py"]
    assert "mode" not in inc["fall_recovery.launch.py"]


def test_unknown_locomotion_rejected():
    with pytest.raises(ValueError):
        setup(locomotion="bogus")


@pytest.mark.parametrize("locomotion", ["velocity", "walk"])
def test_source_seeking_mode_not_leaked_from_fall_recovery(locomotion):
    """fall_recovery가 선언한 mode(set_pose|joint)가 source_seeking mode로 새던 것 — hybrid를 명시해 넘긴다."""
    ctx, ents = setup(locomotion=locomotion, inspection="false", gas_safety="true")
    assert includes(ctx, ents)["source_seeking.launch.py"]["mode"] == "hybrid"
