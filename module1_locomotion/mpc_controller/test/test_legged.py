import math
import os
import shutil
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml

from mpc_controller.gait_node import (
    CALF_MIN,
    L1,
    L2,
    R_MAX,
    R_MIN,
    SIDE,
    foot_x,
    ik,
    leg_depth,
    stride_half,
    swing_height,
)
from mpc_controller.legged_model import (
    JOINTS,
    POS_CTRL,
    VEL_CTRL,
    bridge_entries,
    make_legged_model,
    make_legged_world,
    write_legged_assets,
)

REPO = Path(__file__).resolve().parents[3]
GO2 = (REPO / "simulation/models/go2/model.sdf").read_text(encoding="utf-8")


def test_model_has_one_controller_per_joint():
    model = ET.fromstring(make_legged_model(GO2)).find("model")
    ctrls = [p for p in model.findall("plugin") if p.get("filename") == POS_CTRL]
    assert len(ctrls) == 12
    # 다중 <joint_name>은 첫 관절만 피드백한다 → 플러그인마다 관절 하나
    assert all(len(c.findall("joint_name")) == 1 for c in ctrls)
    assert sorted(c.find("joint_name").text for c in ctrls) == sorted(JOINTS)
    assert len({c.find("topic").text for c in ctrls}) == 12


def test_model_drops_velocity_control_and_springs_restores_friction():
    model = ET.fromstring(make_legged_model(GO2, mu=0.8)).find("model")
    assert not [p for p in model.findall("plugin") if p.get("filename") == VEL_CTRL]
    assert not list(model.iter("spring_stiffness")) and not list(model.iter("spring_reference"))
    assert len(list(model.iter("damping"))) == 12
    mus = [
        e.text
        for link in model.findall("link")
        if link.get("name").endswith(("_thigh", "_calf"))
        for e in link.iter("mu")
    ]
    assert mus == ["0.8"] * 8


def test_model_keeps_sensors_name_and_other_plugins():
    model = ET.fromstring(make_legged_model(GO2)).find("model")
    assert model.get("name") == "go2"  # /model/go2/* 토픽명 유지
    assert len(list(model.iter("sensor"))) == 4
    assert len(model.findall("plugin")) == 14  # odometry + joint_state + 컨트롤러 12


def test_balanced_video_profile_preserves_navigation_and_dynamics():
    full = ET.fromstring(make_legged_model(GO2)).find("model")
    balanced = ET.fromstring(make_legged_model(GO2, sensor_profile="balanced")).find("model")
    original = ET.fromstring(GO2).find("model")
    for model in (full, balanced):
        link = model.find("link[@name='base_link']")
        for name in ("camera", "thermal"):
            sensor = link.find(f"sensor[@name='{name}']")
            if model is balanced:
                assert float(sensor.findtext("update_rate")) == 5
                width, height = (320, 240) if name == "camera" else (160, 120)
                assert int(sensor.findtext("camera/image/width")) == width
                assert int(sensor.findtext("camera/image/height")) == height
            else:
                assert ET.tostring(sensor) == ET.tostring(original.find(f"link/sensor[@name='{name}']"))
            link.remove(sensor)
    # IMU, LiDAR, geometry, mass, joints and controllers are identical.
    assert ET.tostring(balanced) == ET.tostring(full)


def test_unknown_sensor_profile_rejected():
    with pytest.raises(ValueError, match="sensor_profile"):
        make_legged_model(GO2, sensor_profile="invalid")


def test_balanced_world_disables_shadows_and_preserves_physics():
    text = (REPO / "simulation/worlds/unity_plant.sdf").read_text(encoding="utf-8")
    full = ET.fromstring(make_legged_world(text)).find("world")
    balanced = ET.fromstring(make_legged_world(text, sensor_profile="balanced")).find("world")
    assert balanced.findtext("scene/shadows") == "false"
    assert all(s.text == "false" for s in balanced.findall("light/cast_shadows"))
    assert ET.tostring(balanced.find("physics")) == ET.tostring(full.find("physics"))
    assert [ET.tostring(c) for c in balanced.iter("collision")] == [ET.tostring(c) for c in full.iter("collision")]


def test_model_gains_are_passed_through():
    model = ET.fromstring(make_legged_model(GO2, p_gain=55.0, d_gain=3.5)).find("model")
    ctrl = next(p for p in model.findall("plugin") if p.get("filename") == POS_CTRL)
    assert ctrl.find("p_gain").text == "55.0" and ctrl.find("d_gain").text == "3.5"


def test_model_fails_loudly_when_source_changes():
    with pytest.raises(ValueError, match="VelocityControl"):
        make_legged_model(GO2.replace(VEL_CTRL, "gz-sim-gone"))
    with pytest.raises(ValueError, match="revolute"):
        make_legged_model(
            GO2.replace('<joint name="RR_calf_joint" type="revolute">', '<joint name="RR_calf_joint" type="fixed">')
        )


@pytest.mark.parametrize("world", ["corridor", "factory"])
def test_world_swaps_only_the_go2_include(world):
    text = (REPO / f"simulation/worlds/{world}.sdf").read_text(encoding="utf-8")
    out = make_legged_world(text)
    assert out.count("model://go2_legged") == 1
    assert "model://go2<" not in out
    assert "<name>go2</name>" in out
    with pytest.raises(ValueError, match="include"):
        make_legged_world(text.replace("model://go2", "model://none"))


def test_bridge_entries_cover_all_joints():
    entries = bridge_entries()
    assert [e["ros_topic_name"] for e in entries] == [f"/legged/{j}" for j in JOINTS]
    assert all(e["gz_topic_name"] == f"/model/go2{e['ros_topic_name']}" for e in entries)
    assert all(e["direction"] == "ROS_TO_GZ" and e["gz_type_name"] == "gz.msgs.Double" for e in entries)


def fk(thigh: float, calf: float) -> tuple:
    """순기구학: thigh 축 기준 발끝 (앞 +x, 아래 d). thigh 양수 = 다리 뒤로."""
    shank = thigh + calf
    return -(L1 * math.sin(thigh) + L2 * math.sin(shank)), L1 * math.cos(thigh) + L2 * math.cos(shank)


def test_ik_matches_spike_postures():
    thigh, calf = ik(0.0, 0.2242)  # 기립 스파이크 자세
    assert abs(thigh - 0.45) < 0.01 and abs(calf + 1.35) < 0.01
    thigh, calf = ik(0.0, 0.25)  # trot 명목 자세
    assert abs(thigh - 0.338) < 0.005 and abs(calf + 0.978) < 0.005


def test_ik_round_trips_through_fk():
    for x in (-0.05, 0.0, 0.06):
        for d in (0.21, 0.25, 0.27):
            fx, fd = fk(*ik(x, d))
            assert math.isclose(fx, x, abs_tol=1e-9) and math.isclose(fd, d, abs_tol=1e-9)


def test_ik_clamps_instead_of_raising():
    for x, d in ((0.0, 0.05), (0.0, 0.0), (0.0, 0.5), (0.3, 0.3)):
        thigh, calf = ik(x, d)
        assert CALF_MIN <= calf <= 0.0
        assert R_MIN - 1e-9 <= math.hypot(*fk(thigh, calf)) <= R_MAX + 1e-9


def test_terrain_knee_range_reaches_seven_cm_swing_without_clipping():
    # Old 90-degree knee limit clips a 7 cm swing to roughly 4 cm.
    _, old_d = fk(*ik(0., .25-.07))
    assert .25-old_d < .05
    x, d = fk(*ik(0., .25-.07, calf_min=-2.2))
    assert x == pytest.approx(0., abs=1e-9)
    assert d == pytest.approx(.18)


def test_swing_height_profile():
    assert swing_height(0.0, 0.5, 0.04) == 0.0 and swing_height(0.49, 0.5, 0.04) == 0.0  # 지지
    assert math.isclose(swing_height(0.75, 0.5, 0.04), 0.04)  # 스윙 중앙
    assert swing_height(0.5, 0.5, 0.04) < 1e-9 and swing_height(0.999, 0.5, 0.04) < 1e-3  # 경계 연속
    assert swing_height(0.9, 1.0, 0.04) == 0.0  # duty 1 = 항상 지지


def test_leg_depth_ramps_from_straight_to_nominal():
    assert leg_depth(0.0, 0.0, 0.25) == R_MAX
    assert leg_depth(1.0, 0.0, 0.25) == 0.25
    assert leg_depth(5.0, 0.04, 0.25) == pytest.approx(0.21)


def test_stride_half_straight_is_same_on_both_sides():
    left = stride_half(0.3, 0.0, SIDE["FL"], 0.25, 0.33, 0.10)
    right = stride_half(0.3, 0.0, SIDE["FR"], 0.25, 0.33, 0.10)
    assert left == right == 0.3 * 0.25 / 2


def test_stride_half_turn_is_antisymmetric():
    # w > 0(좌회전): 좌측 발은 반대로, 우측 발은 더 쓸어야 한다
    left = stride_half(0.0, 0.5, SIDE["RL"], 0.25, 0.33, 0.10)
    right = stride_half(0.0, 0.5, SIDE["RR"], 0.25, 0.33, 0.10)
    assert left < 0.0 < right and math.isclose(left, -right)


def test_stride_half_reverse_and_clamp():
    assert stride_half(-0.2, 0.0, 1.0, 0.25, 0.33, 0.10) == -stride_half(0.2, 0.0, 1.0, 0.25, 0.33, 0.10)
    assert stride_half(5.0, 0.0, 1.0, 0.25, 0.33, 0.10) == 0.10
    assert stride_half(-5.0, 0.0, 1.0, 0.25, 0.33, 0.10) == -0.10


def test_foot_x_sweeps_back_in_stance_and_returns_in_swing():
    x0 = 0.05
    assert foot_x(0.0, 0.5, x0) == x0  # 지지 시작: 앞
    assert math.isclose(foot_x(0.25, 0.5, x0), 0.0, abs_tol=1e-12)
    assert math.isclose(foot_x(0.5, 0.5, x0), -x0)  # 지지 끝 = 스윙 시작: 뒤
    assert math.isclose(foot_x(0.75, 0.5, x0), 0.0, abs_tol=1e-12)
    assert math.isclose(foot_x(0.999999, 0.5, x0), x0, abs_tol=1e-6)  # 주기 경계 연속
    assert math.isclose(foot_x(0.4999, 0.5, x0), -x0, abs_tol=1e-3)  # 지지→스윙 경계 연속


def test_foot_x_zero_cases():
    for phase in (0.0, 0.3, 0.7):
        assert foot_x(phase, 0.5, 0.0) == 0.0
        assert foot_x(phase, 1.0, 0.05) == 0.0


def test_write_legged_assets_writes_converted_files():
    world_file, bridge_yaml, models_dir = write_legged_assets(str(REPO / "simulation"), "corridor")
    try:
        model = ET.parse(os.path.join(models_dir, "go2_legged", "model.sdf")).getroot().find("model")
        plugins = [p.get("filename") for p in model.findall("plugin")]
        assert plugins.count(POS_CTRL) == 12 and VEL_CTRL not in plugins
        assert os.path.isfile(os.path.join(models_dir, "go2_legged", "model.config"))
        assert os.path.basename(world_file) == "corridor.sdf"
        assert Path(world_file).read_text(encoding="utf-8").count("model://go2_legged") == 1
        assert len(yaml.safe_load(Path(bridge_yaml).read_text(encoding="utf-8"))) == 12
    finally:
        shutil.rmtree(os.path.dirname(world_file))


def test_write_legged_assets_unknown_world():
    with pytest.raises(FileNotFoundError):
        write_legged_assets(str(REPO / "simulation"), "no_such_world")


from mpc_controller.legged_model import (  # noqa: E402
    FORCE_CTRL,
    RAMP_NAME,
    WRENCH_SYS,
    force_topic,
    ramp_spawn_z,
    ros_force_topic,
)

CORRIDOR = (REPO / "simulation/worlds/corridor.sdf").read_text(encoding="utf-8")


def test_defaults_add_nothing_new():
    m = make_legged_model(GO2)
    assert FORCE_CTRL not in m and "<sphere>" not in m
    w = make_legged_world(CORRIDOR)
    assert WRENCH_SYS not in w and RAMP_NAME not in w
    assert len(bridge_entries()) == 12


def test_force_plugins_come_after_position_controllers():
    model = ET.fromstring(make_legged_model(GO2, force_ctrl=True)).find("model")
    names = [p.get("filename") for p in model.findall("plugin")]
    assert names.count(FORCE_CTRL) == 12
    assert max(i for i, n in enumerate(names) if n == POS_CTRL) < min(i for i, n in enumerate(names) if n == FORCE_CTRL)
    joints = sorted(p.find("joint_name").text for p in model.findall("plugin") if p.get("filename") == FORCE_CTRL)
    assert joints == sorted(JOINTS)


def test_sphere_feet_on_four_calves_with_leg_friction():
    model = ET.fromstring(make_legged_model(GO2, mu=0.7, foot_r=0.02)).find("model")
    feet = [c for link in model.findall("link") for c in link.findall("collision") if c.get("name") == "foot"]
    assert len(feet) == 4
    for c in feet:
        assert c.find("pose").text == "0 0 -0.1 0 0 0"
        assert c.find("geometry/sphere/radius").text == "0.02"
        assert c.find("surface/friction/ode/mu").text == "0.7"


def test_joint_damping_override_only_when_asked():
    """damping 1.0은 gz-sim 8.6/DART에서 정지 상태에도 calf ≈1 N·m를 먹어 힘 제어를 깨뜨림 — 옵트인으로만 0."""
    kept = ET.fromstring(make_legged_model(GO2)).find("model")
    assert {j.find("axis/dynamics/damping").text for j in kept.findall("joint")} == {"1.0"}
    zeroed = ET.fromstring(make_legged_model(GO2, damping=0.0)).find("model")
    assert [j.find("axis/dynamics/damping").text for j in zeroed.findall("joint")] == ["0.0"] * 12


def test_world_wrench_plugin_and_ramp():
    root = ET.fromstring(make_legged_world(CORRIDOR, wrench=True, ramp_deg=15.0))
    world = root.find("world")
    assert any(p.get("filename") == WRENCH_SYS for p in world.findall("plugin"))
    ramp = next(m for m in world.findall("model") if m.get("name") == RAMP_NAME)
    x, y, z, roll, pitch, yaw = (float(v) for v in ramp.find("pose").text.split())
    assert (x, y) == (-20.0, 0.0) and pitch == pytest.approx(-math.radians(15))
    go2 = next(i for i in world.findall("include") if i.find("uri").text == "model://go2_legged")
    assert float(go2.find("pose").text.split()[2]) == pytest.approx(ramp_spawn_z(15.0))
    assert ramp_spawn_z(0.0) == pytest.approx(0.5)  # 판 두께 0.1 위 0.4


def test_world_ramp_zero_is_identical_to_default():
    assert make_legged_world(CORRIDOR, ramp_deg=0.0) == make_legged_world(CORRIDOR)


def test_bridge_force_entries():
    entries = bridge_entries(force=True)
    assert len(entries) == 24
    f = [e for e in entries if e["ros_topic_name"].startswith("/legged_force/")]
    assert len(f) == 12 and f[0]["gz_topic_name"] == force_topic(JOINTS[0]) and f[0]["direction"] == "ROS_TO_GZ"
    assert ros_force_topic("FL_hip_joint") == "/legged_force/FL_hip_joint"


def test_write_legged_assets_passes_options_through():
    world_file, bridge_yaml, models_dir = write_legged_assets(
        str(REPO / "simulation"), "corridor", force_ctrl=True, foot_r=0.02, wrench=True, ramp_deg=10.0
    )
    try:
        sdf = Path(models_dir, "go2_legged", "model.sdf").read_text(encoding="utf-8")
        assert sdf.count(FORCE_CTRL) == 12 and sdf.count("<sphere>") == 4
        w = Path(world_file).read_text(encoding="utf-8")
        assert WRENCH_SYS in w and RAMP_NAME in w
        assert len(yaml.safe_load(Path(bridge_yaml).read_text(encoding="utf-8"))) == 24
    finally:
        shutil.rmtree(os.path.dirname(world_file))


def test_slope_boxes_geometry():
    from mpc_controller.legged_model import SLOPE_FLAT, SLOPE_T, slope_boxes

    th = math.radians(20)
    up, flat, down = slope_boxes(-18.0, 20.0, 3.0)
    assert up[0] == "walk_slope_up" and up[2] == pytest.approx(-th) and up[3] == 3.0
    assert up[1][0] == pytest.approx(-18.0 + 1.5 * math.cos(th) + SLOPE_T / 2 * math.sin(th))
    assert up[1][2] == pytest.approx(1.5 * math.sin(th) - SLOPE_T / 2 * math.cos(th))
    x1 = -18.0 + 3.0 * math.cos(th)
    assert flat[1] == pytest.approx((x1 + SLOPE_FLAT / 2, 0.0, 3.0 * math.sin(th) - SLOPE_T / 2)) and flat[2] == 0.0
    assert down[2] == pytest.approx(th) and down[1][0] == pytest.approx(x1 + SLOPE_FLAT + 1.5 * math.cos(th) - SLOPE_T / 2 * math.sin(th))


def test_world_slope_adds_three_static_boxes_two_metres_ahead():
    root = ET.fromstring(make_legged_world(CORRIDOR, slope_deg=15.0, slope_len=3.0))
    world = root.find("world")
    boxes = [m for m in world.findall("model") if m.get("name", "").startswith("walk_slope_")]
    assert [m.get("name") for m in boxes] == ["walk_slope_up", "walk_slope_flat", "walk_slope_down"]
    assert all(m.find("static").text == "true" for m in boxes)
    x = float(boxes[0].find("pose").text.split()[0])
    assert x == pytest.approx(-20.0 + 2.0 + 1.5 * math.cos(math.radians(15)) + 0.05 * math.sin(math.radians(15)))
    size = boxes[1].find("link/collision/geometry/box/size").text.split()
    assert size == ["2.0", "3.4", "0.1"]
    assert make_legged_world(CORRIDOR, slope_deg=0.0) == make_legged_world(CORRIDOR)
    with pytest.raises(ValueError):
        make_legged_world(CORRIDOR, slope_deg=15.0, ramp_deg=15.0)


def test_contact_option_adds_foot_sensors_world_system_and_bridge():
    """contact=True: 발 구마다 contact 센서, 월드에 Contact 시스템, 브리지 GZ→ROS 4개. 기본값은 출력 불변."""
    from mpc_controller.legged_model import CONTACT_SYS, LEGS, contact_gz_topic, contact_ros_topic

    model = ET.fromstring(make_legged_model(GO2, foot_r=0.02, contact=True)).find("model")
    sensors = [s for link in model.findall("link") for s in link.findall("sensor") if s.get("type") == "contact"]
    assert sorted(s.get("name") for s in sensors) == [f"{leg}_foot_contact" for leg in sorted(LEGS)]
    assert {s.find("contact/collision").text for s in sensors} == {"foot"}
    with pytest.raises(ValueError):
        make_legged_model(GO2, contact=True)  # 발 구 없으면 센서 대상 없음
    assert make_legged_model(GO2, foot_r=0.02, contact=False) == make_legged_model(GO2, foot_r=0.02)

    world = ET.fromstring(make_legged_world(CORRIDOR, contact=True)).find("world")
    assert any(p.get("filename") == CONTACT_SYS for p in world.findall("plugin"))
    assert make_legged_world(CORRIDOR, contact=False) == make_legged_world(CORRIDOR)

    c = [e for e in bridge_entries(contact_world="corridor") if e["ros_topic_name"].startswith("/legged_contact/")]
    assert len(c) == 4 and c[0]["direction"] == "GZ_TO_ROS" and c[0]["ros_type_name"] == "ros_gz_interfaces/msg/Contacts"
    assert contact_gz_topic("corridor", "FL") == "/world/corridor/model/go2/link/FL_calf/sensor/FL_foot_contact/contact"
    assert contact_ros_topic("FL") == "/legged_contact/FL"
    assert bridge_entries() == bridge_entries(contact_world=None)


def test_world_real_time_factor_option():
    """real_time_factor < 1이면 physics 목표 RTF를 바꾸고, 기본 1.0은 출력 불변."""
    world = ET.fromstring(make_legged_world(CORRIDOR, real_time_factor=0.5)).find("world")
    assert world.find("physics/real_time_factor").text == "0.5"
    assert make_legged_world(CORRIDOR, real_time_factor=1.0) == make_legged_world(CORRIDOR)


def test_physics_step_preserves_terrain_and_passes_through_assets():
    source = (REPO / "simulation/worlds/unity_plant.sdf").read_text()
    original = ET.fromstring(source).find("world")
    world_file, _, _ = write_legged_assets(str(REPO / "simulation"), "unity_plant", max_step_size=0.004)
    changed = ET.parse(world_file).getroot().find("world")
    assert float(changed.find("physics/max_step_size").text) == 0.004
    assert [ET.tostring(c) for c in changed.findall("model")] == [ET.tostring(c) for c in original.findall("model")]
    assert make_legged_world(source) == make_legged_world(source, max_step_size=None)
    for bad in (0, -0.001, float("nan"), float("inf")):
        with pytest.raises(ValueError):
            make_legged_world(source, max_step_size=bad)


COURSE_PREFIX = ("walk_stair_", "walk_pipe_", "walk_plate")


def _course_models(**kw) -> list:
    world = ET.fromstring(make_legged_world(CORRIDOR, **kw)).find("world")
    return [m for m in world.findall("model") if m.get("name", "").startswith(COURSE_PREFIX)]


def _x_extent(m) -> tuple:
    x = float(m.find("pose").text.split()[0])
    geo = m.find("link/collision/geometry")
    half = float(geo.find("box/size").text.split()[0]) / 2 if geo.find("box") is not None else float(geo.find("cylinder/radius").text)
    return x - half, x + half


def test_stairs_boxes_geometry():
    from mpc_controller.legged_model import stairs_boxes, stairs_len

    steps = stairs_boxes(-18.0, 0.08, 3)
    assert [s[0] for s in steps] == ["walk_stair_1", "walk_stair_2", "walk_stair_3"]
    _, (x, y, z), size_x = steps[2]
    assert (x - size_x / 2, x + size_x / 2) == pytest.approx((-17.4, -15.4))
    assert y == 0.0 and z == pytest.approx(0.20)
    _, (x, _, z), size_x = steps[0]
    assert (x - size_x / 2, x + size_x / 2) == pytest.approx((-18.0, -14.8)) and z == pytest.approx(0.04)
    assert stairs_len(3) == pytest.approx(3.2)


def test_world_course_models_and_defaults_unchanged():
    from mpc_controller.legged_model import PLATE_T, SLOPE_W

    stairs = _course_models(stairs_h=0.08)
    assert [m.get("name") for m in stairs] == ["walk_stair_1", "walk_stair_2", "walk_stair_3"]
    assert all(m.find("static").text == "true" for m in stairs)
    assert _x_extent(stairs[0])[0] == pytest.approx(-18.0)
    assert stairs[0].find("link/collision/geometry/box/size").text.split()[1:] == [str(SLOPE_W), "0.08"]
    assert len(_course_models(stairs_h=0.08, stairs_n=2)) == 2

    pipes = _course_models(pipes_d=0.06)
    assert [m.get("name") for m in pipes] == [f"walk_pipe_{i}" for i in range(5)]
    for i, m in enumerate(pipes):
        x, _, z, roll, _, _ = (float(v) for v in m.find("pose").text.split())
        assert x == pytest.approx(-17.5 + 0.6 * i) and z == pytest.approx(0.03) and roll == pytest.approx(math.pi / 2)
        cyl = m.find("link/collision/geometry/cylinder")
        assert float(cyl.find("radius").text) == pytest.approx(0.03) and float(cyl.find("length").text) == SLOPE_W
    assert len(_course_models(pipes_d=0.06, pipes_n=3)) == 3

    (plate,) = _course_models(plate_mu=0.3)
    assert plate.get("name") == "walk_plate" and _x_extent(plate) == pytest.approx((-18.0, -15.0))
    assert float(plate.find("pose").text.split()[2]) == pytest.approx(PLATE_T / 2)
    ode = plate.find("link/collision/surface/friction/ode")
    assert ode.find("mu").text == ode.find("mu2").text == "0.3"

    off = dict(stairs_h=0.0, stairs_n=3, pipes_d=0.0, pipes_n=5, plate_mu=0.0)
    assert make_legged_world(CORRIDOR, **off) == make_legged_world(CORRIDOR)
    assert make_legged_world(CORRIDOR, slope_deg=15.0, **off) == make_legged_world(CORRIDOR, slope_deg=15.0)
    assert not _course_models()


def test_course_args_are_exclusive():
    names = ("slope_deg", "ramp_deg", "stairs_h", "pipes_d", "plate_mu")
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            with pytest.raises(ValueError, match="하나만"):
                make_legged_world(CORRIDOR, **{a: 0.05, b: 0.05})


def test_courses_end_before_first_obstacle():
    """코스는 스폰 x −20 + 2.0에서 시작해 corridor 첫 장애물(obstacle_2, x −6) 앞에서 끝난다."""
    from mpc_controller.legged_model import PLATE_LEN, pipes_len, stairs_len

    assert pipes_len(5) == pytest.approx(3.4)
    for kw, length in (({"stairs_h": 0.10}, stairs_len(3)), ({"pipes_d": 0.08}, pipes_len(5)), ({"plate_mu": 0.2}, PLATE_LEN)):
        start, end = min(_x_extent(m)[0] for m in _course_models(**kw)), max(_x_extent(m)[1] for m in _course_models(**kw))
        assert start >= -18.0 - 1e-6 and end <= -18.0 + length + 1e-6
        assert -18.0 + length < -6.5


@pytest.mark.parametrize(
    "kw, last",
    [({"stairs_h": 0.05, "stairs_n": 2}, "walk_stair_2"), ({"pipes_d": 0.04, "pipes_n": 2}, "walk_pipe_1"), ({"plate_mu": 0.2}, "walk_plate")],
)
def test_write_legged_assets_passes_course_args(kw, last):
    world_file, _, _ = write_legged_assets(str(REPO / "simulation"), "corridor", **kw)
    try:
        assert [m.get("name") for m in ET.parse(world_file).getroot().find("world").findall("model")][-1] == last
    finally:
        shutil.rmtree(os.path.dirname(world_file))


def test_payload_adds_mass_and_shifts_base_inertial():
    """모르는 짐: base_link 질량 += kg, 관성 원점 = 합성 CoM, 대각 관성은 평행축으로 더한다. 기본 0이면 그대로."""
    base = ET.fromstring(make_legged_model(GO2)).find("model/link[@name='base_link']/inertial")
    assert base.find("pose") is None and base.find("mass").text == "6.0"
    inr = ET.fromstring(make_legged_model(GO2, payload_kg=2.0, payload_xyz=(0.1, 0.0, 0.0))).find("model/link[@name='base_link']/inertial")
    assert float(inr.find("mass").text) == pytest.approx(8.0)
    assert [float(v) for v in inr.find("pose").text.split()] == pytest.approx([0.025, 0, 0, 0, 0, 0])
    assert float(inr.find("inertia/iyy").text) == pytest.approx(0.12 + 6 * 0.025**2 + 2 * 0.075**2)
    assert float(inr.find("inertia/ixx").text) == pytest.approx(0.07)
