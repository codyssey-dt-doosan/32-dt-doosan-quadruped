"""통합 런치: Gazebo Harmonic + ros_gz_bridge + 모듈 1·2·3."""

import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution


def _launch_setup(context, *args, **kwargs):
    world = LaunchConfiguration("world").perform(context)
    gui = LaunchConfiguration("gui").perform(context).lower() == "true"
    planner = LaunchConfiguration("planner").perform(context)
    map_resolution = LaunchConfiguration("map_resolution").perform(context)
    map_size = LaunchConfiguration("map_size").perform(context)
    leg_animation = LaunchConfiguration("leg_animation").perform(context)
    locomotion = LaunchConfiguration("locomotion").perform(context)
    foothold = "true" if LaunchConfiguration("foothold").perform(context).lower() == "true" else "false"
    traversability = LaunchConfiguration("traversability").perform(context)
    v_max = LaunchConfiguration("v_max").perform(context)
    speed_schedule = LaunchConfiguration("speed_schedule").perform(context)
    inspection = LaunchConfiguration("inspection").perform(context).lower() == "true"
    gas_safety = LaunchConfiguration("gas_safety").perform(context).lower() == "true"
    rtf = LaunchConfiguration("real_time_factor").perform(context)

    sim_share = get_package_share_directory("simulation")
    world_file = os.path.join(sim_share, "worlds", f"{world}.sdf")
    bridge_yaml = os.path.join(sim_share, "config", "ros_gz_bridge.yaml")
    urdf_file = os.path.join(sim_share, "urdf", "go2.urdf")
    models_path = os.path.join(sim_share, "models")

    # 다리 구동 go2(C안, 옵트인): go2 모델·월드를 변환한 임시본으로 바꾸고 관절 명령 브리지를 하나 더 띄운다.
    # 기본(velocity)은 아래를 전혀 타지 않는다 — mpc_controller import도 이 분기 안에서만.
    legged_bridge = []
    walk_stack = []
    module_extra = {}  # 패키지별로 더 넘길 런치 인자
    if locomotion == "legged":
        from mpc_controller.legged_model import write_legged_assets

        terrain_gait = world == "unity_plant"
        world_file, legged_yaml, legged_models = write_legged_assets(
            sim_share, world, sensor_profile=LaunchConfiguration("sensor_profile").perform(context),
            calf_min=-2.2 if terrain_gait else None, foot_r=0.02 if terrain_gait else 0.0,
            max_step_size=0.002 if terrain_gait else None,
        )
        models_path = os.pathsep.join([legged_models, models_path])
        module_extra["mpc_controller"] = {"align_before_drive_deg": "35.0"}
        if terrain_gait:
            module_extra["mpc_controller"].update(
                gait_calf_min="-2.2", gait_lift="0.07", gait_stride_hz="3.5", gait_duty="0.6", gait_depth="0.24",
                v_slow="0.5", v_slope="0.55", slope_enter_deg="6.0", slope_exit_deg="3.0",
                w_max="0.7", k_ang="1.5", stability_guard="false", slope_cap="false",
            )
            module_extra["fall_recovery"] = {"auto_reset": "false"}
        legged_bridge = [
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                name="bridge_legged",
                parameters=[{"config_file": legged_yaml}],
                output="screen",
            )
        ]
    elif locomotion == "walk":
        # 지평 MPC 보행(옵트인): 다리 스택은 walk.launch 그대로 — 변환 모델·일시정지 기동 gz(walk_node가 재개)·브리지 2개·walk_node·joint_servo.
        # full_system은 gz·브리지를 띄우지 않는다. 모듈1 5기능 통합 구성(auto gait·라이다 발 디딤·관절 기립)이고, 경사는 walk_node auto가 맡는다:
        # 플래너 speed_schedule은 경사 감속을 끄고 회전·근접만(v_slow 0.3), 플래너 v=0 회전 후보가 저속 crawl을 켜지 않게 gait_slow_enter 0.
        # elevation_map 노드 하나가 내비 /elevation_map과 /foothold_map을 같이 낸다(walk.launch fh_node:=false).
        walk_stack = [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(get_package_share_directory("mpc_controller"), "launch", "walk.launch.py")),
                launch_arguments={
                    "world": world, "gui": "true" if gui else "false", "real_time_factor": rtf,
                    "gait_mode": "auto", "foothold": foothold, "gait_slow_enter": "0.0",
                    "fall_mode": "joint", "fall_recovery": "false", "fh_node": "false",
                }.items(),
            )
        ]
        module_extra = {
            "elevation_map": {"foothold_map": foothold},
            "mpc_controller": {"speed_schedule": "true", "v_slow": "0.3", "slope_cap": "false"},
            "fall_recovery": {"mode": "joint"},
        }
    elif locomotion != "velocity":
        raise ValueError(f"locomotion은 velocity | legged | walk (받은 값: {locomotion})")

    # macOS는 서버+GUI 한 프로세스(gz sim world.sdf)를 지원하지 않음 → 서버(-s)와 GUI(-g)를 따로 띄운다
    split_gui = gui and sys.platform == "darwin"
    gz_args = f"-r {world_file}" if gui and not split_gui else f"-s -r {world_file}"
    gz_gui = [ExecuteProcess(cmd=["gz", "sim", "-g"], output="screen")] if split_gui else []

    with open(urdf_file, "r", encoding="utf-8") as f:
        robot_description = f.read()

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("ros_gz_sim"),
                "launch",
                "gz_sim.launch.py",
            )
        ),
        launch_arguments={"gz_args": gz_args}.items(),
    )

    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        parameters=[{"config_file": bridge_yaml}],
        remappings=[('/clock', LaunchConfiguration('clock_topic'))],
        output="screen",
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description, "use_sim_time": True}],
        output="screen",
    )

    modules = [
        ("elevation_map", "elevation_map.launch.py"),
        ("mpc_controller", "mpc_controller.launch.py"),
        ("fall_recovery", "fall_recovery.launch.py"),
        ("patrol_path", "patrol_path.launch.py"),
    ]
    if inspection:
        modules += [("gauge_ocr", "gauge_ocr.launch.py"), ("thermal_fusion", "thermal_fusion.launch.py")]
    if gas_safety:
        modules += [
            ("plume_sim", "plume_sim.launch.py"),
            ("source_seeking", "source_seeking.launch.py"),
            ("return_to_home", "return_to_home.launch.py"),
        ]
    module_args = {
        "world": world,
        "planner": planner,
        "map_resolution": map_resolution,
        "map_size": map_size,
        "leg_animation": leg_animation,
        "locomotion": locomotion,
        "traversability": traversability,
        "v_max": v_max,
        "speed_schedule": speed_schedule,
        "patrol_repeat": LaunchConfiguration("patrol_repeat").perform(context),
    }
    # include는 스코프가 없어 fall_recovery의 "mode"(set_pose|joint)가 전역에 남는다 → source_seeking "mode"로 새지 않게 명시
    module_extra["source_seeking"] = {"mode": "hybrid"}
    module_launches = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([FindPackageShare(pkg), "launch", launch_file])
            ),
            launch_arguments={**module_args, **module_extra.get(pkg, {})}.items(),
        )
        for pkg, launch_file in modules
    ]
    if walk_stack:  # gz·브리지·모델 경로는 walk.launch가
        return [*walk_stack, robot_state_publisher, *module_launches]

    return [
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", models_path),
        gz_sim,
        *gz_gui,
        bridge,
        *legged_bridge,
        robot_state_publisher,
        *module_launches,
    ]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument("inspection", default_value="true", description="OCR·열화상 모듈 실행"),
            DeclareLaunchArgument("gas_safety", default_value="true", description="가스 탐색·복귀 모듈 실행"),
            DeclareLaunchArgument(
                "world",
                default_value="corridor",
                description="월드 이름: corridor | factory",
            ),
            DeclareLaunchArgument(
                "gui",
                default_value="true",
                description="Gazebo GUI 사용 여부",
            ),
            DeclareLaunchArgument(
                "planner",
                default_value="mpc",
                description="mpc_controller 플래너: mpc | heading_scan",
            ),
            DeclareLaunchArgument(
                "map_resolution",
                default_value="0.1",
                description="elevation_map·mpc_controller 공용 그리드 셀 크기(m)",
            ),
            DeclareLaunchArgument(
                "map_size",
                default_value="4.0",
                description="elevation_map·mpc_controller 공용 그리드 한 변(m)",
            ),
            DeclareLaunchArgument(
                "leg_animation",
                default_value="true",
                description="다리 애니메이션(시각 효과) 사용 여부",
            ),
            DeclareLaunchArgument(
                "locomotion",
                default_value="velocity",
                description="구동 방식: velocity(몸체 속도 직접, 기본) | legged(다리 구동 trot, C안)"
                " | walk(지평 MPC 보행 walk_node + 발 디딤·Trot/Crawl auto·관절 기립, 모듈1 5기능 통합)",
            ),
            DeclareLaunchArgument(
                "foothold",
                default_value="true",
                description="locomotion:=walk에서 라이다 발 디딤(walk_node foothold + elevation_map /foothold_map). false면 둘 다 끔(블라인드 대조용)",
            ),
            DeclareLaunchArgument(
                "real_time_factor", default_value="1.0",
                description="locomotion:=walk만: 시뮬 실시간 비율(실측은 0.5 — 부하에 IMU·QP 지연이 덜 섞임)",
            ),
            DeclareLaunchArgument("v_max", default_value="0.5", description="mpc_controller 전진 속도 상한(m/s)"),
            DeclareLaunchArgument("clock_topic", default_value="/clock", description="Gazebo clock 출력 토픽"),
            DeclareLaunchArgument("patrol_repeat", default_value="true", description="Home 도착 후 순찰 반복"),
            DeclareLaunchArgument(
                "sensor_profile", default_value="full",
                description="legged 영상 센서: full(원본) | balanced(RGB 320x240, 열화상 160x120, 각 5 Hz)",
            ),
            DeclareLaunchArgument(
                "speed_schedule",
                default_value="false",
                description="mpc_controller 상황별 속도 상한: 경사·회전·전방 근접에서 v_slow(옵트인)",
            ),
            DeclareLaunchArgument(
                "traversability",
                default_value="false",
                description="elevation_map 통과 가능 판정(⑤-2, 경사로용). true면 /elevation_map 값이 높이가 아니라"
                " 막힘 표시(1.0 막힘 / 0.0 통과 지면 / NaN 미관측). /imu가 필요해 factory(IMU 플러그인 없음)에선 정지."
                " 기본 false = 지금 동작",
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )
