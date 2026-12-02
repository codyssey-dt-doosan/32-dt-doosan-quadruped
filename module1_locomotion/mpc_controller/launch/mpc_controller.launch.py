from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument("world", default_value="corridor"),
            DeclareLaunchArgument("planner", default_value="mpc", description="mpc | heading_scan"),
            DeclareLaunchArgument("map_resolution", default_value="0.1", description="elevation_map과 동일해야 함"),
            DeclareLaunchArgument("map_size", default_value="4.0", description="elevation_map과 동일해야 함"),
            DeclareLaunchArgument("leg_animation", default_value="true", description="다리 애니메이션(시각 효과) 켜기"),
            DeclareLaunchArgument("locomotion", default_value="velocity", description="velocity | legged(다리 구동, C안) | walk(지평 MPC 보행 walk_node)"),
            DeclareLaunchArgument("v_max", default_value="0.5", description="전진 속도 상한(m/s)"),
            DeclareLaunchArgument("w_max", default_value="1.0"),
            DeclareLaunchArgument("k_ang", default_value="1.5"),
            DeclareLaunchArgument("align_before_drive_deg", default_value="180.0", description="이 각도보다 크게 돌아야 하면 선회 후 전진"),
            DeclareLaunchArgument("gait_calf_min", default_value="-1.57"),
            DeclareLaunchArgument("gait_lift", default_value="0.04"),
            DeclareLaunchArgument("gait_stride_hz", default_value="3.0"),
            DeclareLaunchArgument("gait_duty", default_value="0.5"),
            DeclareLaunchArgument("gait_depth", default_value="0.25"),
            DeclareLaunchArgument("stability_guard", default_value="false"),
            DeclareLaunchArgument("slope_enter_deg", default_value="4.0"),
            DeclareLaunchArgument("slope_exit_deg", default_value="2.5"),
            DeclareLaunchArgument(
                "speed_schedule", default_value="false", description="경사·회전·전방 근접에서 v_slow로 감속(옵트인)"
            ),
            DeclareLaunchArgument("v_slow", default_value="0.5", description="speed_schedule 감속 속도(m/s)"),
            DeclareLaunchArgument("v_slope", default_value="-1.0", description="경사 속도 상한(m/s); 음수면 v_slow 사용"),
            DeclareLaunchArgument("slope_cap", default_value="true", description="speed_schedule 경사 감속 — false면 회전·근접만(walk: 경사는 auto gait)"),
            Node(
                package="mpc_controller",
                executable="leg_animation_node",
                name="leg_animation",
                output="screen",
                parameters=[{"use_sim_time": True}],
                # 다리 구동(legged·walk)에선 끈다 — JointPositionController가 관절별 12개로 바뀌어 받는 쪽이 없다
                condition=IfCondition(
                    PythonExpression(
                        ["'", LaunchConfiguration("leg_animation"), "'.lower() == 'true' and '",
                         LaunchConfiguration("locomotion"), "' == 'velocity'"]
                    )
                ),
            ),
            Node(
                package="mpc_controller",
                executable="gait_node",
                name="gait",
                output="screen",
                parameters=[{"use_sim_time": True,
                             "calf_min": ParameterValue(LaunchConfiguration("gait_calf_min"), value_type=float),
                             "stride_hz": ParameterValue(LaunchConfiguration("gait_stride_hz"), value_type=float),
                             "duty": ParameterValue(LaunchConfiguration("gait_duty"), value_type=float),
                             "d_nominal": ParameterValue(LaunchConfiguration("gait_depth"), value_type=float),
                             "lift": ParameterValue(LaunchConfiguration("gait_lift"), value_type=float)}],
                condition=IfCondition(PythonExpression(["'", LaunchConfiguration("locomotion"), "' == 'legged'"])),
            ),
            Node(
                package="mpc_controller",
                executable="mpc_controller_node",
                name="mpc_controller",
                output="screen",
                parameters=[
                    {
                        "world": LaunchConfiguration("world"),
                        "stability_guard": ParameterValue(LaunchConfiguration("stability_guard"), value_type=bool),
                        "planner": LaunchConfiguration("planner"),
                        "resolution": ParameterValue(LaunchConfiguration("map_resolution"), value_type=float),
                        "size": ParameterValue(LaunchConfiguration("map_size"), value_type=float),
                        "v_max": ParameterValue(LaunchConfiguration("v_max"), value_type=float),
                        "w_max": ParameterValue(LaunchConfiguration("w_max"), value_type=float),
                        "k_ang": ParameterValue(LaunchConfiguration("k_ang"), value_type=float),
                        "align_before_drive_deg": ParameterValue(LaunchConfiguration("align_before_drive_deg"), value_type=float),
                        "speed_schedule": ParameterValue(LaunchConfiguration("speed_schedule"), value_type=bool),
                        "v_slow": ParameterValue(LaunchConfiguration("v_slow"), value_type=float),
                        "v_slope": ParameterValue(LaunchConfiguration("v_slope"), value_type=float),
                        "slope_cap": ParameterValue(LaunchConfiguration("slope_cap"), value_type=bool),
                        "slope_enter_deg": ParameterValue(LaunchConfiguration("slope_enter_deg"), value_type=float),
                        "slope_exit_deg": ParameterValue(LaunchConfiguration("slope_exit_deg"), value_type=float),
                        "use_sim_time": True,
                    }
                ],
            ),
        ]
    )
