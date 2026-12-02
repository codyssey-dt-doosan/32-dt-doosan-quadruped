from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# mode:=joint(walk.launch fall_mode:=joint): 45°에서 바로 감쇠(보행 노드 hold 기준과 같아 사각지대 없음), 기립 정책 6 s 안
MODE_PARAMS = {
    "set_pose": {"fall_deg": 60.0, "recover_delay": 1.5, "reset_timeout": 5.0},
    "joint": {"fall_deg": 45.0, "recover_delay": 0.5, "reset_timeout": 6.0, "pose_tol": 0.45, "policy": "recovery_v1.npz"},
}


def node_params(mode: str, world: str) -> dict:
    if mode not in MODE_PARAMS:
        raise ValueError(f"mode는 set_pose|joint: {mode!r}")
    return {"world": world, "use_sim_time": True, "mode": mode, "upright_deg": 20.0, "debounce": 0.3,
            "max_retries": 3, "stand_z": 0.4, **MODE_PARAMS[mode]}


def _setup(context, *args, **kwargs):
    cfg = lambda k: LaunchConfiguration(k).perform(context)  # noqa: E731
    params = node_params(cfg("mode"), cfg("world"))
    if cfg("auto_reset").lower() == "false":
        params["max_retries"] = 0
    return [Node(package="fall_recovery", executable="fall_recovery_node", name="fall_recovery", output="screen",
                 parameters=[params])]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument("world", default_value="corridor"),
            DeclareLaunchArgument("auto_reset", default_value="true", description="false면 전도 후 포즈 리셋 없이 정지"),
            DeclareLaunchArgument("mode", default_value="set_pose", description="set_pose(포즈 리셋) | joint(관절 기립 정책)"),
            OpaqueFunction(function=_setup),
        ]
    )
