from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument("world", default_value="corridor"),
            DeclareLaunchArgument("patrol_repeat", default_value="true"),
            Node(
                package="patrol_path",
                executable="patrol_path_node",
                name="patrol_path",
                output="screen",
                parameters=[{"world": LaunchConfiguration("world"), "repeat": ParameterValue(LaunchConfiguration("patrol_repeat"), value_type=bool), "use_sim_time": True}],
            ),
        ]
    )
