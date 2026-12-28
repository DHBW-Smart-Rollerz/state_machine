from pathlib import Path

from ament_index_python import get_package_share_directory
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from launch import LaunchDescription


def generate_launch_description() -> LaunchDescription:
    """Generate the launch description.

    Returns:
        The launch description.
    """
    debug = LaunchConfiguration("debug")
    params_file = LaunchConfiguration("params_file")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "debug", default_value="False", description="Enable debug mode"
            ),
            DeclareLaunchArgument(
                "params_file",
                default_value=str(
                    Path(get_package_share_directory("state_machine"))
                    / "config"
                    / "ros_params.yaml"
                ),
                description="Path to the ROS parameters file",
            ),
            Node(
                package="state_machine",
                namespace="",  # Is also the namespace for loading the params
                executable="state_machine_node",
                name="state_machine",
                parameters=[
                    params_file,
                    # Last entry wins: the launch argument overrides the YAML file
                    {"debug": debug},
                ],
            ),
        ]
    )
