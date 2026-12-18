# Keep supervised phone scenarios separate from the normal operator session.
"""Mapping, Nav2, forward guard, and the phone test page in one entry."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


# Assemble the phone test stack with navigation, obstacle checks and the test interface.
def generate_launch_description():
    project = Path(__file__).resolve().parent.parent
    return LaunchDescription([
        DeclareLaunchArgument("laser_x", default_value="0.027"),
        DeclareLaunchArgument("laser_y", default_value="0.0"),
        DeclareLaunchArgument("laser_z", default_value="0.080"),
        DeclareLaunchArgument("laser_yaw", default_value="3.1416"),
        DeclareLaunchArgument("robot_radius", default_value="0.16"),
        DeclareLaunchArgument("motor_config", default_value=str(project / "config.json")),
        DeclareLaunchArgument("start_motor_bridge", default_value="true",
                              choices=["true", "false"]),
        DeclareLaunchArgument("nav_profile", default_value="test",
                              choices=["test", "formal"]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(project / "launch" / "rover_navigation.launch.py")),
            launch_arguments={
                "laser_x": LaunchConfiguration("laser_x"),
                "laser_y": LaunchConfiguration("laser_y"),
                "laser_z": LaunchConfiguration("laser_z"),
                "laser_yaw": LaunchConfiguration("laser_yaw"),
                "robot_radius": LaunchConfiguration("robot_radius"),
                "start_mapping": "true",
                "web_mode": "test",
                "start_motor_bridge": LaunchConfiguration("start_motor_bridge"),
                "motor_config": LaunchConfiguration("motor_config"),
                "start_forward_stop_guard": "true",
                "nav2_profile": LaunchConfiguration("nav_profile"),
            }.items(),
        ),
    ])
