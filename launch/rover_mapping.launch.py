# Extend the sensor launch with SLAM Toolbox to estimate the map as the rover moves.
"""C1, RF2O, MPU6050, EKF, camera, Web and SLAM Toolbox."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


# Combine the sensor stack with online mapping and pass through the selected launch options.
def generate_launch_description():
    project = Path(__file__).resolve().parent.parent
    laser_names = ("laser_x", "laser_y", "laser_z", "laser_yaw")
    slam_params = PathJoinSubstitution([
        FindPackageShare("slam_toolbox"), "config", "mapper_params_online_async.yaml"
    ])
    return LaunchDescription([
        *[DeclareLaunchArgument(name) for name in laser_names],
        DeclareLaunchArgument("start_web", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("start_camera", default_value="true", choices=["true", "false"]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(project / "launch" / "rover_sensors_web.launch.py")),
            launch_arguments={
                **{name: LaunchConfiguration(name) for name in laser_names},
                "start_web": LaunchConfiguration("start_web"),
                "start_camera": LaunchConfiguration("start_camera"),
            }.items(),
        ),
        Node(
            package="slam_toolbox", executable="async_slam_toolbox_node",
            name="slam_toolbox", output="screen",
            parameters=[slam_params, str(project / "config" / "rover_slam.yaml")],
        ),
    ])
