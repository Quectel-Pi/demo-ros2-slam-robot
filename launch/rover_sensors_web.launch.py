# Establish local motion estimates before adding global localization or mapping.
"""C1, RF2O, MPU6050, EKF, USB camera and read-only Web."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


# Wire lidar and IMU inputs to local odometry, then add the requested camera and Web nodes.
def generate_launch_description():
    project = Path(__file__).resolve().parent.parent
    c1_launch = PathJoinSubstitution([
        FindPackageShare("sllidar_ros2"), "launch", "sllidar_c1_launch.py"
    ])
    laser_arguments = [DeclareLaunchArgument(name)
                       for name in ("laser_x", "laser_y", "laser_z", "laser_yaw")]
    return LaunchDescription([
        *laser_arguments,
        DeclareLaunchArgument("start_web", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("start_camera", default_value="true", choices=["true", "false"]),
        Node(
            package="tf2_ros", executable="static_transform_publisher",
            name="laser_mount_tf",
            arguments=["--x", LaunchConfiguration("laser_x"),
                       "--y", LaunchConfiguration("laser_y"),
                       "--z", LaunchConfiguration("laser_z"),
                       "--roll", "0", "--pitch", "0",
                       "--yaw", LaunchConfiguration("laser_yaw"),
                       "--frame-id", "base_link", "--child-frame-id", "laser"],
        ),
        Node(
            package="tf2_ros", executable="static_transform_publisher",
            name="imu_mount_tf",
            # MPU6050 is mounted backward (pin header forward); RPY is the
            # imu_link pose in base_link from the six-face calibration.
            arguments=["--x", "0", "--y", "0", "--z", "0",
                       "--roll", "-0.0510", "--pitch", "0.0462",
                       "--yaw", "3.1072",
                       "--frame-id", "base_link", "--child-frame-id", "imu_link"],
        ),
        ExecuteProcess(cmd=["rover-imu", "--config", str(project / "imu_config.json")],
                       output="screen"),
        Node(
            package="rf2o_laser_odometry", executable="rf2o_laser_odometry_node",
            name="rf2o_laser_odometry", output="screen",
            arguments=["--ros-args", "--log-level", "rf2o_laser_odometry:=ERROR"],
            parameters=[{
                "laser_scan_topic": "/scan", "odom_topic": "/odom_rf2o_raw",
                "publish_tf": False, "base_frame_id": "base_link",
                "odom_frame_id": "odom", "init_pose_from_topic": "", "freq": 20.0,
            }],
        ),
        ExecuteProcess(
            cmd=["python3", "-m", "rover_control.rf2o_covariance",
                 "--config", str(project / "rf2o_config.json")],
            output="screen",
        ),
        Node(
            package="robot_localization", executable="ekf_node",
            name="ekf_filter_node", output="screen",
            parameters=[str(project / "config" / "rover_ekf.yaml")],
        ),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            str(project / "launch" / "rover_camera_web.launch.py")),
            launch_arguments={name: LaunchConfiguration(name)
                              for name in ("start_web", "start_camera")}.items()),
        TimerAction(period=2.0, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(c1_launch),
            launch_arguments={"serial_port": "/dev/ttyUSB0", "frame_id": "laser"}.items(),
        )]),
    ])
