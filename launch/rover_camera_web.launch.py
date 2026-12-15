"""USB camera and read-only Web preview."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    camera_info = Path(__file__).resolve().parents[1] / "config" / "rover_usb_camera.yaml"
    return LaunchDescription([
        DeclareLaunchArgument("start_web", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("start_camera", default_value="true", choices=["true", "false"]),
        Node(
            package="usb_cam", executable="usb_cam_node_exe", name="usb_cam",
            namespace="camera", output="screen",
            condition=IfCondition(LaunchConfiguration("start_camera")),
            parameters=[{
                "video_device": "/dev/video0", "framerate": 15.0,
                "io_method": "mmap", "frame_id": "camera_link",
                "pixel_format": "yuyv2rgb", "image_width": 640,
                "image_height": 480, "camera_name": "rover_usb_camera",
                "camera_info_url": camera_info.as_uri(),
            }],
        ),
        ExecuteProcess(cmd=["rover-web-ros-state"], output="screen",
                       condition=IfCondition(LaunchConfiguration("start_web"))),
    ])
