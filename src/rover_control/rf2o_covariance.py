# Supply measurement uncertainty for the filter that combines laser odometry with IMU data.
"""Fill RF2O odometry covariance before robot_localization fusion.

RF2O publishes twist in the laser frame while declaring base_link as the child
frame. Rotate the planar linear velocity by the base_link -> laser yaw so the
message is expressed in base_link as declared.
"""

from __future__ import annotations

import argparse
import copy
import json
import math
from pathlib import Path


UNUSED_VARIANCE = 1e6


# Validate uncertainty settings before forwarding odometry.
def validate_config(config: dict) -> None:
    input_topic = config.get("input_topic")
    output_topic = config.get("output_topic")
    if not isinstance(input_topic, str) or not input_topic.startswith("/"):
        raise ValueError("input_topic must be an absolute ROS topic")
    if not isinstance(output_topic, str) or not output_topic.startswith("/"):
        raise ValueError("output_topic must be an absolute ROS topic")
    if input_topic == output_topic:
        raise ValueError("input_topic and output_topic must differ")
    pose_variance = config.get("pose_variance_m2")
    if not isinstance(pose_variance, list) or len(pose_variance) != 2:
        raise ValueError("pose_variance_m2 must hold x and y variances")
    values = [*pose_variance, config.get("yaw_variance_rad2"),
              config.get("linear_velocity_variance_m2_s2")]
    if any(not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0
           for value in values):
        raise ValueError("all variances must be finite and positive")
    laser_yaw = config.get("laser_yaw_rad")
    if not isinstance(laser_yaw, (int, float)) or not math.isfinite(laser_yaw):
        raise ValueError("laser_yaw_rad must be a finite angle in radians")


# Fill the odometry uncertainty fields used by the state estimator.
def apply_covariance(message, config: dict):
    result = copy.deepcopy(message)
    for covariance in (result.pose.covariance, result.twist.covariance):
        for index in range(36):
            covariance[index] = 0.0
    result.pose.covariance[0] = float(config["pose_variance_m2"][0])
    result.pose.covariance[7] = float(config["pose_variance_m2"][1])
    result.pose.covariance[14] = UNUSED_VARIANCE
    result.pose.covariance[21] = UNUSED_VARIANCE
    result.pose.covariance[28] = UNUSED_VARIANCE
    result.pose.covariance[35] = float(config["yaw_variance_rad2"])
    result.twist.covariance[0] = float(config["linear_velocity_variance_m2_s2"])
    for index in (7, 14, 21, 28, 35):
        result.twist.covariance[index] = UNUSED_VARIANCE
    laser_yaw = float(config["laser_yaw_rad"])
    linear = result.twist.twist.linear
    vx, vy = linear.x, linear.y
    linear.x = math.cos(laser_yaw) * vx - math.sin(laser_yaw) * vy
    linear.y = math.sin(laser_yaw) * vx + math.cos(laser_yaw) * vy
    return result


# Load covariance settings and spin the relay.
def main() -> None:
    parser = argparse.ArgumentParser(description="Add calibrated covariance to RF2O odometry")
    parser.add_argument("--config", required=True, help="Path to rf2o_config.json")
    args = parser.parse_args()
    config = json.loads(Path(args.config).read_text(encoding="utf-8"))
    validate_config(config)

    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.node import Node

    # Bridge raw RF2O output to the odometry topic consumed by the filter.
    class Rf2oCovarianceNode(Node):
        # Connect the input and output topics with the selected uncertainty model.
        def __init__(self) -> None:
            super().__init__("rf2o_covariance_adapter")
            self.publisher = self.create_publisher(Odometry, str(config["output_topic"]), 10)
            self.create_subscription(
                Odometry, str(config["input_topic"]), self.forward, 10)
            self.get_logger().info(
                f"RF2O covariance ready: pose {config['pose_variance_m2']} m^2, "
                f"yaw {config['yaw_variance_rad2']} rad^2, "
                f"vx {config['linear_velocity_variance_m2_s2']} (m/s)^2, "
                f"laser yaw {config['laser_yaw_rad']} rad")

        # Apply configured covariance to each estimate before publishing it.
        def forward(self, message: Odometry) -> None:
            self.publisher.publish(apply_covariance(message, config))

    rclpy.init()
    node = None
    try:
        node = Rf2oCovarianceNode()
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
        except Exception:
            if rclpy.ok():
                raise
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
