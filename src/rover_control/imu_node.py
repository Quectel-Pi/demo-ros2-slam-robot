# Convert readings from the IMU driver into timestamped ROS messages.
"""Optional ROS 2 sensor_msgs/Imu publisher; orientation is unavailable."""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import time

from .imu import MPU6050

READ_FAILURES_BEFORE_REOPEN = 3
REOPEN_INTERVAL_S = 0.05
RECOVERY_SAMPLES = 3


# Run the inertial publisher and handle shutdown.
def main() -> None:
    parser = argparse.ArgumentParser(description="MPU6050 ROS 2 publisher")
    parser.add_argument("--config", required=True, help="Path to imu_config.json")
    args = parser.parse_args()
    config = json.loads(Path(args.config).read_text(encoding="utf-8"))
    rate = float(config["publish_rate_hz"])
    if not 1 <= rate <= 200:
        raise ValueError("publish_rate_hz must be between 1 and 200")
    gyro_variance = float(config["gyro_variance_rad2_s2"])
    if gyro_variance <= 0:
        raise ValueError("gyro_variance_rad2_s2 must be positive")
    accel_bias = tuple(float(value) for value in config["accel_bias_mps2"])
    accel_scale = tuple(float(value) for value in config["accel_scale"])
    if len(accel_bias) != 3 or len(accel_scale) != 3:
        raise ValueError("accel_bias_mps2/accel_scale must hold three values")
    if any(not math.isfinite(value) or value <= 0 for value in accel_scale):
        raise ValueError("accel_scale values must be positive")
    accel_variance = float(config["accel_variance_mps2_2"])
    if accel_variance <= 0:
        raise ValueError("accel_variance_mps2_2 must be positive")
    sensor = MPU6050(str(config["device"]), int(config["address"]),
                     accel_bias, accel_scale)
    sensor.open()
    try:
        sensor.calibrate_gyro(int(config["gyro_calibration_samples"]), 1.0 / rate)
        import rclpy
        from rclpy.node import Node
        from sensor_msgs.msg import Imu

        # Publish acceleration and angular velocity without claiming an orientation estimate.
        class ImuNode(Node):
            # Configure the sensor, publisher and sampling interval.
            def __init__(self) -> None:
                super().__init__("mpu6050_driver")
                self.publisher = self.create_publisher(Imu, "/imu/data", 10)
                self.failed_reads = 0
                self.reopen_pending = False
                self.next_reopen_at = 0.0
                self.recovery_samples = None
                self.last_sample_at = time.monotonic()
                self.create_timer(1.0 / rate, self.publish_sample)
                self.get_logger().info("MPU6050 ready; orientation unavailable")

            # Timestamp one sensor reading and fill the ROS IMU fields.
            def publish_sample(self) -> None:
                try:
                    if self.reopen_pending:
                        now = time.monotonic()
                        if now < self.next_reopen_at:
                            return
                        self.next_reopen_at = now + REOPEN_INTERVAL_S
                        sensor.close()
                        sensor.open(reuse_configuration=True)
                        self.reopen_pending = False
                        self.failed_reads = 0
                    elif self.failed_reads and not sensor.configuration_matches():
                        self.reopen_pending = True
                        return
                    sample = sensor.read()
                except OSError as exc:
                    if self.recovery_samples is None:
                        self.get_logger().warning(f"IMU read failed: {exc}")
                    self.recovery_samples = 0
                    self.failed_reads += 1
                    if self.failed_reads >= READ_FAILURES_BEFORE_REOPEN:
                        self.reopen_pending = True
                    return
                self.failed_reads = 0
                sample_at = time.monotonic()
                if self.recovery_samples is not None:
                    self.recovery_samples += 1
                    if self.recovery_samples < RECOVERY_SAMPLES:
                        return
                    self.get_logger().info(f"IMU data recovered after {sample_at - self.last_sample_at:.3f} s")
                    self.recovery_samples = None
                self.last_sample_at = sample_at
                message = Imu()
                message.header.stamp = self.get_clock().now().to_msg()
                message.header.frame_id = str(config["frame_id"])
                message.orientation_covariance[0] = -1.0
                for index in (0, 4, 8):
                    message.angular_velocity_covariance[index] = gyro_variance
                    message.linear_acceleration_covariance[index] = accel_variance
                message.angular_velocity.x = sample.gx
                message.angular_velocity.y = sample.gy
                message.angular_velocity.z = sample.gz
                message.linear_acceleration.x = sample.ax
                message.linear_acceleration.y = sample.ay
                message.linear_acceleration.z = sample.az
                self.publisher.publish(message)

        rclpy.init()
        node = None
        try:
            node = ImuNode()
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
    finally:
        sensor.close()


if __name__ == "__main__":
    main()
