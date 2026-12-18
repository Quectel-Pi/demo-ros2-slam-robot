# Read telemetry separately when the drive process does not own the board connection.
"""Opt-in, receive-only board monitor; never writes motor or setup packets."""

import argparse
import math

from .battery import BatteryTelemetry
from .control import DriveConfig
from .transport import SerialTelemetryReader


# Adapt board voltage telemetry to ROS battery messages.
class BatteryPublisher:
    # Connect the telemetry source to a publisher and periodic polling callback.
    def __init__(self, node, telemetry: BatteryTelemetry) -> None:
        from sensor_msgs.msg import BatteryState
        from rclpy.qos import qos_profile_sensor_data

        self.node = node
        self.telemetry = telemetry
        self._message_type = BatteryState
        self._status = None
        self.publisher = node.create_publisher(BatteryState, "/battery_state", qos_profile_sensor_data)
        self.timer = node.create_timer(0.5, self.publish)

    # Poll the board and publish the current battery reading.
    def publish(self) -> None:
        state = self.telemetry.snapshot()
        message = self._message_type()
        age = state["age_s"]
        if age is not None:
            stamp = self.node.get_clock().now().nanoseconds - round(age * 10**9)
            if stamp < 0:
                raise ValueError("ROS clock precedes the battery sample")
            message.header.stamp.sec, message.header.stamp.nanosec = divmod(stamp, 10**9)
        message.header.frame_id = "base_link"
        message.voltage = state["voltage_v"] if state["voltage_v"] is not None else math.nan
        message.present = self.telemetry.voltage_v is not None
        for field in ("temperature", "current", "charge", "capacity", "design_capacity", "percentage"):
            setattr(message, field, math.nan)
        self.publisher.publish(message)
        if state["status"] != self._status:
            self._status = state["status"]
            if self._status == "valid":
                self.node.get_logger().info(f"Battery voltage available: {message.voltage:.3f} V")
            else:
                self.node.get_logger().warning(f"Battery telemetry {self._status}")


# Run the receive-only monitor and release its resources on exit.
def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True, help="Board serial settings in config.json")
    args = parser.parse_args()
    config = DriveConfig.load(args.config)

    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node

    rclpy.init()
    reader = None
    node = None
    try:
        reader = SerialTelemetryReader(config)
        node = Node("rover_battery_monitor")
        publisher = BatteryPublisher(node, reader.battery)
        node.create_timer(0.05, reader.poll)
        node.get_logger().info("Receive-only battery monitor ready; no motor commands are sent")
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            if reader is not None:
                reader.close()
        finally:
            try:
                if node is not None:
                    node.destroy_node()
            finally:
                if rclpy.ok():
                    rclpy.shutdown()


if __name__ == "__main__":
    main()
