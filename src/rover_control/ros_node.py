# Bridge operator velocity requests to the configured motor transport.
"""Optional ROS 2 adapter for geometry_msgs/Twist on /cmd_vel."""

from __future__ import annotations

import argparse
import math
import time

from .control import Controller, DriveConfig, YawController, ZERO, yaw_command
from .battery_node import BatteryPublisher
from .transport import DryRunTransport, SerialTransport


MOTION_PERMIT_TOPIC = "/motor/operation_permit"
MOTION_PERMIT_S = 0.35


# Parse motor bridge options and run the selected hardware or dry-run transport.
def main() -> None:
    parser = argparse.ArgumentParser(description="Mecanum motor bridge")
    parser.add_argument("--config", required=True, help="Path to config.json")
    parser.add_argument("--require-navigation-sensors", action="store_true",
                        help="Latch a stop when an input required for navigation is stale")
    parser.add_argument("--cmd-topic", default="/cmd_vel",
                        help="Twist topic to drive; use /cmd_vel_safe behind the forward guard")
    parser.add_argument("--session-permit", action="store_true",
                        help="Require a fresh operation permit before accepting motion")
    args = parser.parse_args()

    # Import here so the pure control package works before ROS 2 is installed.
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu, LaserScan
    from std_msgs.msg import String
    from std_srvs.srv import Trigger

    config = DriveConfig.load(args.config)
    controller = Controller(config)
    transport = SerialTransport(config) if config.hardware_enabled else DryRunTransport(config)

    # Combine commands, permits and feedback before sending wheel duties.
    class MotorBridge(Node):
        # Set up the controller, watchdogs, subscriptions and periodic output.
        def __init__(self) -> None:
            super().__init__("hiwonder_motor_bridge")
            latest_sensor = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.create_subscription(Twist, args.cmd_topic, self.on_cmd_vel,
                                     1 if args.require_navigation_sensors else 10)
            self.create_subscription(Imu, "/imu/data", self.on_imu,
                                     latest_sensor)
            self.create_service(Trigger, "/motor/emergency_stop", self.on_estop)
            self.create_service(Trigger, "/motor/reset_emergency_stop", self.on_reset)
            self.safety_fault = self.create_publisher(
                String, "/motor/safety_fault", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.create_timer(0.05, self.on_tick)
            self._zero_repeats = 0
            self._zero_timer = self.create_timer(0.03, self._repeat_zero)
            self._zero_timer.cancel()
            self.yaw = YawController(config)
            self._command = None
            self._command_at = 0.0
            self._last_active_command_at = -math.inf
            self._imu_wz = None
            self._imu_at = 0.0
            self._yaw_fallback_logged = False
            self._navigation_ready = False
            self._input_timeouts = {}
            self._input_samples = {}
            self._input_observed = {}
            if args.session_permit:
                from std_msgs.msg import UInt64

                self._permit_until = 0.0
                self.create_subscription(UInt64, MOTION_PERMIT_TOPIC, self.on_permit,
                                         QoSProfile(depth=1))
            if args.require_navigation_sensors:
                self._input_timeouts = {
                    "/scan": 0.4,
                    "/odom_rf2o": 0.4,
                    "/odometry/filtered": config.command_timeout_s,
                    "/imu/data": config.yaw_imu_timeout_s,
                }
                for topic, message_type in (("/scan", LaserScan), ("/odom_rf2o", Odometry),
                                            ("/odometry/filtered", Odometry)):
                    self.create_subscription(
                        message_type, topic, lambda msg, source=topic: self.on_navigation_input(source, msg),
                        latest_sensor)
            if config.hardware_enabled:
                self.battery_publisher = BatteryPublisher(self, transport.battery)
            self._last_output = ZERO
            transport.write(ZERO)
            self.safety_fault.publish(String(data=""))
            mode = "hardware" if config.hardware_enabled else "dry run"
            self.get_logger().info(f"Motor bridge ready ({mode}); cmd timeout {config.command_timeout_s}s")

        # Cache an eligible velocity and reset yaw feedback on a direction change.
        def on_cmd_vel(self, msg: Twist) -> None:
            now = time.monotonic()
            if not self._motion_allowed(now):
                return
            command = (msg.linear.x, msg.linear.y, msg.angular.z)
            if args.require_navigation_sensors:
                if any(command):
                    self._last_active_command_at = now
                if not self._navigation_ready or controller.estopped:
                    return
            if (self._command is None
                    or abs(msg.angular.z - self._command[2]) > 0.1
                    or msg.angular.z * self._command[2] < 0):
                self.yaw.reset()
            self._command = command
            self._command_at = now

        # Check whether this mode needs a live operation permit.
        def _motion_allowed(self, now: float) -> bool:
            return not args.session_permit or now < self._permit_until

        # Validate the absolute deadline sent by the operation supervisor.
        def on_permit(self, msg) -> None:
            now = time.monotonic()
            # Check the previous deadline first so a late renewal cannot conceal an expired permit.
            self._expire_permit(now)
            deadline = msg.data / 1e9
            self._permit_until = deadline if 0 < deadline - now <= MOTION_PERMIT_S else 0.0
            if not self._motion_allowed(now):
                self._clear_operation()

        # Latch an expired permit and notify the operator of the fault.
        def _expire_permit(self, now: float) -> None:
            if args.session_permit and 0 < self._permit_until <= now:
                self._permit_until = 0.0
                self._clear_operation()
                controller.emergency_stop()
                self.safety_fault.publish(String(data="Operation permit expired"))

        # Forget motion and navigation state when permission ends.
        def _clear_operation(self) -> None:
            self._command = None
            self._navigation_ready = False
            self._last_active_command_at = -math.inf
            self.yaw.reset()
            controller.stop()

        # Track the availability of inputs needed for navigation.
        def on_navigation_input(self, source, msg) -> bool:
            stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            age = (self.get_clock().now().nanoseconds - stamp) / 1e9
            received = time.monotonic()
            self._input_observed[source] = (stamp, received)
            previous, _ = self._input_samples.get(source, (0, 0.0))
            if stamp <= previous or not 0 <= age < self._input_timeouts[source]:
                return False
            self._input_samples[source] = (stamp, received)
            return True

        # Identify navigation inputs that have exceeded their allowed age.
        def _stale_navigation_inputs(self, now):
            if not self._input_timeouts:
                return []
            ros_now = self.get_clock().now().nanoseconds
            stale = []
            for source, timeout in self._input_timeouts.items():
                stamp, received = self._input_samples.get(source, (0, 0.0))
                if (not stamp or not 0 <= now - received < timeout
                        or not 0 <= (ros_now - stamp) / 1e9 < timeout):
                    stale.append(source)
            return stale

        # Store measured yaw rate for feedback and track its freshness.
        def on_imu(self, msg: Imu) -> None:
            if args.require_navigation_sensors and (
                    not math.isfinite(msg.angular_velocity.z)
                    or not self.on_navigation_input("/imu/data", msg)):
                return
            self._imu_wz = msg.angular_velocity.z
            self._imu_at = time.monotonic()

        # Immediately latch the stop on an emergency request.
        def on_estop(self, request, response):
            controller.emergency_stop()
            self._command = None
            self.yaw.reset()
            self._zero_timer.cancel()
            self._zero_repeats = 0
            if args.session_permit:
                self.safety_fault.publish(String(data="Emergency stop latched"))
            try:
                self._write_zero()
                self._last_output = ZERO
                response.success = True
                response.message = "Emergency stop latched"
            except Exception as exc:
                response.success = False
                response.message = f"Stop command failed: {exc}"
            return response

        # Handle an explicit reset request and report the result.
        def on_reset(self, request, response):
            now = time.monotonic()
            if not self._motion_allowed(now):
                response.success = False
                response.message = "Start an operation session before resetting the emergency stop"
                return response
            stale = self._stale_navigation_inputs(now)
            if stale:
                response.success = False
                response.message = "Navigation sensors unavailable: " + ", ".join(stale)
                return response
            if (args.require_navigation_sensors
                    and now - self._last_active_command_at < config.command_timeout_s):
                response.success = False
                response.message = "Velocity commands still active; cancel navigation before resetting"
                return response
            controller.reset_emergency_stop()
            self._command = None
            self.yaw.reset()
            self.safety_fault.publish(String(data=""))
            response.success = True
            response.message = "Emergency stop reset; awaiting a fresh cmd_vel"
            return response

        # Send a zero target directly through the motor transport.
        def _write_zero(self) -> None:
            for attempt in range(4):
                transport.write(ZERO)
                if attempt < 3:
                    time.sleep(0.03)

        # Repeat the zero command during shutdown or recovery.
        def _repeat_zero(self) -> None:
            if not self._zero_repeats:
                return
            try:
                transport.write(ZERO)
            except Exception as exc:
                self._transport_fault(exc)
                return
            self._zero_repeats -= 1
            if not self._zero_repeats:
                self._zero_timer.cancel()

        # Handle a communication failure and report the fault.
        def _transport_fault(self, exc) -> None:
            self._zero_timer.cancel()
            self._zero_repeats = 0
            controller.emergency_stop()
            self.yaw.reset()
            self.get_logger().error(f"Motor transport failed: {exc}")
            self.safety_fault.publish(String(data="Motor transport failed"))
            try:
                transport.write(ZERO)
            except Exception:
                pass
            self._last_output = ZERO

        # Run watchdog checks, compute wheel duties and update the driver.
        def on_tick(self) -> None:
            now = time.monotonic()
            self._expire_permit(now)
            if not self._motion_allowed(now):
                self._clear_operation()
            elif args.require_navigation_sensors:
                stale = self._stale_navigation_inputs(now)
                if not stale:
                    self._navigation_ready = True
                elif self._navigation_ready and not controller.estopped:
                    controller.emergency_stop()
                    self._command = None
                    self.yaw.reset()
                    reason = "Navigation sensor stop latched: " + ", ".join(stale)
                    ros_now = self.get_clock().now().nanoseconds
                    timing = []
                    for source in stale:
                        stamp, received = self._input_observed[source]
                        _, accepted = self._input_samples[source]
                        timing.append(f"{source} received={now - received:.3f}s "
                                      f"stamp_age={(ros_now - stamp) / 1e9:.3f}s accepted={now - accepted:.3f}s")
                    self.get_logger().error(reason + " [" + "; ".join(timing) + "]")
                    self.safety_fault.publish(String(data=reason))
            if (self._command is not None
                    and now - self._command_at < config.command_timeout_s):
                vx, vy, wz = self._command
                if (self._imu_wz is not None
                        and now - self._imu_at <= config.yaw_imu_timeout_s):
                    self._yaw_fallback_logged = False
                    try:
                        mixed = yaw_command(vx, vy, wz, self._imu_wz, self.yaw, now)
                    except ValueError:
                        self.yaw.reset()
                        mixed = wz
                else:
                    mixed = yaw_command(vx, vy, wz, None, self.yaw, now)
                    if (vx or vy or wz) and not self._yaw_fallback_logged:
                        self.get_logger().warning(
                            "IMU yaw rate unavailable; using open-loop yaw")
                        self._yaw_fallback_logged = True
                try:
                    # Keep the original receipt time so repeated control ticks cannot refresh an old command.
                    controller.command(vx, vy, mixed, self._command_at)
                except (ValueError, RuntimeError) as exc:
                    self.get_logger().warning(str(exc))
            output = controller.output(now)
            try:
                if config.hardware_enabled:
                    transport.poll()
                if output != ZERO:
                    if not self._zero_repeats:
                        transport.write(output)
                        self._last_output = output
                elif self._last_output != ZERO:
                    transport.write(ZERO)
                    self._last_output = ZERO
                    self._zero_repeats = 3
                    self._zero_timer.reset()
            except Exception as exc:
                self._transport_fault(exc)

        # Stop the wheels and release transport resources before node teardown.
        def destroy_node(self) -> bool:
            controller.emergency_stop()
            try:
                transport.close()
            finally:
                return super().destroy_node()

    rclpy.init()
    node = None
    try:
        node = MotorBridge()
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
        else:
            transport.close()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
