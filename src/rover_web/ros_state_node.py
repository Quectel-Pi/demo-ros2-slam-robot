# Own the ROS execution threads and expose their state to the Web runtime.
"""ROS 2 sensor state and opt-in navigation for the Web adapter."""

from __future__ import annotations

from collections import deque
from contextlib import contextmanager
import json
import math
import os
from pathlib import Path
from threading import Thread
import time

from frontier_exploration import CorridorBounds, OccupancyGrid

from .camera import CameraFrameStore
from .ros_adapter import RosStateAdapter


# Convert ROS sensor messages to the Web adapter's data types.
class RosStateBridge:
    # Bind the shared state adapter to the sensor conversion callbacks.
    def __init__(self, adapter: RosStateAdapter) -> None:
        self.adapter = adapter

    # Convert occupancy data and origin metadata into the planner grid.
    def on_map(self, message) -> None:
        if message.header.frame_id != "map":
            raise ValueError("OccupancyGrid must use the map frame")
        origin = message.info.origin
        rotation = origin.orientation
        yaw = math.atan2(2 * (rotation.w * rotation.z + rotation.x * rotation.y),
                         1 - 2 * (rotation.y * rotation.y + rotation.z * rotation.z))
        self.adapter.update_map(OccupancyGrid(
            message.info.width, message.info.height, message.info.resolution,
            origin.position.x, origin.position.y, tuple(message.data), yaw,
        ))

    # Extract planar position and yaw from a vehicle transform.
    def on_transform(self, transform) -> None:
        translation = transform.transform.translation
        rotation = transform.transform.rotation
        yaw = math.atan2(2 * (rotation.w * rotation.z + rotation.x * rotation.y),
                         1 - 2 * (rotation.y * rotation.y + rotation.z * rotation.z))
        self.adapter.update_pose(translation.x, translation.y, yaw)

    # Convert laser measurements into points for the display.
    def on_scan(self, message, transform) -> list[dict[str, float]]:
        points = self.scan_points(message, transform)
        self.adapter.update_scan(points)
        return points

    # Filter unusable ranges and project polar readings onto the scan plane.
    @staticmethod
    def scan_points(message, transform) -> list[dict[str, float]]:
        translation = transform.transform.translation
        rotation = transform.transform.rotation
        yaw = math.atan2(2 * (rotation.w * rotation.z + rotation.x * rotation.y),
                         1 - 2 * (rotation.y * rotation.y + rotation.z * rotation.z))
        cosine, sine = math.cos(yaw), math.sin(yaw)
        step = max(1, math.ceil(len(message.ranges) / 360))
        points = []
        for index in range(0, len(message.ranges), step):
            distance = message.ranges[index]
            if not math.isfinite(distance) or not message.range_min <= distance <= message.range_max:
                continue
            angle = message.angle_min + index * message.angle_increment
            laser_x, laser_y = distance * math.cos(angle), distance * math.sin(angle)
            points.append({
                "x": round(translation.x + cosine * laser_x - sine * laser_y, 3),
                "y": round(translation.y + sine * laser_x + cosine * laser_y, 3),
            })
        return points

    # Update the laser odometry display from the incoming pose.
    def on_laser_odometry(self, message) -> None:
        pose = message.pose.pose
        rotation = pose.orientation
        yaw = math.atan2(2 * (rotation.w * rotation.z + rotation.x * rotation.y),
                         1 - 2 * (rotation.y * rotation.y + rotation.z * rotation.z))
        self.adapter.update_laser_pose(pose.position.x, pose.position.y, yaw)

    # Convert battery measurements and their validity into operator state.
    def on_battery(self, message, now_ns: int) -> None:
        stamp = message.header.stamp
        stamp_ns = stamp.sec * 10**9 + stamp.nanosec
        if stamp_ns <= 0:
            self.adapter.clear_battery()
            if stamp_ns < 0 or not math.isnan(message.voltage):
                raise ValueError("Battery sample timestamp is missing or invalid")
            return
        age = (now_ns - stamp_ns) / 1e9
        if math.isnan(message.voltage):
            self.adapter.invalidate_battery(age)
        else:
            self.adapter.update_battery_voltage(message.voltage, age)


# Create the requested ROS nodes, run their executors and clean up on exit.
@contextmanager
def ros_runtime(navigation_enabled=False, exploration_enabled=True, test_enabled=False, *,
                operation=None, maps_path=None, hardware=False, trace=None, camera_preview=None):
    import rclpy
    from nav_msgs.msg import OccupancyGrid as OccupancyGridMsg, Odometry
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import BatteryState, CompressedImage, LaserScan
    from std_msgs.msg import String
    from tf2_ros import Buffer, TransformException, TransformListener

    from .api import create_app

    adapter = RosStateAdapter()
    bridge = RosStateBridge(adapter)
    camera_frames = camera_preview.frames if camera_preview is not None else CameraFrameStore()
    managed = operation is not None
    standby = managed and operation == "standby"
    stamped_guard = (not standby if managed else os.environ.get("ROVER_STAMPED_OPERATOR_GUARD") == "true")
    loaded_map = operation if isinstance(operation, Path) else os.environ.get("ROVER_OPERATOR_MAP_YAML")
    manual_only = (not managed and os.environ.get("ROVER_OPERATOR") == "true"
                   and os.environ.get("ROVER_OPERATOR_MANUAL_ONLY") == "true")
    short_navigation = (not managed and os.environ.get("ROVER_OPERATOR") == "true"
                        and os.environ.get("ROVER_OPERATOR_SHORT_NAVIGATION") == "true")
    navigation_only = (standby or isinstance(operation, Path) if managed else
                       os.environ.get("ROVER_OPERATOR") == "true"
                       and os.environ.get("ROVER_OPERATOR_NAVIGATION_ONLY") == "true")
    hold_resume_test = not managed and os.environ.get("ROVER_OPERATOR_NAV_HOLD_RESUME") == "true"
    operator = None
    operator_maps = None
    slam_mapping = None

    # Collect transform timing alongside the transforms used for control.
    class ControlTransformListener(TransformListener):
        # Attach transform reception to its dedicated node.
        def __init__(self, buffer, node) -> None:
            self.links = {}
            # Live TF can skip lost samples. Static transforms retain the latched listener QoS.
            qos = QoSProfile(depth=10, durability=DurabilityPolicy.VOLATILE)
            if managed:
                qos.reliability = ReliabilityPolicy.BEST_EFFORT
            super().__init__(buffer, node, qos=qos)

        # Record incoming link timestamps as the transform buffer is updated.
        def callback(self, message) -> None:
            received = time.time_ns()
            super().callback(message)
            for transform in message.transforms:
                link = (transform.header.frame_id, transform.child_frame_id)
                if link in (("map", "odom"), ("odom", "base_link")):
                    stamp = Time.from_msg(transform.header.stamp).nanoseconds
                    if stamp >= self.links.get(link, (0, 0))[0]:
                        self.links[link] = stamp, received

    # Coordinate sensor callbacks, map display and operator pose updates.
    class RosStateNode(Node):
        # Create the subscriptions and timers needed by this runtime mode.
        def __init__(self, tf_node, sensor_node, control_node) -> None:
            super().__init__("rover_web_standby" if standby else "rover_web_state")
            self.odom_at = -math.inf
            self._scan_display_at = -math.inf
            self._scan_sample = self._displayed_scan = None
            self._match_scans = deque(maxlen=6)
            self._last_match_scan = 0
            self._pose_warning_at = -math.inf
            self.trace = None
            self.create_subscription(BatteryState, "/battery_state", self.on_battery,
                                     qos_profile_sensor_data)
            if (standby and camera_preview is not None) or (not standby and camera_preview is None):
                self.create_subscription(CompressedImage, "/camera/image_raw/compressed",
                                         self.on_camera, qos_profile_sensor_data)
            if standby:
                return
            map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(OccupancyGridMsg, "/map", self.on_map, map_qos)
            latest_sensor = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
            if sensor_node is None:
                sensor_node = self
            sensor_node.create_subscription(LaserScan, "/scan", self.on_scan, latest_sensor)
            sensor_node.create_subscription(Odometry, "/odom_rf2o", self.on_laser_odom, latest_sensor)
            if managed:
                self.create_timer(0.15, self.update_scan_display)
                sensor_node.create_subscription(Odometry, "/odometry/filtered", self.on_odom, latest_sensor)
            motion_node = self if control_node is None else control_node
            motion_node.create_subscription(String, "/forward_stop_guard/status", self.on_guard, 10)
            self.tf_buffer = Buffer()
            self.tf_listener = ControlTransformListener(self.tf_buffer, tf_node)
            self.pose_timer = tf_node.create_timer(0.2, self.update_pose)

        # Trace incoming odometry and refresh readiness only for a recent measurement.
        def on_odom(self, message) -> None:
            if self.trace is not None:
                self.trace.offer("odometry", message)
            stamp = Time.from_msg(message.header.stamp).nanoseconds
            if stamp > 0 and 0 <= (self.get_clock().now().nanoseconds - stamp) / 1e9 < 0.5:
                self.odom_at = time.monotonic()

        # Pass laser odometry to the display adapter.
        def on_laser_odom(self, message) -> None:
            if self.trace is not None:
                self.trace.offer("rf2o", message)
            bridge.on_laser_odometry(message)

        # Distribute the new map to state tracking and any pending SLAM restore.
        def on_map(self, message: OccupancyGridMsg) -> None:
            try:
                bridge.on_map(message)
                if slam_mapping is not None:
                    grid, _, _ = adapter.planning_state()
                    slam_mapping.on_map(grid, Time.from_msg(message.header.stamp).nanoseconds)
            except ValueError as exc:
                self.get_logger().warning(f"Map rejected: {exc}")

        # Forward compressed camera images to the shared preview store.
        def on_camera(self, message: CompressedImage) -> None:
            if "jpeg" in message.format.lower():
                camera_frames.update(message.data)

        # Route battery telemetry through the sensor adapter.
        def on_battery(self, message: BatteryState) -> None:
            try:
                bridge.on_battery(message, self.get_clock().now().nanoseconds)
            except ValueError as exc:
                self.get_logger().warning(f"Battery report rejected: {exc}",
                                          throttle_duration_sec=5.0)

        # Update obstacle status and the controller's view of the guard.
        def on_guard(self, message: String) -> None:
            if self.trace is not None:
                self.trace.offer("guard", message)
            try:
                payload = json.loads(message.data)
            except (TypeError, ValueError):
                return
            if isinstance(payload, dict):
                if stamped_guard and operator is not None:
                    state, stamp = payload.get("state"), payload.get("stamp_ns")
                    if state in ("CLEAR", "HOLD", "DETOUR") and isinstance(stamp, int):
                        operator.control.mark_guard(state, stamp)
                adapter.update_guard(payload)

        # Check scan timing and prepare the data needed by control and display.
        def on_scan(self, message: LaserScan) -> None:
            if self.trace is not None:
                self.trace.offer("scan", message)
            stamp = Time.from_msg(message.header.stamp).nanoseconds
            if operator is not None:
                age = (self.get_clock().now().nanoseconds - stamp) / 1e9
                if not (stamp > 0 and 0 <= age < 0.5 and math.isfinite(message.angle_increment)
                        and message.angle_increment != 0 and 0 <= message.range_min < message.range_max
                        and any(message.range_min <= value <= message.range_max or value == math.inf
                                for value in message.ranges)):
                    return
            try:
                transform = self.tf_buffer.lookup_transform("base_link", message.header.frame_id,
                                                            Time())
            except TransformException:
                return
            if operator is not None:
                operator.control.mark_scan()
                if managed:
                    self._scan_sample = message, transform, stamp, time.monotonic()
                    if operator.known_map:
                        self._match_scans.append(self._scan_sample)
                    return
                now = time.monotonic()
                # WebSocket snapshots don't need every lidar scan rendered as points.
                if now - self._scan_display_at < 0.15:
                    return
                self._scan_display_at = now
            self.render_scan(message, transform, stamp)

        # Refresh the visible scan from buffered sensor data.
        def update_scan_display(self) -> None:
            sample = self._scan_sample
            if sample is not None and sample is not self._displayed_scan:
                self._displayed_scan = sample
                bridge.on_scan(sample[0], sample[1])
            if operator is not None and operator.known_map and sample is not None:
                self.match_buffered_scan(sample[2])

        # Pair a buffered scan with an available transform for alignment checks.
        def match_buffered_scan(self, latest_stamp) -> None:
            now = self.get_clock().now().nanoseconds
            for message, transform, stamp, received_at in reversed(self._match_scans.copy()):
                if stamp <= self._last_match_scan or not 0 <= now - stamp < 500_000_000:
                    break
                try:
                    map_transform = self.tf_buffer.lookup_transform(
                        "map", "base_link", Time.from_msg(message.header.stamp)).transform
                except TransformException:
                    continue
                self._last_match_scan = stamp
                operator.on_map_scan(stamp, bridge.scan_points(message, transform), map_transform,
                                     received_at=received_at)
                return
            if self.trace is not None and latest_stamp > self._last_match_scan:
                self.trace.offer("saved_map_match", {"scan_stamp_ns": latest_stamp, "result": "waiting_for_scan_tf"})

        # Project laser points into the display frame at the chosen timestamp.
        def render_scan(self, message, transform, stamp) -> None:
            points = bridge.on_scan(message, transform)
            if (operator is not None and operator.known_map
                    and 0 <= (self.get_clock().now().nanoseconds - stamp) / 1e9 < 0.5):
                try:
                    map_transform = self.tf_buffer.lookup_transform(
                        "map", "base_link", Time.from_msg(message.header.stamp)).transform
                except TransformException:
                    map_transform = None
                operator.on_map_scan(stamp, points, map_transform)

        # Look up the vehicle in the map and reject missing or stale transforms.
        def update_pose(self) -> None:
            try:
                transform = self.tf_buffer.lookup_transform("map", "base_link", Time())
            except TransformException as exc:
                if operator is not None:
                    self.report_pose_loss(f"Robot pose transform unavailable: {exc}")
                else:
                    adapter.clear_pose()
                self.trace_pose_lookup(None, self.get_clock().now().nanoseconds)
                return
            stamp = Time.from_msg(transform.header.stamp).nanoseconds
            checked = self.get_clock().now().nanoseconds
            if operator is not None:
                # Measure the age of the transform itself. Reading it again cannot make it newer.
                age = (checked - stamp) / 1e9
                if not (stamp > 0 and 0 <= age < 0.5):
                    self.report_pose_loss(f"Robot pose outside freshness window: tf_age={age:.3f}s")
                    self.trace_pose_lookup(stamp, checked)
                    return
            bridge.on_transform(transform)
            if operator is not None:
                operator.control.mark_pose(True, stamp)
            self.trace_pose_lookup(stamp, checked)

        # Record transform source and receipt times for localization diagnostics.
        def trace_pose_lookup(self, stamp, checked) -> None:
            if self.trace is not None:
                links = {f"{parent}->{child}": {"source_ns": source, "received_ns": received}
                         for (parent, child), (source, received) in self.tf_listener.links.items()}
                self.trace.offer("pose_lookup", {"source_ns": stamp, "checked_ros_ns": checked, "links": links})

        # Invalidate the pose and preserve the reason for control decisions.
        def report_pose_loss(self, reason: str) -> None:
            operator.control.mark_pose(False, issue=reason)
            adapter.clear_pose()
            now = time.monotonic()
            if now - self._pose_warning_at < 5.0:
                return
            self._pose_warning_at = now
            ros_now = self.get_clock().now().nanoseconds
            components = []
            for target, source in (("map", "odom"), ("odom", "base_link")):
                try:
                    transform = self.tf_buffer.lookup_transform(target, source, Time())
                    stamp = Time.from_msg(transform.header.stamp).nanoseconds
                    age = f"{(ros_now - stamp) / 1e9:.3f}s" if stamp else "unstamped"
                except TransformException:
                    age = "unavailable"
                components.append(f"{target}→{source}={age}")
            self.get_logger().warning(f"{reason} ({', '.join(components)})")

    if not managed:
        rclpy.init()
    tf_node = None if standby else Node("rover_web_tf")
    control_node = Node("rover_web_control") if managed and not standby else None
    sensor_node = Node("rover_web_sensors") if managed and not standby else None
    node = RosStateNode(tf_node, sensor_node, control_node)
    if operation == "mapping" or (not managed and os.environ.get("ROVER_OPERATOR_SLAM") == "true"):
        from .slam_mapping import SlamMapping
        slam_mapping = SlamMapping(node)
    navigation = None
    exploration = None
    gate = None
    test_controller = None
    if test_enabled:
        from .ros_test import RosTestController
        test_controller = RosTestController(node)
    if navigation_enabled:
        from .ros_navigation import RosNavigationBridge
        can_explore = exploration_enabled and not (manual_only or short_navigation or navigation_only)
        precheck_corridor = "" if managed else os.environ.get("ROVER_CORRIDOR_PRECHECK", "")
        trial_corridor = "" if managed else os.environ.get("ROVER_CORRIDOR_TRIAL", "")
        corridor_arg = (precheck_corridor or trial_corridor or
                        ("" if managed else os.environ.get("ROVER_OFFLINE_CORRIDOR", "")))
        standard_exploration = can_explore and not corridor_arg
        navigation = RosNavigationBridge(node, adapter, plan_paths=standard_exploration)
        if can_explore:
            from .ros_exploration import RosExplorationBridge, STOP_DWELL_S
            corridor_return = os.environ.get("ROVER_CORRIDOR_RETURN", "true") == "true"
            corridor = CorridorBounds.from_argument(corridor_arg) if corridor_arg else None
            release_policy = None
            if corridor is not None:
                from rover_control.corridor_gate import CorridorGate
                from rover_control.corridor_release import CorridorRelease
                release_policy = CorridorRelease()
                gate = CorridorGate(
                    corridor, release_policy,
                    goal_accepted=lambda: adapter.planning_state()[2]["status"] in ("accepted", "executing"),
                    min_stationary_s=STOP_DWELL_S if precheck_corridor else 0.0,
                    live_trial=bool(trial_corridor), keepout_filter=True)
            exploration = RosExplorationBridge(adapter, navigation, corridor=corridor,
                                               release_policy=release_policy,
                                               precheck_only=bool(precheck_corridor),
                                               live_trial=bool(trial_corridor),
                                               cancellation_logger=node.get_logger().warning,
                                               path_length=navigation.path_length if standard_exploration else None,
                                               frontier_tree=str(Path(__file__).resolve().parents[2] /
                                                                 "config/navigate_to_frontier.xml")
                                               if standard_exploration and operation == "mapping" else None,
                                               selection_ready=(lambda: operator is None or
                                                                operator.control.exploration_selection_ready())
                                               if standard_exploration else None,
                                               stationary_since=gate.stationary_since if gate else None,
                                               opening_observer=gate.opening_observer if gate else None,
                                               save_graph=slam_mapping.save_graph if slam_mapping else None,
                                               map_directory=Path(os.environ.get(
                                                   "ROVER_CORRIDOR_MAP_DIR", "/tmp/rover_corridor_maps"))
                                               if gate and not precheck_corridor and corridor_return else None)
            node.create_timer(0.1 if gate else 0.5, exploration.tick)
    if managed or (navigation_enabled and os.environ.get("ROVER_OPERATOR") == "true"):
        from .operator_maps import OperatorMaps
        from .ros_operator import RosOperator
        operator = RosOperator(
            node, adapter, navigation, exploration,
            hardware=hardware if managed else os.environ.get("ROVER_OPERATOR_HARDWARE") == "true",
            known_map=isinstance(operation, Path) if managed else os.environ.get("ROVER_OPERATOR_KNOWN_MAP") == "true",
            guarded=gate is not None,
            loaded_map=Path(loaded_map).resolve() if loaded_map else None,
            slam_mapping=slam_mapping,
            standby=standby,
            stamped_guard=stamped_guard,
            control_node=control_node,
        )
        operator_maps = OperatorMaps(maps_path or Path(os.environ.get(
            "ROVER_MAP_DIR", str(Path.home() / ".local/share/rover/maps"))))
    battery_reader = None
    battery_config = os.environ.get("ROVER_BATTERY_MONITOR_CONFIG")
    if not managed and battery_config and operator is not None and not operator.control.hardware:
        from rover_control.battery_node import BatteryPublisher
        from rover_control.control import DriveConfig
        from rover_control.transport import SerialTelemetryReader

        try:
            battery_reader = SerialTelemetryReader(DriveConfig.load(battery_config))
        except OSError as error:
            node.get_logger().warning(f"Receive-only battery monitor unavailable: {error}")
        else:
            BatteryPublisher(node, battery_reader.battery)
            node.create_timer(0.05, battery_reader.poll)
            node.get_logger().info("Receive-only battery telemetry enabled")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    if gate is not None:
        executor.add_node(gate)
    if trace is not None:
        from .operation_trace import record_operation
        node.trace = record_operation(node, trace, control_node=control_node)
    tf_executor = tf_thread = None
    if tf_node is not None:
        # Process transforms separately so large map callbacks cannot delay them.
        tf_executor = SingleThreadedExecutor()
        tf_executor.add_node(tf_node)
        tf_thread = Thread(target=tf_executor.spin, name="rover-web-tf", daemon=True)
        tf_thread.start()
    sensor_executor = sensor_thread = None
    if sensor_node is not None:
        sensor_executor = SingleThreadedExecutor()
        sensor_executor.add_node(sensor_node)
        sensor_thread = Thread(target=sensor_executor.spin, name="rover-web-sensors", daemon=True)
        sensor_thread.start()
    control_executor = control_thread = None
    if control_node is not None:
        control_executor = SingleThreadedExecutor()
        control_executor.add_node(control_node)
        control_thread = Thread(target=control_executor.spin, name="rover-web-control", daemon=True)
        control_thread.start()
    failure_bag = bag_node = bag_executor = bag_thread = None
    if trace is not None and navigation is not None:
        from .navigation_bag import NavigationBagRecorder
        bag_node = Node("rover_navigation_recorder")
        try:
            failure_bag = NavigationBagRecorder(bag_node, trace[1].parent)
        except ImportError as exc:
            node.get_logger().error(f"Navigation recording unavailable: {exc}")
            bag_node.destroy_node()
        else:
            adapter.failure_recorder = failure_bag.trigger
            bag_executor = SingleThreadedExecutor()
            bag_executor.add_node(bag_node)
            bag_thread = Thread(target=bag_executor.spin, name="rover-bag-receiver", daemon=True)
            bag_thread.start()
    ros_thread = Thread(target=executor.spin, daemon=True)
    ros_thread.start()

    # Check the runtime threads required for continued operation.
    def alive() -> bool:
        return (ros_thread.is_alive() and (tf_thread is None or tf_thread.is_alive()) and
                (sensor_thread is None or sensor_thread.is_alive()) and
                (control_thread is None or control_thread.is_alive()))

    # Require live threads, recent odometry, lidar and the motor bridge before startup completes.
    def ready() -> bool:
        now = time.monotonic()
        return (alive() and now - node.odom_at < 0.5
                and operator.control.snapshot()["lidar_ready"] and operator.control.motor_available())

    try:
        app = create_app(ros_adapter=adapter, navigation=None if manual_only else navigation,
                         exploration=exploration, camera_frames=camera_frames,
                         camera_watch=camera_preview.watch if camera_preview is not None else None,
                         test_controller=test_controller, operator=operator, operator_maps=operator_maps,
                         slam_mapping=slam_mapping, short_navigation=short_navigation,
                         navigation_only=navigation_only, navigation_limit_m=1.10 if hold_resume_test else .70,
                         forward_test_goal_m=1.0 if hold_resume_test and short_navigation else None,
                         trace=node.trace)
        if managed and not standby:
            app.state.stop_pose_updates = node.pose_timer.cancel
        yield app, ready, alive
    finally:
        if operator is not None:
            operator.control.latch()
        if control_executor is not None:
            control_executor.shutdown()
            control_thread.join()
            control_node.destroy_node()
        executor.shutdown()
        ros_thread.join()
        if sensor_executor is not None:
            sensor_executor.shutdown()
            sensor_thread.join()
            sensor_node.destroy_node()
        if tf_executor is not None:
            tf_executor.shutdown()
            tf_thread.join()
            tf_node.destroy_node()
        if node.trace is not None:
            node.trace.close()
        if failure_bag is not None:
            bag_executor.shutdown()
            bag_thread.join()
            failure_bag.close()
            bag_node.destroy_node()
        if battery_reader is not None:
            battery_reader.close()
        if exploration is not None:
            exploration.close()
        if navigation is not None:
            navigation.close()
        if gate is not None:
            gate.destroy_node()
        node.destroy_node()
        if not managed:
            rclpy.try_shutdown()


# Run the standalone ROS Web adapter with the selected features.
def main(navigation_enabled: bool = False, exploration_enabled: bool = True,
         test_enabled: bool = False) -> None:
    import uvicorn

    with ros_runtime(navigation_enabled, exploration_enabled, test_enabled) as (app, _, _):
        uvicorn.run(app, host=os.environ.get("ROVER_WEB_HOST", "127.0.0.1"),
                    port=int(os.environ.get("ROVER_WEB_PORT", "8766")), access_log=False)


# Enable navigation for the standalone entry point.
def navigation_main() -> None:
    enabled = os.environ.get("ROVER_ENABLE_EXPLORATION", "true")
    if enabled not in ("true", "false"):
        raise ValueError("ROVER_ENABLE_EXPLORATION must be true or false")
    main(navigation_enabled=True, exploration_enabled=enabled == "true")


# Start the separate phone test interface.
def test_main() -> None:
    main(navigation_enabled=False, exploration_enabled=False, test_enabled=True)


if __name__ == "__main__":
    main()
