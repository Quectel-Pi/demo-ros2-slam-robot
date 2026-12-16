# Check the path ahead before forwarding the navigation controller's velocity.
"""Hold, resume, or attempt a detour when a person enters the forward zone."""

from __future__ import annotations

import argparse
from itertools import chain
import json
import math
from pathlib import Path

from frontier_exploration import OccupancyGrid
from frontier_exploration.frontier import NEIGHBORS_4

DEFAULTS = {
    "scan_topic": "/scan",
    "base_frame": "base_link",
    "command_topic": "/cmd_vel",
    "safe_command_topic": "/cmd_vel_safe",
    "status_topic": "/forward_stop_guard/status",
    "odom_topic": "/odometry/filtered",
    "nav_command_topic": "/cmd_vel_nav",
    "forward_half_angle_deg": 25.0,
    "max_distance_m": 0.6,
    "min_points": 3,
    "clear_hold_s": 1.0,
    "hold_timeout_s": 30.0,
    "detour_enabled": True,
    "detour_requires_nav_commands": True,
    "detour_attempt_s": 5.0,
    "detour_progress_m": 0.05,
    "command_timeout_s": 0.5,
}


# Reject inconsistent range, timing and obstacle settings.
def validate_config(config: dict) -> None:
    for name in ("forward_half_angle_deg", "max_distance_m", "hold_timeout_s",
                 "detour_attempt_s", "detour_progress_m", "command_timeout_s"):
        value = config.get(name)
        if not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
            raise ValueError(f"{name} must be finite and positive")
    if not 0 < config["forward_half_angle_deg"] < 90:
        raise ValueError("forward_half_angle_deg must be within 0..90")
    if not isinstance(config.get("min_points"), int) or config["min_points"] < 1:
        raise ValueError("min_points must be a positive integer")
    if not isinstance(config.get("clear_hold_s"), (int, float)) or config["clear_hold_s"] < 0:
        raise ValueError("clear_hold_s must be nonnegative")
    for name in ("detour_enabled", "detour_requires_nav_commands"):
        if not isinstance(config.get(name), bool):
            raise ValueError(f"{name} must be a boolean")
    for name in ("scan_topic", "base_frame", "command_topic", "safe_command_topic",
                 "status_topic", "odom_topic", "nav_command_topic"):
        if not isinstance(config.get(name), str) or not config[name]:
            raise ValueError(f"{name} must be a nonempty string")


# Yield scan returns inside the forward sector and distance limit.
def forward_obstacle_points(points, half_angle_rad: float, max_distance_m: float):
    return ((x, y) for x, y in points if x > 0 and math.hypot(x, y) <= max_distance_m
            and abs(math.atan2(y, x)) <= half_angle_rad)


# Count the returns that qualify as forward obstacles.
def forward_obstacle_count(points, half_angle_rad: float, max_distance_m: float) -> int:
    return sum(1 for _ in forward_obstacle_points(points, half_angle_rad, max_distance_m))


# Find the closest qualifying return when one exists.
def nearest_forward_distance(points, half_angle_rad: float,
                             max_distance_m: float) -> float | None:
    return min((math.hypot(x, y) for x, y in forward_obstacle_points(
        points, half_angle_rad, max_distance_m)), default=None)


# Sample the proposed detour and check rover clearance against nearby returns.
def detour_clear(path, scan_points, command, lookahead_m: float, radius_m: float,
                 *, require_full_lookahead: bool = True) -> bool:
    path = iter(path)
    first, second = next(path, None), next(path, None)
    if first is None or second is None or not math.dist((0.0, 0.0), first) <= 0.25:
        return False
    step_m = 0.05
    clearance = radius_m + step_m / 2
    checked_m = 0.0
    start = (0.0, 0.0)
    samples = [start]
    for end in chain((first, second), path):
        distance = math.dist(start, end)
        if not math.isfinite(distance):
            return False
        if distance == 0:
            continue
        length = min(lookahead_m - checked_m, distance)
        steps = math.ceil(length / step_m)
        for index in range(1, steps + 1):
            fraction = length * index / (distance * steps)
            samples.append(tuple(a + (b - a) * fraction for a, b in zip(start, end)))
        checked_m += length
        if checked_m >= lookahead_m:
            break
        start = end
    if checked_m == 0 or (require_full_lookahead and checked_m < lookahead_m):
        return False
    vx, vy, yaw = command
    # Cover motion while the guard can still be processing the previous velocity.
    command_steps = max(1, math.ceil((math.hypot(vx, vy) + radius_m * abs(yaw)) / step_m))
    for index in range(1, command_steps + 1):
        dt = index / command_steps
        heading = yaw * dt
        if abs(yaw) < 1e-6:
            samples.append((vx * dt, vy * dt))
        else:
            samples.append(((vx * math.sin(heading) + vy * (math.cos(heading) - 1)) / yaw,
                            (vy * math.sin(heading) + vx * (1 - math.cos(heading))) / yaw))
    limit = max(lookahead_m, math.hypot(vx, vy)) + clearance
    nearby = [point for point in scan_points if math.hypot(*point) <= limit]
    return all(math.dist(point, center) > clearance for center in samples for point in nearby)


# Count observations unexplained by obstacles in the stored grid.
def count_unmapped_obstacles(grid: OccupancyGrid, points) -> int:
    unmatched = 0
    for point in points:
        cell = grid.to_cell(point)
        if not grid.contains(cell):
            unmatched += 1
            continue
        if grid.value(cell) >= 65:
            continue
        if grid.resolution > 0.051 or not any(grid.value(neighbor) >= 65
                                             for neighbor in grid.neighbors(cell, NEIGHBORS_4)):
            unmatched += 1
    return unmatched


# Build a reusable planar point conversion from a ROS transform.
def planar_transform(transform):
    translation = transform.translation
    q = transform.rotation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    cosine, sine = math.cos(yaw), math.sin(yaw)
    return lambda x, y: (translation.x + cosine * x - sine * y,
                         translation.y + sine * x + cosine * y)


# Manage transitions between normal travel, waiting and detouring.
class ForwardHoldPolicy:
    """Pure HOLD/RESUME/DETOUR state machine without ROS dependencies."""

    # Store clearance timing and detour progress requirements.
    def __init__(self, *, clear_hold_s: float, hold_timeout_s: float,
                 detour_enabled: bool, detour_attempt_s: float,
                 detour_progress_m: float, detour_requires_nav_commands: bool = True) -> None:
        self.clear_hold_s = clear_hold_s
        self.hold_timeout_s = hold_timeout_s
        self.detour_enabled = detour_enabled
        self.detour_attempt_s = detour_attempt_s
        self.detour_progress_m = detour_progress_m
        self.detour_requires_nav_commands = detour_requires_nav_commands
        self.state = "CLEAR"
        self.last_event = ""
        self.detour_attempts = 0
        self.detour_blocked = False
        self._hold_started_at = None
        self._clear_since = None
        self._detour_started_at = None
        self._detour_anchor = None

    # Measure how long this obstacle hold has lasted.
    def hold_elapsed_s(self, now_s: float) -> float:
        if self.state != "HOLD" or self._hold_started_at is None:
            return 0.0
        return max(0.0, now_s - self._hold_started_at)

    # Advance the policy from obstacle evidence, route clearance and measured travel.
    def tick(self, now_s: float, obstacle_present: bool, pose=None,
             nav_active: bool = False, route_clear: bool = True) -> str:
        self.last_event = ""
        if obstacle_present:
            self._clear_since = None
        elif self._clear_since is None:
            self._clear_since = now_s

        if self.state == "CLEAR":
            if obstacle_present:
                self._enter_hold(now_s, "obstacle_entered")
        elif self.state == "HOLD":
            if self._cleared(now_s):
                self._enter_clear("resume")
            elif (obstacle_present and not self.detour_blocked and self.detour_enabled
                  and now_s - self._hold_started_at >= self.hold_timeout_s
                  and route_clear and (nav_active or not self.detour_requires_nav_commands)):
                self._enter_detour(now_s, pose)
        elif self.state == "DETOUR":
            if self._cleared(now_s):
                self._enter_clear("detour_clear")
            elif not route_clear:
                self._enter_hold(self._hold_started_at, "detour_route_lost")
            elif now_s - self._detour_started_at >= self.detour_attempt_s:
                progress = self._progress(pose)
                if progress is not None and progress >= self.detour_progress_m:
                    self._detour_started_at = now_s
                    self._detour_anchor = pose
                else:
                    self.detour_blocked = True
                    self._enter_hold(now_s, "detour_failed")
        return self.state

    # Require a sustained clear interval before resuming.
    def _cleared(self, now_s: float) -> bool:
        return (self._clear_since is not None
                and now_s - self._clear_since >= self.clear_hold_s)

    # Measure displacement from the start of the detour.
    def _progress(self, pose) -> float | None:
        if pose is None or self._detour_anchor is None:
            return None
        return math.hypot(pose[0] - self._detour_anchor[0],
                          pose[1] - self._detour_anchor[1])

    # Begin waiting and remember the event that blocked travel.
    def _enter_hold(self, now_s: float, event: str) -> None:
        self.state = "HOLD"
        self.last_event = event
        self._hold_started_at = now_s
        self._detour_started_at = None
        self._detour_anchor = None

    # Return to normal travel and clear obsolete detour state.
    def _enter_clear(self, event: str) -> None:
        self.state = "CLEAR"
        self.last_event = event
        self._hold_started_at = None
        self._clear_since = None
        self._detour_started_at = None
        self._detour_anchor = None
        self.detour_blocked = False
        self.detour_attempts = 0

    # Record the current position as the reference for detour progress.
    def _enter_detour(self, now_s: float, pose) -> None:
        self.state = "DETOUR"
        self.last_event = "detour_started"
        self.detour_attempts += 1
        self._detour_started_at = now_s
        self._detour_anchor = pose


# Construct the ROS adapter with the requested freshness and timestamp options.
def create_node(config, *, require_fresh_scan=False, detour_radius=None, stamped_output=False):
    import rclpy
    from geometry_msgs.msg import Twist, TwistStamped
    from nav_msgs.msg import OccupancyGrid as OccupancyGridMsg, Odometry, Path as NavPath
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    from tf2_ros import Buffer, TransformException, TransformListener

    # Connect the hold policy to scan, map, route and velocity messages.
    class ForwardStopGuard(Node):
        # Initialize input caches, publishers and the periodic guard check.
        def __init__(self) -> None:
            super().__init__("forward_stop_guard")
            self.config = config
            self.half_angle = math.radians(config["forward_half_angle_deg"])
            self.buffer = Buffer()
            self.listener = TransformListener(self.buffer, self)
            self.policy = ForwardHoldPolicy(
                clear_hold_s=config["clear_hold_s"],
                hold_timeout_s=config["hold_timeout_s"],
                detour_enabled=config["detour_enabled"],
                detour_attempt_s=config["detour_attempt_s"],
                detour_progress_m=config["detour_progress_m"],
                detour_requires_nav_commands=config["detour_requires_nav_commands"],
            )
            self.publisher = self.create_publisher(
                TwistStamped if stamped_output else Twist, config["safe_command_topic"], 1 if stamped_output else 10)
            self.status_publisher = self.create_publisher(String, config["status_topic"], 10)
            self.create_subscription(LaserScan, config["scan_topic"], self.on_scan,
                                     qos_profile_sensor_data)
            self.create_subscription(Twist, config["command_topic"], self.on_command, 10)
            self.create_subscription(Twist, config["nav_command_topic"],
                                     self.on_nav_command, 10)
            self.create_subscription(Odometry, config["odom_topic"], self.on_odom, 10)
            self.create_timer(0.05, self.on_timer)
            self.obstacle_present = False
            self.points = 0
            self.scan_at = None
            self.nearest_forward_m = None
            self.pose = None
            self.command = None
            self.command_at = 0.0
            self.nav_command_at = 0.0
            self.scan_points = ()
            self.forward_points = ()
            self.scan_stamp = None
            self.grid = None
            self.unmatched_points = None
            self.hold_reason = None
            self.plan = self.plan_at = None
            if detour_radius is not None:
                self.create_subscription(NavPath, "/plan", self.on_plan, 1)
                self.create_subscription(OccupancyGridMsg, "/map", self.on_map,
                                         QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.last_state = self.policy.state
            self.status_divider = 0
            self.get_logger().info(
                f"Forward guard ready: {config['forward_half_angle_deg']} deg, "
                f"{config['max_distance_m']} m, min {config['min_points']} points, "
                f"hold {config['hold_timeout_s']} s, detour "
                f"{'enabled' if config['detour_enabled'] else 'disabled'}")

        # Measure nearby obstructions from the latest laser sweep.
        def on_scan(self, message: LaserScan) -> None:
            if not message.ranges:
                return
            try:
                transform = self.buffer.lookup_transform(
                    self.config["base_frame"], message.header.frame_id, Time())
            except TransformException:
                return
            to_base = planar_transform(transform.transform)
            points = []
            for index, distance in enumerate(message.ranges):
                if not math.isfinite(distance) or not message.range_min <= distance <= message.range_max:
                    continue
                angle = message.angle_min + index * message.angle_increment
                laser_x, laser_y = distance * math.cos(angle), distance * math.sin(angle)
                points.append(to_base(laser_x, laser_y))
            forward = tuple(forward_obstacle_points(points, self.half_angle, self.config["max_distance_m"]))
            self.points = len(forward)
            self.scan_points = points
            self.forward_points = forward
            self.nearest_forward_m = min((math.hypot(*point) for point in forward), default=None)
            self.obstacle_present = self.points >= self.config["min_points"]
            self.scan_stamp = Time.from_msg(message.header.stamp)
            self.scan_at = self.get_clock().now().nanoseconds / 1e9

        # Cache the current occupancy grid for route checks.
        def on_map(self, message: OccupancyGridMsg) -> None:
            if message.header.frame_id != "map":
                return
            origin = message.info.origin
            q = origin.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            try:
                self.grid = OccupancyGrid(message.info.width, message.info.height, message.info.resolution,
                                          origin.position.x, origin.position.y, message.data, yaw)
            except ValueError:
                self.grid = None

        # Remember the incoming velocity and when it arrived.
        def on_command(self, message: Twist) -> None:
            self.command = (message.linear.x, message.linear.y, message.angular.z)
            self.command_at = self.get_clock().now().nanoseconds / 1e9

        # Track whether Nav2 is still issuing commands.
        def on_nav_command(self, _message: Twist) -> None:
            self.nav_command_at = self.get_clock().now().nanoseconds / 1e9

        # Cache the planned path used to evaluate a possible detour.
        def on_plan(self, message: NavPath) -> None:
            self.plan = message
            self.plan_at = self.get_clock().now().nanoseconds / 1e9

        # Update the motion estimate used to measure detour progress.
        def on_odom(self, message: Odometry) -> None:
            position = message.pose.pose.position
            if math.isfinite(position.x) and math.isfinite(position.y):
                self.pose = (position.x, position.y)

        # Evaluate the policy and publish a guarded velocity on each control cycle.
        def on_timer(self) -> None:
            stamp = self.get_clock().now()
            now = stamp.nanoseconds / 1e9
            nav_active = (self.nav_command_at > 0
                          and now - self.nav_command_at <= self.config["command_timeout_s"])
            scan_ready = (self.scan_at is not None
                          and 0 <= now - self.scan_at <= self.config["command_timeout_s"])
            self.hold_reason = None
            self.unmatched_points = None
            if self.obstacle_present:
                if detour_radius is None or not nav_active:
                    self.hold_reason = "forward_zone"
                elif not scan_ready:
                    self.hold_reason = "scan_stale"
                else:
                    self.hold_reason = (self.forward_map_block(now)
                                        or self.route_block(now, require_full_lookahead=False))
            route_clear = True
            if detour_radius is not None and (self.policy.state == "DETOUR"
                    or self.policy.hold_elapsed_s(now) >= self.policy.hold_timeout_s):
                route_clear = scan_ready and nav_active and self.route_block(now) is None
            state = self.policy.tick(now, self.hold_reason is not None, self.pose,
                                     nav_active=nav_active, route_clear=route_clear)
            # Start at zero and forward motion only with a usable scan, a clear hold state and a recent command.
            output = Twist()
            if ((scan_ready or not require_fresh_scan) and state != "HOLD" and self.command is not None
                    and now - self.command_at <= self.config["command_timeout_s"]):
                output.linear.x, output.linear.y, output.angular.z = self.command
            if stamped_output:
                command = TwistStamped(twist=output)
                command.header.stamp = stamp.to_msg()
                self.publisher.publish(command)
            else:
                self.publisher.publish(output)
            changed = state != self.last_state
            self.status_divider = (self.status_divider + 1) % 4
            if changed or self.status_divider == 0:
                self.publish_status(now, state, nav_active, stamp_ns=stamp.nanoseconds)
            if changed:
                self.log_transition(self.last_state, state)
                self.last_state = state

        # Look for mapped obstacles ahead of the rover.
        def forward_map_block(self, now: float) -> str | None:
            if self.grid is None:
                return "map_unavailable"
            if (self.scan_stamp.nanoseconds == 0
                    or not 0 <= now - self.scan_stamp.nanoseconds / 1e9 <= self.config["command_timeout_s"]):
                return "scan_stale"
            try:
                transform = self.buffer.lookup_transform("map", self.config["base_frame"], self.scan_stamp)
            except TransformException:
                return "scan_transform_unavailable"
            to_map = planar_transform(transform.transform)
            self.unmatched_points = count_unmapped_obstacles(
                self.grid, (to_map(*point) for point in self.forward_points))
            minimum = self.config["min_points"]
            if self.unmatched_points >= minimum or self.points - self.unmatched_points < minimum:
                return "unmatched_scan_points"
            return None

        # Explain why the path ahead cannot be cleared for travel.
        def route_block(self, now: float, *, require_full_lookahead: bool = True) -> str | None:
            if (self.plan is None or not 0 <= now - self.plan_at <= 1.5
                    or not self.plan.header.frame_id):
                return "plan_unavailable"
            if (self.command is None
                    or not 0 <= now - self.command_at <= self.config["command_timeout_s"]
                    or not all(math.isfinite(value) for value in self.command)
                    or not any(abs(value) >= 0.001 for value in self.command)):
                return "motion_command_unavailable"
            try:
                transform = self.buffer.lookup_transform(
                    self.config["base_frame"], self.plan.header.frame_id, Time())
            except TransformException:
                return "plan_transform_unavailable"
            if not require_full_lookahead:
                transform_age = now - Time.from_msg(transform.header.stamp).nanoseconds / 1e9
                if not 0 <= transform_age <= self.config["command_timeout_s"]:
                    return "plan_transform_stale"
            to_base = planar_transform(transform.transform)
            path = (to_base(pose.pose.position.x, pose.pose.position.y) for pose in self.plan.poses)
            if not detour_clear(path, self.scan_points, self.command, self.config["max_distance_m"],
                                detour_radius, require_full_lookahead=require_full_lookahead):
                return "route_clearance_unconfirmed"
            return None

        # Report changes between waiting, detouring and normal motion.
        def log_transition(self, previous: str, state: str) -> None:
            nearest = ("unavailable" if self.nearest_forward_m is None
                       else f"{self.nearest_forward_m:.2f} m")
            if state == "HOLD" and previous == "CLEAR":
                hold = (f"and checking for a detour after {self.config['hold_timeout_s']} s"
                        if self.config["detour_enabled"] else "until the forward zone clears")
                self.get_logger().error(
                    f"Forward obstacle detected: {self.points} points, nearest {nearest}; "
                    f"holding {hold} [{self.hold_reason}, unmatched_points={self.unmatched_points}]")
            elif state == "CLEAR" and previous == "HOLD":
                self.get_logger().warning("Forward zone clear; resuming the active navigation")
            elif state == "DETOUR":
                self.get_logger().warning(
                    f"Obstacle persisted; starting detour attempt {self.policy.detour_attempts}")
            elif state == "CLEAR" and previous == "DETOUR":
                self.get_logger().warning("Detour finished with a clear forward zone; resuming")
            elif state == "HOLD" and previous == "DETOUR":
                self.get_logger().warning(
                    "Detour made no progress; holding until the forward zone clears"
                    if self.policy.detour_blocked else "Detour clearance lost; stopped")

        # Publish the guard state and supporting evidence for the operator page.
        def publish_status(self, now: float, state: str, nav_active: bool, *, stamp_ns: int) -> None:
            status = {
                "state": state,
                "stamp_ns": stamp_ns,
                "points": self.points,
                "nearest_m": (None if self.nearest_forward_m is None
                              else round(self.nearest_forward_m, 3)),
                "hold_s": round(self.policy.hold_elapsed_s(now), 1),
                "hold_timeout_s": self.config["hold_timeout_s"],
                "hold_reason": self.hold_reason,
                "unmatched_points": self.unmatched_points,
                "detour_enabled": self.config["detour_enabled"],
                "detour_attempts": self.policy.detour_attempts,
                "detour_blocked": self.policy.detour_blocked,
                "nav_active": nav_active,
            }
            self.status_publisher.publish(String(data=json.dumps(status)))

    return ForwardStopGuard()


# Load guard settings and run the ROS node.
def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True, help="Path to forward_stop_guard.json")
    parser.add_argument("--command-topic", help="Override the configured input topic")
    parser.add_argument("--safe-command-topic", help="Override the configured output topic")
    parser.add_argument("--require-fresh-scan", action="store_true")
    parser.add_argument("--hold-only", action="store_true")
    parser.add_argument("--detour-radius", type=float)
    parser.add_argument("--stamped-output", action="store_true")
    args = parser.parse_args()
    config = {**DEFAULTS, **json.loads(Path(args.config).read_text(encoding="utf-8"))}
    if args.command_topic is not None:
        config["command_topic"] = args.command_topic
    if args.safe_command_topic is not None:
        config["safe_command_topic"] = args.safe_command_topic
    if args.hold_only:
        config["detour_enabled"] = False
    if args.detour_radius is not None and (not math.isfinite(args.detour_radius) or args.detour_radius <= 0):
        parser.error("--detour-radius must be positive and finite")
    validate_config(config)

    import rclpy

    rclpy.init()
    node = None
    try:
        node = create_node(config, require_fresh_scan=args.require_fresh_scan,
                           detour_radius=args.detour_radius, stamped_output=args.stamped_output)
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
