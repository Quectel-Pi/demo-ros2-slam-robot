# Connect bounded corridor trials to live path, pose and scan observations.
"""Check Nav2 paths and smoothed commands for bounded exploration."""

from array import array
from collections import deque
import math
import time

from geometry_msgs.msg import Twist
from nav2_msgs.msg import CostmapFilterInfo
from nav_msgs.msg import OccupancyGrid, Odometry, Path
import numpy as np
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

from frontier_exploration import CorridorBounds
from .corridor_release import CorridorRelease, path_obstructed


TRIAL_LINEAR_MPS = 0.08
TRIAL_YAW_RADPS = 0.30
PATH_TOLERANCE_M = 0.02


# Authorize bounded exploration using paths, observations and the current pose.
class CorridorGate(Node):
    # Connect corridor policy to map, route, velocity and odometry topics.
    def __init__(self, bounds: CorridorBounds, supervisor: CorridorRelease | None = None,
                 *, goal_accepted=None, min_stationary_s: float = 0.0,
                 live_trial: bool = False, keepout_filter: bool = False) -> None:
        super().__init__("corridor_gate")
        self.bounds = bounds
        self.supervisor = supervisor
        self.goal_accepted = goal_accepted
        self.min_stationary_s = min_stationary_s
        self.live_trial = live_trial
        self.keepout_filter = keepout_filter
        self.mask_geometry = None
        self.last_fault = None
        self.scans = deque(maxlen=3)
        self.global_path = None
        self.local_path = None
        self.command = None
        self.command_at = None
        self.odom_at = self.still_since = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.output = self.create_publisher(Twist, "/cmd_vel_corridor_checked", 1)
        self.create_subscription(Path, "/plan", self.on_global_path, 1)
        self.create_subscription(Path, "/local_plan", self.on_local_path, 1)
        self.create_subscription(Twist, "/cmd_vel_corridor_input", self.on_command, 1)
        if supervisor is not None:
            self.create_subscription(LaserScan, "/scan", self.scans.append, qos_profile_sensor_data)
            self.create_subscription(Odometry, "/odometry/filtered", self.on_odometry,
                                     qos_profile_sensor_data)
        if keepout_filter:
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.mask_info = self.create_publisher(CostmapFilterInfo, "/corridor_keepout_info", latched)
            self.mask = self.create_publisher(OccupancyGrid, "/corridor_keepout_mask", latched)
            self.create_subscription(OccupancyGrid, "/map", self.on_map, latched)
            info = CostmapFilterInfo(type=0, filter_mask_topic="/corridor_keepout_mask",
                                     base=0.0, multiplier=1.0)
            info.header.frame_id = "map"
            self.mask_info.publish(info)
        self.create_timer(0.05, self.publish_checked)

    # Cache the occupancy grid for corridor checks.
    def on_map(self, grid: OccupancyGrid) -> None:
        meta = grid.info
        origin = meta.origin.position
        geometry = (meta.width, meta.height, meta.resolution, origin.x, origin.y)
        if grid.header.frame_id != "map" or not meta.width or not meta.height or meta.resolution <= 0:
            return
        if geometry == self.mask_geometry:
            return
        dx = (np.arange(meta.width) + 0.5) * meta.resolution + origin.x - self.bounds.start[0]
        dy = (np.arange(meta.height)[:, None] + 0.5) * meta.resolution + origin.y - self.bounds.start[1]
        axis_x = self.bounds.end[0] - self.bounds.start[0]
        axis_y = self.bounds.end[1] - self.bounds.start[1]
        length = math.hypot(axis_x, axis_y)
        along = (dx * axis_x + dy * axis_y) / length
        across = (dy * axis_x - dx * axis_y) / length
        clearance = self.bounds.clearance_m
        inside = ((along >= clearance) & (along <= length - clearance)
                  & (np.abs(across) <= self.bounds.width_m / 2 - clearance))
        # Transparent inside preserves the SLAM free, obstacle and unknown cells.
        mask = OccupancyGrid(header=grid.header, info=meta,
                             data=array("b", np.where(inside, -1, 100).astype(np.int8).tobytes()))
        self.mask.publish(mask)
        self.mask_geometry = geometry

    # Keep the global route and its reference frame for bounds checks.
    def on_global_path(self, path: Path) -> None:
        self.global_path = path

    # Track the short path the controller currently intends to follow.
    def on_local_path(self, path: Path) -> None:
        self.local_path = path

    # Store the latest requested velocity for the next gate check.
    def on_command(self, command: Twist) -> None:
        self.command = command
        self.command_at = self.get_clock().now()

    # Track how long the rover has remained still from odometry samples.
    def on_odometry(self, odometry: Odometry) -> None:
        now, stamp = self.get_clock().now(), Time.from_msg(odometry.header.stamp)
        velocity = odometry.twist.twist
        if (odometry.header.frame_id != "odom" or odometry.child_frame_id != "base_link"
                or not self.fresh(now, stamp, 0.35)
                or math.hypot(velocity.linear.x, velocity.linear.y) > 0.01
                or abs(velocity.angular.z) > 0.05
                or not all(map(math.isfinite, (velocity.linear.x, velocity.linear.y, velocity.angular.z)))):
            self.odom_at = self.still_since = None
            return
        if not self.fresh(now, self.odom_at, 0.35):
            self.still_since = time.monotonic()
        self.odom_at = stamp

    # Return the start of the stationary interval only while odometry is fresh.
    def stationary_since(self):
        return self.still_since if self.fresh(self.get_clock().now(), self.odom_at, 0.35) else None

    # Publish the requested motion only when the gate permits it.
    def publish_checked(self) -> None:
        command = self.command
        permitted = command is not None and self.permits(command)
        if self.supervisor is not None:
            permitted = self.observe_safety() and permitted
        if permitted and self.live_trial:
            capped = Twist()
            speed = math.hypot(command.linear.x, command.linear.y)
            scale = TRIAL_LINEAR_MPS / speed if speed > TRIAL_LINEAR_MPS else 1.0
            capped.linear.x = command.linear.x * scale
            capped.linear.y = command.linear.y * scale
            capped.angular.z = max(-TRIAL_YAW_RADPS, min(TRIAL_YAW_RADPS, command.angular.z))
            command = capped
        self.output.publish(command if permitted else Twist())

    # Locate the rover in the map and reject poses outside the corridor.
    def base_pose(self, now):
        try:
            transform = self.tf_buffer.lookup_transform("map", "base_link", Time())
        except TransformException:
            return None
        if not self.fresh(now, Time.from_msg(transform.header.stamp), 0.35):
            return None
        position = transform.transform.translation
        return (position.x, position.y) if self.bounds.contains_center((position.x, position.y)) else None

    # Check current position and projected travel against the permitted area.
    def permits(self, command: Twist) -> bool:
        now = self.get_clock().now()
        values = (command.linear.x, command.linear.y, command.angular.z)
        if (not self.fresh(now, self.command_at, 0.25) or not all(map(math.isfinite, values))
                or any((command.linear.z, command.angular.x, command.angular.y))
                or not self.path_inside(self.global_path, "map", now, 2.0)
                or not self.path_inside(self.local_path, "odom", now, 0.35)):
            return False
        position = self.base_pose(now)
        return position is not None and self.bounds.contains_center(
            position, travel_m=0.5 * math.hypot(*values[:2]))

    # Compare a ROS timestamp with the allowed age for this input.
    @staticmethod
    def fresh(now: Time, stamp: Time | None, limit_s: float) -> bool:
        return stamp is not None and stamp.nanoseconds > 0 and (
            0 <= now.nanoseconds - stamp.nanoseconds <= limit_s * 1e9)

    # Transform the route to the map before checking its clearance.
    def path_inside(self, path: Path | None, frame: str, now: Time, limit_s: float) -> bool:
        return self.bounds.contains_path(self.map_path(path, frame, now, limit_s),
                                         tolerance_m=PATH_TOLERANCE_M)

    # Resolve a recent path into map coordinates when the transform is available.
    def map_path(self, path: Path | None, frame: str, now: Time, limit_s: float):
        if (path is None or path.header.frame_id != frame
                or not self.fresh(now, Time.from_msg(path.header.stamp), limit_s)
                or any(pose.header.frame_id not in ("", frame) for pose in path.poses)):
            return None
        points = tuple((pose.pose.position.x, pose.pose.position.y) for pose in path.poses)
        if frame == "map":
            return points
        try:
            transform = self.tf_buffer.lookup_transform("map", frame,
                                                        Time.from_msg(path.header.stamp))
        except TransformException:
            return None
        return self.project_points(transform, points)

    # Apply a planar rigid transform to a sequence of points.
    @staticmethod
    def project_points(transform, points):
        offset, rotation = transform.transform.translation, transform.transform.rotation
        yaw = math.atan2(2 * (rotation.w * rotation.z + rotation.x * rotation.y),
                         1 - 2 * (rotation.y ** 2 + rotation.z ** 2))
        cosine, sine = math.cos(yaw), math.sin(yaw)
        return tuple(
            (offset.x + cosine * x - sine * y, offset.y + sine * x + cosine * y)
            for x, y in points)

    # Obtain scan evidence in the map frame for the gate.
    def scan_in_map(self, now):
        for scan in reversed(self.scans):
            observation = self.scan_observation(scan, now)
            if observation is not None:
                points, _, front = observation
                return bool(front), points
        return None

    # Combine laser endpoints, sensor origin and forward evidence for one scan.
    def scan_observation(self, scan, now):
        stamp = Time.from_msg(scan.header.stamp)
        if (not self.fresh(now, stamp, 0.35) or
                not all(map(math.isfinite, (scan.range_min, scan.range_max, scan.angle_min,
                                            scan.angle_increment))) or not scan.angle_increment
                or not 0 <= scan.range_min < scan.range_max):
            return None
        try:
            to_map = self.tf_buffer.lookup_transform("map", scan.header.frame_id, stamp)
            to_base = (None if scan.header.frame_id == "base_link" else
                       self.tf_buffer.lookup_transform("base_link", scan.header.frame_id, stamp))
        except TransformException:
            return None
        points = []
        for index, distance in enumerate(scan.ranges):
            if scan.range_min <= distance <= scan.range_max:
                angle = scan.angle_min + index * scan.angle_increment
                points.append((distance * math.cos(angle), distance * math.sin(angle)))
        if not points and math.inf not in scan.ranges:
            return None
        base_points = points if to_base is None else self.project_points(to_base, points)
        map_points = self.project_points(to_map, points)
        front = tuple(mapped for (x, y), mapped in zip(base_points, map_points)
                      if x > 0 and math.hypot(x, y) <= 0.6 and abs(math.atan2(y, x)) <= math.radians(25))
        origin = to_map.transform.translation
        return map_points, (origin.x, origin.y), front

    # Build a visibility test from the available scan observations.
    def opening_observer(self, grid):
        if grid is None:
            return None
        now = self.get_clock().now()
        observations = []
        stamps = set()
        for scan in reversed(self.scans):
            stamp = Time.from_msg(scan.header.stamp).nanoseconds
            if stamp in stamps:
                continue
            observation = self.scan_observation(scan, now)
            if observation is not None:
                points, origin, front = observation
                mapped_wall = []
                for point in front:
                    cell = grid.to_cell(point)
                    if grid.contains(cell) and grid.value(cell) >= 65:
                        mapped_wall.append(point)
                if len(mapped_wall) < 3 or not any(math.dist(mapped_wall[0], point) >= 0.12
                                                   for point in mapped_wall[1:]):
                    return None
                observations.append((origin, points))
                stamps.add(stamp)
            if len(observations) == 2:
                return lambda target: all(self.opening_visible(target, origin, points)
                                          for origin, points in observations)
        return None

    # Check whether rays cover the strips needed to observe an opening.
    def opening_visible(self, target, origin, points) -> bool:
        dx, dy = target[0] - origin[0], target[1] - origin[1]
        distance = math.hypot(dx, dy)
        if not 0 < distance <= 1.5:
            return False
        dx, dy = dx / distance, dy / distance
        strips = set()
        for x, y in points:
            x, y = x - origin[0], y - origin[1]
            along = x * dx + y * dy
            if along < distance + self.bounds.clearance_m:
                continue
            across = (y * dx - x * dy) * distance / along
            if abs(across) <= self.bounds.clearance_m:
                edge = self.bounds.clearance_m / 3
                strips.add(-1 if across < -edge else 1 if across > edge else 0)
        return len(strips) == 3

    # Feed current observations into the release policy and return its decision.
    def observe_safety(self) -> bool:
        now = self.get_clock().now()
        position = self.base_pose(now)
        scan = self.scan_in_map(now)
        raw_scan_recent = (scan is not None or any(
            self.fresh(now, Time.from_msg(message.header.stamp), 0.35) for message in self.scans))
        route, global_at, local_at = None, -math.inf, -math.inf
        violation_at = -math.inf
        outside_paths = []
        outside_point = None
        ready = (position is not None and scan is not None and
                 (not self.keepout_filter or self.mask_geometry is not None))
        if ready and self.min_stationary_s:
            still_since = self.stationary_since()
            ready = still_since is not None and time.monotonic() - still_since >= self.min_stationary_s
        near_body = ready and self.live_trial and any(
            math.dist(position, point) <= self.bounds.clearance_m + 0.08 for point in scan[1])
        blocked = not ready or scan[0] or near_body
        accepted = self.goal_accepted is None or self.goal_accepted()
        if ready and accepted:
            global_path = self.map_path(self.global_path, "map", now, 2.0)
            local_path = self.map_path(self.local_path, "odom", now, 0.35)
            global_inside = self.bounds.contains_path(global_path, tolerance_m=PATH_TOLERANCE_M)
            local_inside = self.bounds.contains_path(local_path, tolerance_m=PATH_TOLERANCE_M)
            observed_at = time.monotonic()
            for name, points, inside, path in (
                    ("global", global_path, global_inside, self.global_path),
                    ("local", local_path, local_inside, self.local_path)):
                if points and not inside:
                    outside_paths.append(name)
                    outside_point = next(point for point in points if not
                                         self.bounds.contains_center(point, tolerance_m=PATH_TOLERANCE_M))
                    stamp = Time.from_msg(path.header.stamp)
                    violation_at = max(violation_at, observed_at - (now - stamp).nanoseconds / 1e9)
            if global_inside and local_inside:
                obstructed = (path_obstructed(scan[1], global_path, self.bounds.clearance_m)
                              or path_obstructed(scan[1], local_path, self.bounds.clearance_m))
                blocked = blocked or obstructed
                if not obstructed and not near_body:
                    route = global_path
                    global_at, local_at = (
                        observed_at - (now.nanoseconds - Time.from_msg(path.header.stamp).nanoseconds) / 1e9
                        for path in (self.global_path, self.local_path))
        permitted = self.supervisor.observe(position=position, ready=ready, blocked=blocked, route=route,
                                            global_at=global_at, local_at=local_at,
                                            goal_accepted=accepted, violation_at=violation_at,
                                            scan_transform_pending=(position is not None and
                                                                    scan is None and raw_scan_recent))
        fault = self.supervisor.snapshot()["fault"]
        if fault is not None and fault != self.last_fault:
            self.get_logger().warning(
                f"Corridor gate fault: reason={fault} pose_ready={position is not None} "
                f"raw_scan_recent={raw_scan_recent} scan_ready={scan is not None} "
                f"outside_paths={','.join(outside_paths) or 'none'} outside_point={outside_point}")
        self.last_fault = fault
        return permitted
