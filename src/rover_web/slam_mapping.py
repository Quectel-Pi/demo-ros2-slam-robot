# Restore a SLAM checkpoint and verify its alignment before continuing to map.
"""Save SLAM Toolbox checkpoints and gate motion while restoring a map."""

import math
from threading import Lock
from time import monotonic

from .operator_maps import GRAPH_FILES
from .ros_operator import SENSOR_TIMEOUT, service_result


# Coordinate SLAM graph persistence, restored pose checks and operator confirmation.
class SlamMapping:
    # Prepare SLAM service clients and alignment tracking.
    def __init__(self, node) -> None:
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from slam_toolbox.srv import DeserializePoseGraph, SerializePoseGraph

        self.node = node
        self.serialize_type = SerializePoseGraph
        self.deserialize_type = DeserializePoseGraph
        self.serializer = node.create_client(SerializePoseGraph, "/slam_toolbox/serialize_map")
        self.deserializer = node.create_client(DeserializePoseGraph, "/slam_toolbox/deserialize_map")
        node.create_subscription(PoseWithCovarianceStamped, "/pose", self.on_pose, 10)
        self.lock = Lock()
        self.phase = "ready"
        self.name = None
        self.anchor = None
        self.reference = ()
        self.loaded = False
        self.pose_at = self.grid_at = 0
        self.matched_at = None
        self.pose_error = self.grid_agreement = None
        self.before_restore = 0
        self.match_until = 0.0
        self.failure_reason = None
        self.reported_alignment = False

    # Serialize the pose graph alongside the saved occupancy map.
    def save_graph(self, path) -> None:
        response = service_result(self.serializer, self.serialize_type.Request(filename=str(path)), timeout_s=15)
        if response.result != self.serialize_type.Response.RESULT_SUCCESS or not all(
                (path.parent / file).is_file() and (path.parent / file).stat().st_size for file in GRAPH_FILES):
            raise RuntimeError("SLAM Toolbox could not save the mapping checkpoint")

    # Request graph restoration and prepare the reference grid and target pose.
    def restore(self, name, path, grid, x: float, y: float, yaw: float) -> None:
        if not all(map(math.isfinite, (x, y, yaw))):
            raise ValueError("The initial pose must be finite")
        cell = grid.to_cell((x, y))
        if not grid.contains(cell) or grid.value(cell) != 0:
            raise ValueError("Choose a known free cell for the initial pose")
        known = [index for index, value in enumerate(grid.data) if value >= 0]
        samples = known[::max(1, len(known) // 256)]
        reference = tuple((grid.to_world((index % grid.width, index // grid.width)), grid.data[index])
                          for index in samples)
        request = self.deserialize_type.Request(filename=str(path),
                                                match_type=self.deserialize_type.Request.START_AT_GIVEN_POSE)
        request.initial_pose.x, request.initial_pose.y, request.initial_pose.theta = x, y, yaw
        with self.lock:
            self.name, self.anchor, self.reference = name, (x, y, yaw), reference
            self.before_restore = self.node.get_clock().now().nanoseconds
            self.loaded = False
            # SLAM can process a scan already in the lidar queue as its first restored pose.
            self.pose_at = max(self.pose_at, self.before_restore - round(SENSOR_TIMEOUT * 1e9))
            self.grid_at = self.before_restore
            self.matched_at = None
            self.pose_error = self.grid_agreement = None
            self.failure_reason = None
            self.reported_alignment = False
            self.phase = "matching"
        self.node.get_logger().info(f"Saved map restore requested: {name}")
        try:
            response = service_result(self.deserializer, request, timeout_s=15)
            if getattr(response, "result", 0) != 0:
                raise RuntimeError("SLAM Toolbox could not restore the mapping checkpoint")
        except RuntimeError as exc:
            with self.lock:
                self.phase = "failed"
                self.failure_reason = "Could not load the saved map checkpoint."
            self.node.get_logger().warning(f"Saved map restore failed: {name}, {exc}")
            raise
        with self.lock:
            self.loaded = True
            self.match_until = monotonic() + 20.0
        self.node.get_logger().info(f"Saved map checkpoint loaded: {name}")

    # Compare the reported SLAM position and heading with the requested start.
    def on_pose(self, message) -> None:
        stamp = message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
        pose = message.pose.pose
        with self.lock:
            if stamp <= self.pose_at or message.header.frame_id != "map":
                return
            self.pose_at = stamp
            if self.phase != "matching":
                return
            x, y, yaw = self.anchor
            orientation = pose.orientation
            angle = 2 * math.atan2(orientation.z, orientation.w)
            distance = math.dist((x, y), (pose.position.x, pose.position.y))
            heading = abs(math.remainder(angle - yaw, math.tau))
            self.pose_error = distance, math.degrees(heading)
            if distance <= .5 and heading <= math.pi / 6:
                # The pose and raster arrive on separate topics. Keep the first compatible pose.
                if self.matched_at is None:
                    self.matched_at = stamp
            else:
                self.matched_at = None

    # Compare a newly published grid with known cells from the checkpoint.
    def on_map(self, grid, stamp: int) -> None:
        with self.lock:
            if self.phase != "matching" or stamp <= self.before_restore or stamp < self.grid_at:
                return
            agreement = 0
            for point, value in self.reference:
                cell = grid.to_cell(point)
                if grid.contains(cell) and grid.value(cell) == value:
                    agreement += 1
            self.grid_at = stamp
            self.grid_agreement = agreement / len(self.reference)

    # Require both pose agreement and a subsequent matching grid.
    def _verified(self) -> bool:
        # Require a grid published after localization to avoid accepting stale map data.
        return (self.loaded and self.matched_at is not None and self.grid_at >= self.matched_at
                and self.grid_agreement is not None and self.grid_agreement >= .8)

    # Report the current restore phase and explain any wait or timeout.
    def snapshot(self) -> dict:
        with self.lock:
            reason = self.failure_reason
            if self.phase == "matching":
                if self._verified():
                    if not self.reported_alignment:
                        self.node.get_logger().info(f"Saved map alignment ready for confirmation: {self.name}")
                        self.reported_alignment = True
                    return {"status": "verify", "name": self.name}
                if not self.loaded:
                    reason = "Loading the saved map checkpoint."
                elif self.pose_error is None:
                    reason = "Waiting for SLAM to report the restored position."
                elif self.matched_at is None:
                    reason = "The restored position or heading does not match the selected pose."
                elif self.grid_at < self.matched_at or self.grid_agreement is None:
                    reason = "Waiting for the first map update after localization."
                else:
                    reason = "The updated grid does not agree with the saved map."
                if self.loaded and monotonic() >= self.match_until:
                    self.phase = "failed"
                    self.failure_reason = reason
                    self.node.get_logger().warning(
                        f"Saved map matching timed out: {self.name}, {reason} pose_error_m_deg={self.pose_error} "
                        f"raster_agreement={self.grid_agreement} "
                        f"pose_stamp={self.pose_at} raster_stamp={self.grid_at}")
            return {"status": self.phase, "name": self.name, **({"reason": reason} if reason else {})}

    # Allow mapping to resume only after verified alignment and explicit confirmation.
    def confirm(self) -> None:
        with self.lock:
            if self.phase != "matching" or not self._verified():
                raise RuntimeError("Wait for the saved map and position to match")
            self.phase = "ready"
            self.node.get_logger().info(f"Saved map alignment confirmed; mapping resumed: {self.name}")
