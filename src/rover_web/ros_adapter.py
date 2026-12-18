# Share the state reported by ROS callbacks with planners and Web requests.
"""ROS-independent state and navigation receipts for a future ROS 2 bridge."""

from __future__ import annotations

import math
import time
from threading import Lock

from frontier_exploration import OccupancyGrid
from rover_control.battery import BatteryTelemetry

UNKNOWN_NAV_FAILURE = "Nav2 ended navigation without reporting a specific cause."


# Keep a consistent view of sensor data, goals and failures for Web clients.
class RosStateAdapter:
    # Initialize the shared state and synchronization used by callbacks.
    def __init__(self) -> None:
        self._lock = Lock()
        self.grid: OccupancyGrid | None = None
        self.latest_grid: OccupancyGrid | None = None
        self.map_revision = 0
        self.pose: dict[str, float] | None = None
        self.battery_percent: float | None = None
        self.battery = BatteryTelemetry()
        self.scan_points: list[dict[str, float]] | None = None
        self.scan_updated_at = 0.0
        self.laser_pose: dict[str, float] | None = None
        self.laser_trajectory: list[dict[str, float]] = []
        self.laser_pose_updated_at = 0.0
        self.navigation: dict = {"status": "idle", "goal_id": None, "target": None,
                                 "distance_remaining_m": None}
        self.guard: dict = {"state": "UNKNOWN", "points": 0, "nearest_m": None,
                            "hold_s": 0.0, "detour_attempts": 0, "detour_blocked": False,
                            "nav_active": False}
        self.guard_updated_at = 0.0
        self._next_goal_id = 1
        self.navigation_failure: dict | None = None
        self.failure_recorder = None
        self._goal_started_ns = 0
        self._goal_failed_ns = 0
        self._nav_warning = None

    # Record a map update and manage the revision seen by clients.
    def update_map(self, grid: OccupancyGrid) -> None:
        with self._lock:
            self.latest_grid = grid
            if grid != self.grid:
                self.map_revision += 1
                self.grid = grid

    # Store map position and heading for display and planning.
    def update_pose(self, x: float, y: float, yaw: float) -> None:
        if not all(math.isfinite(value) for value in (x, y, yaw)):
            raise ValueError("Pose must be finite")
        with self._lock:
            self.pose = {"x": x, "y": y, "yaw": yaw}

    # Remove the last pose when localization can no longer support it.
    def clear_pose(self) -> None:
        with self._lock:
            self.pose = None

    # Replace the scan used by the laser display.
    def update_scan(self, points: list[dict[str, float]]) -> None:
        with self._lock:
            self.scan_points = points
            self.scan_updated_at = time.monotonic()

    # Merge new guard fields and timestamp the observation.
    def update_guard(self, data: dict) -> None:
        with self._lock:
            self.guard = {**self.guard, **data}
            self.guard_updated_at = time.monotonic()

    # Update the laser odometry pose used by the scan view.
    def update_laser_pose(self, x: float, y: float, yaw: float) -> None:
        if not all(math.isfinite(value) for value in (x, y, yaw)):
            return
        with self._lock:
            self.laser_pose = {"x": x, "y": y, "yaw": yaw}
            self.laser_pose_updated_at = time.monotonic()
            if (not self.laser_trajectory or
                    math.hypot(x - self.laser_trajectory[-1]["x"],
                               y - self.laser_trajectory[-1]["y"]) >= 0.02):
                self.laser_trajectory.append(self.laser_pose.copy())
                self.laser_trajectory = self.laser_trajectory[-500:]

    # Package scan points with optional odometry for the requested view.
    def laser_snapshot(self, *, include_odometry: bool = True) -> dict:
        with self._lock:
            now = time.monotonic()
            scan = (None if self.scan_points is None or now - self.scan_updated_at > 2.5
                    else {"points": [point.copy() for point in self.scan_points],
                          "frame": "base_link"})
            if not include_odometry:
                return {"scan": scan}
            moving = self.laser_pose is not None and now - self.laser_pose_updated_at <= 2.5
            return {
                "scan": scan,
                "odometry": None if not moving else self.laser_pose.copy(),
                "trajectory": [point.copy() for point in self.laser_trajectory] if moving else [],
            }

    # Update the reported charge fraction when the source provides one.
    def update_battery_fraction(self, fraction: float) -> None:
        if not math.isfinite(fraction) or not 0 <= fraction <= 1:
            raise ValueError("Battery fraction must be within 0..1")
        with self._lock:
            self.battery_percent = fraction * 100

    # Record measured battery voltage and sample age.
    def update_battery_voltage(self, voltage_v: float, age_s: float = 0.0) -> None:
        with self._lock:
            self.battery_percent = None
            self.battery.update(voltage_v, age_s)

    # Mark a received battery reading invalid.
    def invalidate_battery(self, age_s: float = 0.0) -> None:
        with self._lock:
            self.battery_percent = None
            self.battery.invalidate(age_s)

    # Clear battery telemetry when the source is lost.
    def clear_battery(self) -> None:
        with self._lock:
            self.battery_percent = None
            self.battery.clear()

    # Register a pending destination and allocate its goal identifier.
    def request_navigation(self, x: float, y: float) -> int:
        if not all(math.isfinite(value) for value in (x, y)):
            raise ValueError("Goal must be finite")
        with self._lock:
            if self.grid is None or self.pose is None:
                raise RuntimeError("Map and localization are required")
            if self.navigation["status"] in ("requested", "accepted", "executing",
                                             "cancel_requested"):
                raise RuntimeError("A navigation task is already active")
            cell = self.grid.to_cell((x, y))
            if not self.grid.contains(cell) or self.grid.value(cell) != 0:
                raise ValueError("Goal must be in free space")
            goal_id = self._next_goal_id
            self._next_goal_id += 1
            self.navigation = {"status": "requested", "goal_id": goal_id,
                               "target": {"x": x, "y": y}, "distance_remaining_m": None}
            self.navigation_failure = self._nav_warning = None
            self._goal_started_ns = time.time_ns()
            self._goal_failed_ns = 0
            return goal_id

    # Record whether Nav2 accepted the matching request.
    def goal_response(self, goal_id: int, accepted: bool, reason="Nav2 rejected the navigation goal.") -> None:
        with self._lock:
            self._require_goal(goal_id, ("requested", "cancel_requested"))
            if not accepted:
                if self.navigation["status"] != "cancel_requested":
                    self._record_failure(reason, goal_id, self.navigation["target"])
                self.navigation["status"] = "rejected"
            elif self.navigation["status"] == "requested":
                self.navigation["status"] = "accepted"

    # Update remaining distance for the corresponding active goal.
    def goal_feedback(self, goal_id: int, distance_remaining_m: float) -> None:
        if not math.isfinite(distance_remaining_m) or distance_remaining_m < 0:
            raise ValueError("Remaining distance must be nonnegative and finite")
        with self._lock:
            self._require_goal(goal_id, ("accepted", "executing"))
            self.navigation["status"] = "executing"
            self.navigation["distance_remaining_m"] = distance_remaining_m

    # Mark the current goal as cancelling and return its identifier.
    def request_cancel(self) -> int:
        with self._lock:
            if self.navigation["status"] not in ("requested", "accepted", "executing"):
                raise RuntimeError("No cancellable navigation task")
            self.navigation["status"] = "cancel_requested"
            return self.navigation["goal_id"]

    # Apply the final action result and retain failure information.
    def goal_result(self, goal_id: int, status: str, reason: str | None = None) -> None:
        if status not in ("succeeded", "failed", "cancelled"):
            raise ValueError("Unknown navigation result")
        with self._lock:
            self._require_goal(goal_id, ("accepted", "executing",
                                         "cancel_requested"))
            if self.navigation["status"] != "cancel_requested":
                if status == "failed":
                    self._goal_failed_ns = time.time_ns() if reason is None else 0
                    warning = self._nav_warning
                    if reason is None and warning and self._goal_failed_ns - warning[0] <= 2_000_000_000:
                        self._record_failure(warning[1], goal_id, self.navigation["target"], warning[2])
                    else:
                        self._record_failure(reason or UNKNOWN_NAV_FAILURE, goal_id, self.navigation["target"])
                elif status == "cancelled":
                    self._record_failure("Nav2 cancelled the navigation goal unexpectedly.",
                                         goal_id, self.navigation["target"])
            self.navigation["status"] = status
            self.navigation["distance_remaining_m"] = None

    # Associate a timestamped navigation warning with relevant evidence.
    def navigation_warning(self, stamp_ns: int, reason: str, evidence: str) -> None:
        with self._lock:
            if stamp_ns < self._goal_started_ns:
                return
            warning = self._nav_warning
            if warning and (stamp_ns < warning[0] or
                            (reason == "Nav2 could not transform the robot pose."
                             and warning[1] == "Nav2 stopped because the localization transform was too old."
                             and stamp_ns - warning[0] < 250_000_000)):
                return
            if self.navigation["status"] in ("requested", "accepted", "executing"):
                self._nav_warning = (stamp_ns, reason, evidence)
            elif (self.navigation["status"] == "failed" and self.navigation_failure
                  and self.navigation_failure["goal_id"] == self.navigation["goal_id"]
                  and self._goal_failed_ns - 2_000_000_000 <= stamp_ns <= self._goal_failed_ns
                  and time.time_ns() - self._goal_failed_ns < 1_000_000_000
                  and (warning or self.navigation_failure["reason"] == UNKNOWN_NAV_FAILURE)):
                self._nav_warning = (stamp_ns, reason, evidence)
                self.navigation_failure.update(reason=reason, evidence=evidence)

    # Record a rejected destination without confusing it with a newer request.
    def reject_navigation(self, reason: str, *, previous_goal_id, target=None) -> None:
        with self._lock:
            if (self.navigation["goal_id"] == previous_goal_id
                    and self.navigation["status"] not in ("requested", "accepted", "executing", "cancel_requested")):
                self._record_failure(reason, None, target)

    # Record why a particular navigation goal was interrupted.
    def interrupt_navigation(self, goal_id: int, reason: str, evidence: str | None = None) -> None:
        with self._lock:
            if (goal_id == self.navigation["goal_id"]
                    and self.navigation["status"] in ("requested", "accepted", "executing")):
                self._record_failure(reason, goal_id, self.navigation["target"], evidence)

    # Preserve a session-level failure and its supporting details.
    def interrupt_operation(self, reason: str, evidence: str | None = None) -> None:
        with self._lock:
            if self.navigation["status"] in ("requested", "accepted", "executing"):
                self._record_failure(reason, self.navigation["goal_id"], self.navigation["target"], evidence)
            elif self.navigation["status"] != "cancel_requested":
                self._record_failure(reason, None, None, evidence)

    # Create a failure record and notify the configured recorder.
    def _record_failure(self, reason, goal_id, target, evidence=None) -> None:
        if goal_id is not None and self.navigation_failure and self.navigation_failure["goal_id"] == goal_id:
            return
        failure = {"goal_id": goal_id, "target": target, "reason": reason, "evidence": evidence,
                   "time_ns": time.time_ns(), "recording": "unavailable"}
        self.navigation_failure = failure
        if self.failure_recorder is not None:
            self.failure_recorder(failure)

    # Guard state transitions against late callbacks and unexpected goal phases.
    def _require_goal(self, goal_id: int, statuses: tuple[str, ...]) -> None:
        if goal_id != self.navigation["goal_id"] or self.navigation["status"] not in statuses:
            raise ValueError("Stale or unexpected navigation receipt")

    # Read map, robot position and navigation state under one lock.
    def planning_state(self, *, latest_map: bool = False) -> tuple[OccupancyGrid | None, tuple[float, float] | None,
                                      dict]:
        with self._lock:
            point = None if self.pose is None else (self.pose["x"], self.pose["y"])
            return self.latest_grid if latest_map else self.grid, point, self.navigation.copy()

    # Return the current map coordinates and heading when known.
    def robot_pose(self) -> tuple[float, float, float] | None:
        with self._lock:
            return None if self.pose is None else (self.pose["x"], self.pose["y"], self.pose["yaw"])

    # Prepare a consistent browser snapshot and optionally attach the full grid.
    def snapshot(self, *, include_map: bool = True) -> dict:
        with self._lock:
            grid = self.grid
            state = {
                "source": "ros_adapter",
                "map": None,
                **({"map_revision": self.map_revision} if not include_map else {}),
                "pose": None if self.pose is None else self.pose.copy(),
                "battery_percent": self.battery_percent,
                "battery": self.battery.snapshot(),
                "guard": {**self.guard,
                          "available": time.monotonic() - self.guard_updated_at <= 1.5},
                "navigation": {**self.navigation,
                               "target": None if self.navigation["target"] is None
                               else self.navigation["target"].copy()},
                "navigation_failure": None if self.navigation_failure is None else self.navigation_failure.copy(),
            }
        if include_map and grid is not None:
            state["map"] = {
                "width": grid.width, "height": grid.height,
                "resolution": grid.resolution,
                "origin": {"x": grid.origin_x, "y": grid.origin_y, "yaw": grid.origin_yaw},
                "data": list(grid.data),
            }
        return state
