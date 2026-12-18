# Decide whether the corridor trial still has approval and a clear route.
"""Operator release policy for simulated corridor exploration."""

import math
from threading import Lock
import time


# Measure the shortest distance from a point to the reference route.
def path_distance(point, path) -> float:
    nearest = math.dist(point, path[0])
    for start, end in zip(path, path[1:]):
        dx, dy = end[0] - start[0], end[1] - start[1]
        length_squared = dx * dx + dy * dy
        if length_squared:
            fraction = ((point[0] - start[0]) * dx + (point[1] - start[1]) * dy) / length_squared
            fraction = min(1.0, max(0.0, fraction))
            nearest = min(nearest, math.dist(point, (start[0] + fraction * dx,
                                                     start[1] + fraction * dy)))
    return nearest


# Check whether observed points obstruct the route corridor.
def path_obstructed(scan_points, path, clearance_m: float) -> bool:
    xs, ys = zip(*path)
    x_min = math.nextafter(min(xs) - clearance_m, -math.inf)
    x_max = math.nextafter(max(xs) + clearance_m, math.inf)
    y_min = math.nextafter(min(ys) - clearance_m, -math.inf)
    y_max = math.nextafter(max(ys) + clearance_m, math.inf)
    return any(x_min <= x <= x_max and y_min <= y <= y_max
               and path_distance((x, y), path) <= clearance_m for x, y in scan_points)


# Require the proposed path to remain close to the reference route.
def follows_path(path, reference) -> bool:
    return all(path_distance(point, reference) <= 0.08 for point in path)


# Track operator approval and observation freshness for corridor trials.
class CorridorRelease:
    # Initialize the release state without an authorized operator.
    def __init__(self, clock=time.monotonic) -> None:
        self.clock = clock
        self.lock = Lock()
        self.phase = "idle"
        self.owner = None
        self.heartbeat_at = 0.0
        self.precheck_at = 0.0
        self.observation_at = -math.inf
        self.ready = False
        self.blocked = True
        self.goal_at = None
        self.hold_at = None
        self.clear_at = None
        self.candidate = None
        self.candidate_until = -math.inf
        self.revision = 0
        self.approved = None
        self.progress = None
        self.fault = None
        self.returning = False
        self.replacement_goal = None
        self.scan_gap_at = None

    # Evaluate readiness before requesting explicit operator approval.
    def precheck(self, client_id: str, pose_and_map_ready: bool) -> None:
        with self.lock:
            now = self.clock()
            if (self.phase not in ("idle", "fault", "prechecked")
                    or (self.phase == "prechecked" and self.owner != client_id
                        and self._online(now) and now - self.precheck_at <= 30.0)):
                raise RuntimeError("Corridor release is already owned by another run or browser")
            if not client_id or not pose_and_map_ready or not self._clear_and_fresh(now):
                raise RuntimeError("Precheck failed: clear corridor, map, localization and Nav2 required")
            self._disarm()
            self.owner, self.heartbeat_at, self.precheck_at = client_id, now, now
            self.phase = "prechecked"

    # Bind a checked trial to the approving client and revision.
    def release(self, client_id: str, pose_and_map_ready: bool) -> None:
        with self.lock:
            now = self.clock()
            if (self.phase != "prechecked" or client_id != self.owner or not self._online(now)
                    or now - self.precheck_at > 30.0):
                raise RuntimeError("A fresh Precheck from this browser is required")
            if not pose_and_map_ready or not self._clear_and_fresh(now):
                self._disarm()
                raise RuntimeError("Precheck inputs changed; run Precheck again")
            self.phase = "released"

    # Refresh the authorized client's presence.
    def heartbeat(self, client_id: str) -> None:
        with self.lock:
            now = self.clock()
            if client_id == self.owner and self._online(now):
                self.heartbeat_at = now

    # Prepare to check a replacement route after conditions change.
    def prepare_replan(self) -> bool:
        with self.lock:
            now = self.clock()
            if (self.phase != "hold" or not self._online(now) or not self.ready or not self.blocked
                    or now - self.observation_at > 0.25):
                return False
            self.phase = "awaiting_confirmation"
            self.goal_at = None
            return True

    # Associate a new destination with the current release.
    def begin_goal(self, *, returning: bool = False, replacement_goal=None) -> None:
        with self.lock:
            phase = "awaiting_confirmation" if replacement_goal is not None else "released"
            if self.phase != phase or self.goal_at is not None or not self._online(self.clock()):
                raise RuntimeError("Corridor is not released")
            self.goal_at = self.clock()
            self.returning = returning
            self.replacement_goal = replacement_goal

    # Clear the active goal when its navigation attempt ends.
    def end_goal(self, succeeded: bool) -> None:
        with self.lock:
            if self.phase == "fault":
                self.goal_at = None
            elif succeeded and self.phase in ("released", "detour"):
                self.phase = "released"
                self.goal_at = self.hold_at = self.clear_at = None
                self.candidate = self.approved = self.progress = None
                self.returning = False
                self.replacement_goal = None
            else:
                self._disarm()

    # Withdraw the trial release under the policy lock.
    def disarm(self) -> None:
        with self.lock:
            self._disarm()

    # Reset release state for callers already holding the lock.
    def _disarm(self) -> None:
        self.phase = "idle"
        self.owner = self.goal_at = self.hold_at = self.clear_at = None
        self.candidate = self.approved = self.progress = self.fault = None
        self.returning = False
        self.replacement_goal = None
        self.scan_gap_at = None

    # Check whether the owner has sent a recent heartbeat.
    def _online(self, now: float) -> bool:
        return self.owner is not None and now - self.heartbeat_at <= 3.0

    # Require a recent observation that is ready and unobstructed.
    def _clear_and_fresh(self, now: float) -> bool:
        return self.ready and not self.blocked and now - self.observation_at <= 0.25

    # Report the current phase and whether the previous check still applies.
    def snapshot(self) -> dict:
        with self.lock:
            now = self.clock()
            precheck_valid = self._online(now) and now - self.precheck_at <= 30.0
            current = self.candidate if now <= self.candidate_until else None
            return {"phase": "idle" if self.phase == "prechecked" and not precheck_valid else self.phase,
                    "route_revision": self.revision if current is not None else None,
                    "route": current, "fault": self.fault}

    # Approve only the current detour revision from the browser that owns this trial.
    def confirm(self, client_id: str, revision: int | None) -> None:
        with self.lock:
            now = self.clock()
            if (self.phase != "awaiting_confirmation" or client_id != self.owner or not self._online(now)
                    or self.candidate is None or revision != self.revision or not self.ready
                    or now > self.candidate_until):
                raise RuntimeError("No current safe route to confirm from this browser")
            self.approved, self.candidate = self.candidate, None
            self.phase = "detour"

    # Update the release decision as obstacle and route observations arrive.
    def observe(self, *, position, ready: bool, blocked: bool, route,
                global_at: float, local_at: float, goal_accepted: bool = True,
                violation_at: float = -math.inf, scan_transform_pending: bool = False) -> bool:
        with self.lock:
            now = self.clock()
            self.ready, self.blocked, self.observation_at = ready, blocked, now
            if self.phase in ("idle", "fault", "prechecked"):
                if self.phase == "prechecked" and (not self._online(now) or not ready or blocked):
                    self._disarm()
                return False
            fault = None
            if ready:
                self.scan_gap_at = None
            if not self._online(now):
                fault = "browser_timeout"
            elif not ready:
                if scan_transform_pending:
                    if self.scan_gap_at is None:
                        self.scan_gap_at = now
                    # Stop immediately while a recent scan waits for its map transform.
                    if now - self.scan_gap_at < 0.30:
                        self.candidate = None
                        return False
                fault = "corridor_inputs_unavailable"
            elif self.goal_at is not None:
                if goal_accepted and violation_at >= self.goal_at:
                    fault = "corridor_path_outside"
                elif self.returning and blocked:
                    fault = "return_obstructed"
            if fault:
                self.fault = fault
                self.phase = "fault"
                self.candidate = self.approved = self.progress = None
                return False
            if not goal_accepted:
                self.candidate = None
                return False
            if self.goal_at is None:
                return False
            if min(global_at, local_at) < self.goal_at:
                route = None
            if (route is not None and self.replacement_goal is not None and
                    math.dist(route[-1], self.replacement_goal) > 0.10):
                route = None
            if self.phase == "detour":
                if route is None or not follows_path(route, self.approved):
                    self.phase = "awaiting_confirmation"
                    self.approved = self.progress = None
                else:
                    if self.progress is None or math.dist(position, self.progress[1]) >= 0.05:
                        self.progress = (now, position)
                    elif now - self.progress[0] >= 5.0:
                        self.phase, self.fault = "fault", "detour_no_progress"
                        self.approved = self.progress = None
                        return False
                    return True
            if self.phase == "released":
                if not blocked:
                    return route is not None
                self.phase, self.hold_at = "hold", now
            deadline = self.hold_at + 30.0
            if now < deadline:
                if blocked or route is None:
                    self.clear_at = None
                elif self.clear_at is None:
                    self.clear_at = now
                elif now - self.clear_at >= 1.0:
                    self.phase, self.hold_at, self.clear_at = "released", None, None
                    return True
                return False
            self.phase = "awaiting_confirmation"
            current = route if min(global_at, local_at) >= deadline else None
            if (current is None) != (self.candidate is None) or (
                    current is not None and not (follows_path(current, self.candidate) and
                                                 follows_path(self.candidate, current))):
                self.candidate = current
                self.revision += 1
            self.candidate_until = min(now + 0.25, global_at + 2.0, local_at + 0.35)
            return False
