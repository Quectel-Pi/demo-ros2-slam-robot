# Turn planner decisions and navigation feedback into exploration state transitions.
"""ROS-independent exploration task state machine.

Actions request navigation operations; they never imply Nav2 accepted or
finished them. A future adapter must report results, including cancellation.
"""

from __future__ import annotations

from dataclasses import dataclass
import math

from .frontier import FrontierPlanner, OccupancyGrid, Point


# Describe the next request to the navigation bridge and the reason for it.
@dataclass(frozen=True)
class ExplorationAction:
    kind: str = "none"
    goal_id: int | None = None
    position: Point | None = None
    reason: str | None = None


# Track one exploration task independently of ROS callbacks.
class ExplorationSession:
    # Keep the planner, progress limits and current goal together.
    def __init__(self, planner: FrontierPlanner, *, goal_timeout_s: float = 90.0,
                 map_stall_timeout_s: float = 60.0) -> None:
        if not all(math.isfinite(v) and v > 0 for v in
                   (goal_timeout_s, map_stall_timeout_s)):
            raise ValueError("Exploration timeouts must be positive finite values")
        self.planner = planner
        self.goal_timeout_s = goal_timeout_s
        self.map_stall_timeout_s = map_stall_timeout_s
        self.state = "idle"
        self.reason: str | None = None
        self.active_goal: Point | None = None
        self.active_goal_id: int | None = None
        self._next_goal_id = 1
        self._goal_started_at: float | None = None
        self._known_cells: int | None = None
        self._last_map_progress_at: float | None = None
        self._last_map_update_at: float | None = None
        self._last_map: OccupancyGrid | None = None
        self._map_at_arrival: OccupancyGrid | None = None
        self._awaiting_map = False
        self._corridor_end_goal_id: int | None = None
        self._opening: Point | None = None
        self.observed_openings: list[Point] = []
        self._after_cancel: str | None = None
        self._cancel_reason: str | None = None

    # Begin a new search with fresh progress and failure tracking.
    def start(self, now: float) -> None:
        self._check_time(now)
        if self.state not in ("idle", "complete", "exhausted"):
            raise RuntimeError("Exploration is already active or paused")
        self.planner.clear_failures()
        self.active_goal = None
        self.active_goal_id = None
        self._known_cells = None
        self._last_map_update_at = self._last_map_progress_at = None
        self._last_map = self._map_at_arrival = None
        self._awaiting_map = False
        self._corridor_end_goal_id = None
        self._opening = None
        self.observed_openings.clear()
        self.state = "selecting"
        self.reason = None

    # Suspend selection and request cancellation if a goal is active.
    def pause(self, reason: str = "user_paused") -> ExplorationAction:
        return self._halt("paused", reason)

    # Leave the current route and ask for a new corridor candidate.
    def reselect(self) -> ExplorationAction:
        return self._halt("selecting", "corridor_replan")

    # End the task and withdraw any active goal.
    def stop(self) -> ExplorationAction:
        return self._halt("idle", "user_stopped")

    # Restart selection after a pause using the current clock.
    def resume(self, now: float) -> None:
        self._check_time(now)
        if self.state != "paused":
            raise RuntimeError("Only a paused exploration can resume")
        self.state = "selecting"
        self.reason = None
        self._last_map_progress_at = now
        self._last_map_update_at = now
        self._awaiting_map = False
        self._map_at_arrival = None

    # Use sensor health, map progress and goal timeouts to decide the next action.
    def step(self, grid: OccupancyGrid | None, robot: Point | None, now: float,
             *, emergency_stop: bool = False, battery_low: bool = False,
             previous_goal: Point | None = None, opening_visible=None,
             select_goal=None) -> ExplorationAction:
        self._check_time(now)
        if self.state in ("idle", "paused", "complete", "exhausted", "cancelling"):
            return ExplorationAction()
        if emergency_stop:
            return self._halt("paused", "emergency_stop")
        if battery_low:
            return self._halt("paused", "battery_low")
        if robot is None or not all(math.isfinite(v) for v in robot):
            return self._halt("paused", "localization_lost")
        corridor = self.planner.corridor is not None
        if grid is None:
            if self.active_goal is not None or (corridor and self._awaiting_map):
                return self._halt("paused", "map_lost")
            return ExplorationAction(reason="waiting_for_map")

        grown = False
        if corridor:
            # Each received ROS map has a new grid object, even with unchanged cells.
            if grid is not self._last_map:
                if grid != self._last_map:
                    self._last_map_progress_at = now
                self._last_map = grid
                self._last_map_update_at = now
            if now - self._last_map_update_at >= self.map_stall_timeout_s:
                return self._halt("paused", "map_stalled")
        else:
            known = sum(value != -1 for value in grid.data)
            grown = self._known_cells is not None and known > self._known_cells
            if self._known_cells is None or known != self._known_cells:
                self._known_cells = known
                self._last_map_progress_at = now

        if self._awaiting_map:
            if corridor and self._map_at_arrival is None:
                self._map_at_arrival = grid
            updated = grid is not self._map_at_arrival if corridor else grown
            if updated:
                self._awaiting_map = False
                self._map_at_arrival = None
                self.reason = None
            elif not corridor and self._stalled(now):
                return self._halt("paused", "map_stalled")
            else:
                waiting = "waiting_for_map_update" if corridor else "waiting_for_map_growth"
                if corridor:
                    self.reason = waiting
                return ExplorationAction(reason=waiting)

        if self.active_goal is not None:
            observing_end = self.active_goal_id == self._corridor_end_goal_id or self._opening is not None
            if self._goal_started_at is not None and now - self._goal_started_at >= self.goal_timeout_s:
                return self._halt("paused" if observing_end else "selecting", "goal_timeout")
            if not observing_end and self._stalled(now):
                return self._halt("paused", "map_stalled")
            return ExplorationAction(reason="waiting_for_navigation")

        if select_goal is None:
            selected = self.planner.select(grid, robot,
                                           observe_corridor_end=self._corridor_end_goal_id is None,
                                           observed_openings=tuple(self.observed_openings),
                                           opening_only=previous_goal is not None,
                                           previous_goal=previous_goal, opening_visible=opening_visible)
        else:
            selected = select_goal(grid, robot)
            if selected is None:
                if self._stalled(now):
                    return self._halt("paused", "map_stalled")
                return ExplorationAction(reason="planning_frontier")
        if selected.status == "no_reachable_frontier":
            self.state = "complete"
            self.reason = selected.status
            return ExplorationAction(reason=selected.status)
        if selected.status == "no_eligible_goal":
            self.state = "exhausted"
            self.reason = selected.status
            return ExplorationAction(reason=selected.status)
        if selected.position is None:
            return self._halt("paused", selected.status)
        if selected.status in ("ready", "frontier_approach") and self._stalled(now):
            return self._halt("paused", "map_stalled")

        goal_id = self._next_goal_id
        self._next_goal_id += 1
        self.active_goal_id = goal_id
        self.active_goal = selected.position
        self._goal_started_at = now
        self.state = "goal_in_flight"
        self.reason = selected.status if selected.status != "ready" else None
        self._opening = selected.opening
        if selected.status == "corridor_end_observation":
            self._corridor_end_goal_id = goal_id
        return ExplorationAction("send_goal", goal_id, selected.position)

    # Update goal history and search state when navigation finishes.
    def on_navigation_result(self, goal_id: int, outcome: str) -> None:
        if goal_id != self.active_goal_id or self.state not in ("goal_in_flight", "cancelling"):
            raise ValueError("Navigation result does not match the active goal")
        if outcome not in ("succeeded", "failed", "rejected", "cancelled"):
            raise ValueError("Invalid navigation outcome")
        if self.state == "cancelling":
            if self._cancel_reason in ("goal_timeout", "corridor_replan") and outcome != "succeeded":
                self.planner.report_failure(self.active_goal)
            self.state = self._after_cancel
            self.reason = self._cancel_reason
            self._after_cancel = None
            self._cancel_reason = None
        elif outcome == "succeeded":
            self.state = "selecting"
            self._awaiting_map = self.reason != "frontier_approach"
            self.reason = None
            if self._opening is not None:
                self.observed_openings.append(self._opening)
        elif outcome == "cancelled":
            self.state = "paused"
            self.reason = "navigation_cancelled"
        else:
            self.planner.report_failure(self.active_goal)
            if goal_id == self._corridor_end_goal_id:
                self.state = "paused"
                self.reason = "corridor_end_unreachable"
            else:
                self.state = "selecting"
                self.reason = outcome
        self.active_goal = None
        self.active_goal_id = None
        self._goal_started_at = None
        self._opening = None

    # Defer the requested state change until an active goal finishes cancelling.
    def _halt(self, target_state: str, reason: str) -> ExplorationAction:
        if self.state == "cancelling":
            if target_state == "idle":
                self._after_cancel = "idle"
                self._cancel_reason = reason
                self.reason = reason
            return ExplorationAction(reason="waiting_for_cancellation")
        if self.active_goal is not None:
            self._after_cancel = target_state
            self._cancel_reason = reason
            self.state = "cancelling"
            self.reason = reason
            return ExplorationAction("cancel_goal", self.active_goal_id, self.active_goal, reason)
        self.state = target_state
        self.reason = reason
        return ExplorationAction(reason=reason)

    # Detect a lack of map progress over the configured interval.
    def _stalled(self, now: float) -> bool:
        return (self._last_map_progress_at is not None and
                now - self._last_map_progress_at >= self.map_stall_timeout_s)

    # Reject invalid clock values before calculating elapsed time.
    @staticmethod
    def _check_time(now: float) -> None:
        if not math.isfinite(now):
            raise ValueError("Time must be finite")
