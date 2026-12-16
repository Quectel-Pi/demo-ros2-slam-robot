# Coordinate background planning, goal execution and the return sequence.
"""Dispatch Frontier selections through the Nav2 action bridge."""

from __future__ import annotations

from concurrent.futures import ProcessPoolExecutor, ThreadPoolExecutor
from copy import copy
import math
from multiprocessing import get_context
from pathlib import Path
import shutil
from tempfile import mkdtemp
from threading import Event, Lock
import time

from frontier_exploration import CorridorBounds, ExplorationSession, FrontierPlanner, GoalSelection

from .ros_adapter import RosStateAdapter
from .operator_maps import OperatorMaps
from .ros_map_save import save_trinary_map
from .ros_operator import MAX_LINEAR


ACTIVE_NAVIGATION = ("requested", "accepted", "executing", "cancel_requested")
TERMINAL_NAVIGATION = ("succeeded", "failed", "rejected", "cancelled")
RETURN_TOLERANCE_M = 0.20
RETURN_SETTLE_TOLERANCE_M = 0.30
STOP_DWELL_S = 0.5
EXPLORATION_TRAVEL_RESERVE_S = 10.0


# Connect frontier selection, Nav2 execution and exploration completion.
class RosExplorationBridge:
    # Set up the task state, planning workers and optional corridor checks.
    def __init__(self, adapter: RosStateAdapter, navigation, clock=time.monotonic,
                 *, corridor: CorridorBounds | None = None, release_policy=None,
                 stationary_since=None, map_directory: Path | None = None,
                 precheck_only: bool = False, live_trial: bool = False,
                 cancellation_logger=None, opening_observer=None, save_graph=None,
                 path_length=None, selection_ready=None, frontier_tree: str | None = None) -> None:
        if precheck_only and release_policy is None:
            raise ValueError("Precheck only requires the corridor safety policy")
        self.adapter = adapter
        self.navigation = navigation
        self.clock = clock
        self.release_policy = release_policy
        self.precheck_only = precheck_only
        self.live_trial = live_trial
        self.session = ExplorationSession(FrontierPlanner(corridor=corridor, require_closed_end=live_trial))
        self._lock = Lock()
        self._navigation_goal_id: int | None = None
        self._exploration_goal_id: int | None = None
        self._cancellation_logger = cancellation_logger
        self._last_cancellation = None
        self._home = None
        self._explored = False
        self._return_status = self._return_reason = self._return_until = self._settle_at = None
        self._stationary_since = stationary_since
        self._opening_observer = opening_observer
        self._replan_from = None
        self._map_directory = map_directory
        self._save_graph = save_graph
        self._worker = ThreadPoolExecutor(max_workers=1) if map_directory is not None else None
        self._save = self._staging = self._saved_map = None
        self._path_length = path_length
        self._selection_ready = selection_ready
        self._frontier_tree = frontier_tree
        self._selection_worker = ThreadPoolExecutor(max_workers=1) if path_length is not None else None
        self._frontier_worker = (ProcessPoolExecutor(max_workers=1, mp_context=get_context("spawn"))
                                 if path_length is not None else None)
        self._selection = None
        self._selection_start = None
        self._selection_grid = None
        self._selection_cancelled = Event()
        self._path_budget_m = MAX_LINEAR * (
            min(self.session.goal_timeout_s, self.session.map_stall_timeout_s) - EXPLORATION_TRAVEL_RESERVE_S)

    # Start an exploration run through the configured readiness checks.
    def start(self) -> dict:
        with self._lock:
            if self.precheck_only:
                raise RuntimeError("Precheck only: motion release is disabled")
            if self.release_policy is not None:
                raise RuntimeError("Run Precheck and select Allow release")
            self._start()
            return self._state()

    # Handle operator approval and controls for a bounded corridor trial.
    def corridor_control(self, action: str, client_id: str, revision: int | None) -> dict:
        with self._lock:
            if self.precheck_only and action != "precheck":
                raise RuntimeError("Precheck only: motion release is disabled")
            if action == "confirm_detour":
                self.release_policy.confirm(client_id, revision)
            else:
                grid, _, navigation = self.adapter.planning_state()
                if (self.session.state in ("selecting", "goal_in_flight", "cancelling") or
                        navigation["status"] in ACTIVE_NAVIGATION or self._return_active() or self._save):
                    raise RuntimeError("Exploration or navigation is already active")
                pose = self.adapter.robot_pose()
                ready = grid is not None and pose is not None and self.navigation.server_ready()
                if ready and self.live_trial:
                    still_since = self._stationary_since()
                    ready = still_since is not None and self.clock() - still_since >= STOP_DWELL_S
                if action == "precheck":
                    self.release_policy.precheck(client_id, ready)
                else:
                    self.release_policy.release(client_id, ready)
                    self._home = pose
                    self._explored = False
                    self._return_status = self._return_reason = self._saved_map = None
                    self._last_cancellation = None
                    self._start()
            return self._state()

    # Initialize exploration from the current map and robot state.
    def _start(self) -> None:
        _, _, navigation = self.adapter.planning_state()
        if navigation["status"] in ACTIVE_NAVIGATION:
            raise RuntimeError("Navigation is already active")
        if self.release_policy is None:
            self._last_cancellation = None
        if self.session.state == "paused":
            if self.release_policy is None:
                self.session.resume(self.clock())
                return
            self.session.stop()
        self.session.start(self.clock())

    # Suspend exploration and handle a goal that may still be running.
    def pause(self, reason: str = "user_paused") -> dict:
        with self._lock:
            if self._return_active():
                self._abort_return(reason)
                return self._state()
            if self.release_policy is not None:
                self.release_policy.disarm()
            self._replan_from = None
            if self.session.state in ("idle", "complete", "exhausted"):
                raise RuntimeError("Exploration is not active")
            action = self.session.pause(reason)
            self._apply(action)
            self._selection_cancelled.set()
            return self._state()

    # End exploration and cancel outstanding navigation as needed.
    def stop(self) -> dict:
        with self._lock:
            if self._return_active():
                self._abort_return("user_stopped")
                return self._state()
            if self.release_policy is not None:
                self.release_policy.disarm()
            self._replan_from = None
            self._apply(self.session.stop())
            self._selection_cancelled.set()
            return self._state()

    # Advance selection, navigation or the return sequence from current observations.
    def tick(self) -> None:
        with self._lock:
            grid, point, navigation = self.adapter.planning_state(latest_map=self.session.planner.corridor is not None)
            policy = self.release_policy
            gate = policy.snapshot() if policy is not None else {}
            fault = gate.get("fault")
            if self._return_active():
                self._tick_return(navigation, point, fault, grid)
                return
            if self._save is not None and self._save.done():
                self._discard_staged_map()
            if self._return_status is not None:
                return
            if fault and self.session.state in ("selecting", "goal_in_flight"):
                self._apply(self.session.pause(fault))
            if (self._navigation_goal_id is not None and self._navigation_goal_id == navigation["goal_id"] and
                    navigation["status"] in TERMINAL_NAVIGATION):
                if (policy is None and navigation["status"] == "cancelled"
                        and self.session.state != "cancelling"):
                    self._record_cancellation("navigation_cancelled", source="Nav2 result")
                replacing = (self._replan_from is not None and not fault and
                             navigation["status"] == "cancelled" and
                             self.session.reason == "corridor_replan")
                if policy is not None and not replacing:
                    policy.end_goal(navigation["status"] == "succeeded")
                    self._explored |= navigation["status"] == "succeeded" and not fault
                self.session.on_navigation_result(self._exploration_goal_id,
                                                  navigation["status"])
                self._navigation_goal_id = None
                self._exploration_goal_id = None
                if not replacing:
                    self._replan_from = None
                if policy is not None and not replacing and policy.snapshot()["phase"] != "released":
                    if self.session.state == "selecting":
                        self.session.pause(fault or "corridor_goal_ended")
            if fault:
                return
            if self._replan_from is not None and self.session.state == "selecting":
                previous_goal, self._replan_from = self._replan_from, None
                action = self.session.step(grid, point, self.clock(), previous_goal=previous_goal,
                                           opening_visible=self._opening_observer(grid))
                if action.kind == "send_goal":
                    self._apply(action, replacement=True)
                else:
                    policy.disarm()
                    self.session.pause(action.reason or "no_safe_opening")
                return
            if (gate.get("phase") == "hold" and self.session.state == "goal_in_flight" and
                    self._opening_observer is not None and self._stationary_since is not None):
                still_since = self._stationary_since()
                if still_since is not None and self.clock() - still_since >= STOP_DWELL_S:
                    visible = self._opening_observer(grid)
                    if visible is not None:
                        alternative = self.session.planner.select(
                            grid, point, opening_only=True, previous_goal=self.session.active_goal,
                            observed_openings=tuple(self.session.observed_openings), opening_visible=visible)
                        if alternative.position is not None and policy.prepare_replan():
                            self._replan_from = self.session.active_goal
                            self._apply(self.session.reselect())
                            return
            if self.session.state == "selecting" and self._selection_ready is not None:
                if not self._selection_ready():
                    self.session.reason = "waiting_for_navigation_inputs"
                    return
                if self.session.reason == "waiting_for_navigation_inputs":
                    self.session.reason = None
            action = self.session.step(grid, point, self.clock(),
                                       select_goal=self._select_standard if self._selection_worker else None)
            if self.session.state != "selecting":
                self._selection_cancelled.set()
            if policy is not None and action.kind == "cancel_goal":
                policy.disarm()
            if (policy is not None and self.session.state == "complete" and self._explored
                    and self._worker is not None):
                self._begin_return()
                return
            if policy is not None and self.session.state in ("paused", "complete", "exhausted"):
                if policy.snapshot()["phase"] in ("released", "hold", "awaiting_confirmation", "detour"):
                    policy.disarm()
                if self.session.state == "complete" and not self._explored:
                    self._return_status, self._return_reason = "aborted", "no_exploration_goal_reached"
            self._apply(action)

    # Launch candidate evaluation in the background and validate completed work.
    def _select_standard(self, grid, point) -> GoalSelection | None:
        if self._selection is not None:
            if not self._selection.done():
                return None
            # The rover and map may have changed during planning. Recheck the start and destination.
            selection, self._selection = self._selection, None
            if (not self._selection_cancelled.is_set()
                    and math.dist(point, self._selection_start) <= self.session.planner.min_goal_distance_m / 2):
                try:
                    selected = selection.result()
                except (RuntimeError, TimeoutError):
                    return GoalSelection("nav2_unavailable")
                if selected.position is None:
                    if (selected.status not in ("no_reachable_frontier", "no_eligible_goal")
                            or grid == self._selection_grid):
                        return selected
                else:
                    cell = grid.to_cell(selected.position)
                    if grid.contains(cell) and grid.value(cell) == 0:
                        return selected

        self._selection_start = point
        self._selection_grid = grid
        self._selection_cancelled = cancelled = Event()
        planner = copy(self.session.planner)
        planner.failed_goals = planner.failed_goals.copy()

        # Ask Nav2 for route lengths until a ranked candidate fits the travel budget.
        def select_goal():
            candidates = self._frontier_worker.submit(
                planner.ranked_navigation_goals, grid, point, self._path_budget_m).result()
            for candidate in candidates:
                if cancelled.is_set():
                    return GoalSelection("selection_cancelled")
                if candidate.status not in ("ready", "frontier_approach"):
                    return candidate
                length = self._path_length(point, candidate.position, cancelled)
                if length is not None and length <= self._path_budget_m:
                    return candidate

        self._selection = self._selection_worker.submit(select_goal)
        return None

    # Check whether completion is still handling the return or map save.
    def _return_active(self) -> bool:
        return self._return_status in ("returning", "settling", "saving", "cancelling")

    # Prepare the return to the recorded starting position.
    def _begin_return(self) -> None:
        self._return_status = "returning"
        self._return_until = self.clock() + self.session.goal_timeout_s
        try:
            if not self.navigation.server_ready():
                raise RuntimeError("Nav2 action server is unavailable")
            self.release_policy.begin_goal(returning=True)
            home_x, home_y, _ = self._home
            pose = self.adapter.robot_pose()
            if pose is None:
                raise RuntimeError("Localization is unavailable")
            return_yaw = (math.atan2(home_y - pose[1], home_x - pose[0])
                          if math.dist(pose[:2], (home_x, home_y)) > RETURN_TOLERANCE_M else pose[2])
            self._navigation_goal_id = self.navigation.navigate(home_x, home_y, yaw=return_yaw)
        except (RuntimeError, ValueError):
            self._abort_return("return_goal_rejected")

    # End the return sequence with a reason and clean up staged work.
    def _abort_return(self, reason: str) -> None:
        if self._return_status == "cancelling":
            return
        if self.release_policy.snapshot()["phase"] != "fault":
            self.release_policy.disarm()
        self._return_reason = reason
        if self._navigation_goal_id is not None:
            self._return_status = "cancelling"
            self._cancel_navigation(reason)
        else:
            self._return_status = "aborted"

    # Monitor the return goal, settling period and map save.
    def _tick_return(self, navigation: dict, point, fault: str | None, grid=None) -> None:
        now = self.clock()
        if fault or point is None:
            self._abort_return(fault or "localization_lost")
        elif now >= self._return_until:
            self._abort_return("return_timeout")
        if self._return_status in ("returning", "cancelling"):
            if (navigation["goal_id"] != self._navigation_goal_id or
                    navigation["status"] not in TERMINAL_NAVIGATION):
                return
            self._navigation_goal_id = None
            succeeded = self._return_status == "returning" and navigation["status"] == "succeeded"
            self.release_policy.end_goal(succeeded)
            if not succeeded:
                self._abort_return("return_navigation_" + navigation["status"])
                self._return_status = "aborted"
                return
            self._return_status, self._settle_at = "settling", now
            self._return_until = now + 5.0
        if self._return_status not in ("settling", "saving"):
            return
        tolerance = RETURN_SETTLE_TOLERANCE_M if self._return_status == "settling" else RETURN_TOLERANCE_M
        if math.dist(point, self._home[:2]) > tolerance:
            self._abort_return("outside_return_tolerance")
            return
        still_since = self._stationary_since()
        if self._return_status == "settling":
            if still_since is None or now - max(still_since, self._settle_at) < STOP_DWELL_S:
                return
            if self._save_graph is not None and grid is None:
                self._abort_return("map_unavailable")
                return
            try:
                self._map_directory.mkdir(parents=True, exist_ok=True)
                self._staging = Path(mkdtemp(prefix=".corridor_", dir=self._map_directory))
            except OSError:
                self._abort_return("map_save_failed")
                return
            if self._save_graph is None:
                self._save = self._worker.submit(save_trinary_map, self._staging)
            else:
                self._save = self._worker.submit(OperatorMaps.write_map, self._staging, grid,
                                                 save_graph=self._save_graph)
            self._return_status, self._return_until, self._saving_at = "saving", now + 30.0, now
        elif still_since is None or still_since > self._saving_at:
            self._abort_return("stationary_feedback_lost")
        elif self._save.done():
            try:
                result = self._save.result()
                if self._save_graph is None and not result["ok"]:
                    raise OSError("Nav2 map saver failed")
                directory = self._staging.with_name(self._staging.name[1:])
                self._staging.chmod(0o755)
                self._staging.rename(directory)
            except (OSError, RuntimeError):
                self._abort_return("map_save_failed")
            else:
                self._saved_map = {suffix: str(directory / f"map.{suffix}") for suffix in ("yaml", "pgm")}
                self.release_policy.disarm()
                self._return_status = "complete"
            self._discard_staged_map()

    # Remove an unfinished map prepared during completion.
    def _discard_staged_map(self) -> None:
        shutil.rmtree(self._staging, ignore_errors=True)
        self._save = self._staging = None

    # Stop outstanding selection work and release worker resources.
    def close(self) -> None:
        if self._selection_worker is not None:
            self._selection_cancelled.set()
            self._selection_worker.shutdown()
            self._frontier_worker.shutdown()
        if self._worker is not None:
            self._worker.shutdown()
            if self._staging is not None:
                self._discard_staged_map()

    # Provide exploration progress and the current reason to the browser.
    def snapshot(self) -> dict:
        with self._lock:
            return self._state()

    # Treat a paused session or an unfinished return as an existing exploration task.
    def is_active(self) -> bool:
        with self._lock:
            return self._return_active() or self.session.state not in ("idle", "complete", "exhausted")

    # Include unfinished background work when checking for a busy operation.
    def has_running_task(self) -> bool | None:
        if not self._lock.acquire(blocking=False):
            return None
        try:
            return (self._return_active() or self._save is not None
                    or self.session.state in ("selecting", "goal_in_flight", "cancelling"))
        finally:
            self._lock.release()

    # Build a status view from the current session and return phase.
    def _state(self) -> dict:
        target = self.session.active_goal
        state = {"status": self.session.state, "reason": self.session.reason,
                 "target": None if target is None else {"x": target[0], "y": target[1]}}
        if self._return_status is not None:
            state.update(status=self._return_status, reason=self._return_reason, saved_map=self._saved_map)
            if self._return_active():
                state["target"] = {"x": self._home[0], "y": self._home[1]}
        if self.release_policy is not None:
            state["corridor"] = self.release_policy.snapshot()
        if self._last_cancellation is not None:
            state["last_cancellation"] = dict(self._last_cancellation)
        return state

    # Translate the session's next action into a goal or cancellation.
    def _apply(self, action, *, replacement: bool = False) -> None:
        if action.kind == "cancel_goal":
            self._cancel_navigation(action.reason)
        elif action.kind == "send_goal":
            try:
                if ((self.release_policy is not None or self._selection_worker is not None)
                        and not self.navigation.server_ready()):
                    raise RuntimeError("Nav2 action server is unavailable")
                if self.release_policy is not None:
                    self.release_policy.begin_goal(replacement_goal=action.position if replacement else None)
                pose = self.adapter.robot_pose()
                yaw = pose[2] if pose is not None else 0.0
                options = {"behavior_tree": self._frontier_tree} if self._frontier_tree is not None else {}
                self._navigation_goal_id = self.navigation.navigate(*action.position, yaw=yaw, **options)
                self._exploration_goal_id = action.goal_id
            except (RuntimeError, ValueError) as exc:
                self.session.on_navigation_result(action.goal_id, "rejected")
                if self.release_policy is not None:
                    self.release_policy.disarm()
                    self.session.pause("corridor_goal_rejected")
                elif isinstance(exc, RuntimeError):
                    self.session.pause("nav2_unavailable")
        elif (self.release_policy is None and action.reason is not None
              and self.session.state in ("paused", "idle")):
            self._record_cancellation(action.reason, source="exploration")

    # Withdraw the active Nav2 request while tracking cancellation.
    def _cancel_navigation(self, reason: str | None) -> None:
        self._record_cancellation(reason, source="exploration")
        try:
            self.navigation.cancel()
        except RuntimeError:
            pass

    # Keep the cancellation outcome for subsequent task updates.
    def _record_cancellation(self, reason: str | None, *, source: str) -> None:
        self._last_cancellation = {"reason": reason, "goal_id": self._navigation_goal_id}
        message = f"Exploration cancellation: source={source} goal={self._navigation_goal_id} reason={reason}"
        if self.release_policy is not None:
            gate = self.release_policy.snapshot()
            self._last_cancellation.update(phase=gate["phase"], fault=gate["fault"])
            message = (f"Corridor navigation cancellation: goal={self._navigation_goal_id} "
                       f"reason={reason} gate_phase={gate['phase']} gate_fault={gate['fault']}")
        if self._cancellation_logger is not None:
            self._cancellation_logger(message)
