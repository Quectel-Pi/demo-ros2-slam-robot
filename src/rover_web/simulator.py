# Provide a virtual rover for exercising the UI without a board connection.
"""Local map and motion simulation for exercising the Web API."""

from __future__ import annotations

from collections import deque
from datetime import datetime
import math
from pathlib import Path
import time

from frontier_exploration import FrontierPlanner, OccupancyGrid
from rover_control import CommandArbiter, Controller, DriveConfig
from rover_control.control import ZERO


# Exercise mapping, motion and task transitions using a virtual grid.
class Simulation:
    # Set up the simulated world, robot and initial task state.
    def __init__(self, clock=time.monotonic) -> None:
        config = DriveConfig.load(Path(__file__).resolve().parents[2] / "config.json")
        if config.hardware_enabled:
            raise RuntimeError("Web simulation requires hardware_enabled=false")
        self.clock = clock
        self.started_at = clock()
        self.last_tick = self.started_at
        self.arbiter = CommandArbiter(Controller(config))
        self.width, self.height = 46, 34
        self.map = [0] * (self.width * self.height)
        for y in range(self.height):
            for x in range(self.width):
                if x in (0, self.width - 1) or y in (0, self.height - 1):
                    self.map[self._index(x, y)] = 100
                elif x >= 32 and 2 <= y <= 16:
                    self.map[self._index(x, y)] = -1
        for y in range(4, 15):
            if y < 9 or y > 11:
                self.map[self._index(22, y)] = 100
        for x in range(7, 28):
            if x < 17 or x > 20:
                self.map[self._index(x, 25)] = 100
        for x in range(31, 41):
            if x < 35 or x > 37:
                self.map[self._index(x, 21)] = 100
        for y in range(5, 10):
            self.map[self._index(9, y)] = 100
        for x in range(5, 10):
            self.map[self._index(x, 9)] = 100

        self.x, self.y, self.theta = 13.5, 18.5, 0.0
        self.mode = "standby"
        self.explore_state = "Idle"
        self.control: str | None = None
        self.target: tuple[float, float] | None = None
        self.path: list[tuple[float, float]] = []
        self.events: list[dict[str, str]] = []
        self.planner = FrontierPlanner(min_frontier_cells=1, min_goal_distance_m=0.13)
        self._log("simulationReady")

    # Convert column and row to a flat array index.
    def _index(self, x: int, y: int) -> int:
        return y * self.width + x

    # Check whether a simulated cell can be traversed.
    def _free(self, x: int, y: int) -> bool:
        return 0 <= x < self.width and 0 <= y < self.height and self.map[self._index(x, y)] == 0

    # Add an event to the simulator history.
    def _log(self, key: str) -> None:
        self.events.insert(0, {"time": datetime.now().strftime("%H:%M"), "key": key})
        del self.events[6:]

    # Find a route through connected free cells.
    def _route(self, target: tuple[float, float]) -> list[tuple[float, float]] | None:
        start = (int(self.x), int(self.y))
        finish = (int(target[0]), int(target[1]))
        if not self._free(*start) or not self._free(*finish):
            return None
        queue = deque((start,))
        previous = {start: None}
        while queue and finish not in previous:
            x, y = queue.popleft()
            for cell in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)):
                if self._free(*cell) and cell not in previous:
                    previous[cell] = (x, y)
                    queue.append(cell)
        if finish not in previous:
            return None
        path = []
        cell = finish
        while cell != start:
            path.append((cell[0] + 0.5, cell[1] + 0.5))
            cell = previous[cell]
        return list(reversed(path))

    # Ask the frontier planner for a target and find a simulated route to it.
    def _frontier(self) -> tuple[tuple[float, float], list[tuple[float, float]]] | None:
        grid = OccupancyGrid(self.width, self.height, 0.1, 0.0, 0.0, tuple(self.map))
        selected = self.planner.select(grid, (self.x * 0.1, self.y * 0.1))
        if selected.status != "ready":
            return None
        target = (selected.cell[0] + 0.5, selected.cell[1] + 0.5)
        route = self._route(target)
        return (target, route) if route else None

    # Choose the next simulated exploration destination.
    def _next_frontier(self, now: float) -> None:
        selected = self._frontier()
        if selected is None:
            if self.arbiter.owner == "exploration":
                self.arbiter.release_autonomy("exploration", now)
            self.mode = "standby"
            self.explore_state = "Complete"
            self.target = None
            self.path = []
            self._log("noFrontiers")
            return
        self.target, self.path = selected
        self._log("frontierSelected")

    # Handle reaching the selected destination.
    def _arrive(self, now: float) -> None:
        self.path = []
        if self.mode == "explore":
            for y in range(max(1, int(self.y) - 3), min(self.height - 1, int(self.y) + 4)):
                for x in range(max(1, int(self.x) - 3), min(self.width - 1, int(self.x) + 4)):
                    if self.map[self._index(x, y)] == -1 and math.hypot(x + 0.5 - self.x, y + 0.5 - self.y) <= 3:
                        self.map[self._index(x, y)] = 0
            self._log("frontierReached")
            self._next_frontier(now)
        else:
            self.arbiter.release_autonomy("navigation", now)
            self.mode = "standby"
            self.target = None
            self._log("targetReached")

    # Advance simulated movement and map discovery with elapsed time.
    def _tick(self, now: float) -> None:
        dt = min(max(now - self.last_tick, 0.0), 0.2)
        self.last_tick = now
        duties = self.arbiter.output(now)
        if self.mode == "manual":
            if self.arbiter.owner != "manual" or duties == ZERO:
                self.mode = "standby"
                self.control = None
                return
            speed = 3.0 * dt
            forward_x, forward_y = math.sin(self.theta), -math.cos(self.theta)
            left_x, left_y = -math.cos(self.theta), -math.sin(self.theta)
            dx = dy = 0.0
            if self.control == "forward":
                dx, dy = forward_x * speed, forward_y * speed
            elif self.control == "backward":
                dx, dy = -forward_x * speed, -forward_y * speed
            elif self.control == "left":
                dx, dy = left_x * speed, left_y * speed
            elif self.control == "right":
                dx, dy = -left_x * speed, -left_y * speed
            elif self.control == "rotate-left":
                self.theta -= 1.4 * dt
            elif self.control == "rotate-right":
                self.theta += 1.4 * dt
            if self._free(int(self.x + dx), int(self.y + dy)):
                self.x += dx
                self.y += dy
        elif self.mode in ("navigate", "explore") and self.path:
            next_x, next_y = self.path[0]
            distance = math.hypot(next_x - self.x, next_y - self.y)
            step = min(distance, 2.8 * dt)
            if distance:
                self.x += (next_x - self.x) * step / distance
                self.y += (next_y - self.y) * step / distance
            if distance <= step + 0.01:
                self.x, self.y = self.path.pop(0)
                if not self.path:
                    self._arrive(now)

    # Return the virtual map and task state for the page.
    def snapshot(self) -> dict:
        now = self.clock()
        self._tick(now)
        return {
            "source": "simulation", "mode": self.mode,
            "estop": self.arbiter.owner == "emergency",
            "explore_state": self.explore_state, "control": self.control,
            "pose": {"x": self.x, "y": self.y, "theta": self.theta},
            "target": {"x": self.target[0], "y": self.target[1]} if self.target else None,
            "path": [{"x": x, "y": y} for x, y in self.path],
            "map": self.map, "uptime_seconds": int(now - self.started_at),
            "events": self.events,
        }

    # Interpret browser actions and update the simulated task.
    def apply(self, action: str, *, control: str | None = None,
              x: float | None = None, y: float | None = None) -> dict:
        now = self.clock()
        self._tick(now)
        if self.arbiter.owner == "emergency" and action not in ("reset", "estop"):
            raise RuntimeError("Emergency stop is active")
        if action == "estop":
            self.arbiter.emergency_stop()
            if self.arbiter.pending_cancel_owner:
                self.arbiter.release_autonomy(self.arbiter.pending_cancel_owner, now)
            self.path = []
            self.control = None
            self.mode = "emergency"
            if self.explore_state == "Running":
                self.explore_state = "Paused"
            self._log("emergencyActivated")
        elif action == "reset":
            self.arbiter.reset_emergency_stop()
            self.mode = "standby"
            self._log("emergencyReset")
        elif action == "manual":
            velocities = {
                "forward": (0.1, 0, 0), "backward": (-0.1, 0, 0),
                "left": (0, 0.1, 0), "right": (0, -0.1, 0),
                "rotate-left": (0, 0, 0.3), "rotate-right": (0, 0, -0.3),
            }
            if control not in velocities or self.mode in ("navigate", "explore", "paused"):
                raise RuntimeError("Manual control is unavailable")
            self.arbiter.command_manual(*velocities[control], now)
            self.control = control
            self.mode = "manual"
        elif action == "stop":
            if self.arbiter.owner == "manual":
                self.arbiter.stop_manual(now)
            elif self.arbiter.owner in ("navigation", "exploration"):
                self.arbiter.release_autonomy(self.arbiter.owner, now)
            self.mode = "standby"
            self.explore_state = "Idle"
            self.control = None
            self.target = None
            self.path = []
            self._log("motionStopped")
        elif action == "target":
            if self.mode not in ("standby", "manual") or x is None or y is None or not all(math.isfinite(v) for v in (x, y)) or not self._free(int(x), int(y)):
                raise ValueError("Select a free cell while the rover is idle")
            self.target = (int(x) + 0.5, int(y) + 0.5)
            self._log("destinationSelected")
        elif action == "navigate":
            if self.mode != "standby" or self.target is None:
                raise RuntimeError("Navigation is unavailable")
            route = self._route(self.target)
            if route is None:
                raise ValueError("No free path to the selected target")
            if not route:
                self.target = None
                self._log("alreadyAtTarget")
            else:
                self.arbiter.claim_autonomy("navigation", now)
                self.path = route
                self.mode = "navigate"
                self._log("navigationStarted")
        elif action == "cancel":
            if self.mode != "navigate":
                raise RuntimeError("Navigation is not active")
            self.arbiter.release_autonomy("navigation", now)
            self.mode = "standby"
            self.path = []
            self.target = None
            self._log("navigationCancelled")
        elif action == "explore_start":
            if self.mode not in ("standby", "paused"):
                raise RuntimeError("Exploration is unavailable")
            if self.mode == "paused" and self.target and self.path:
                self.arbiter.claim_autonomy("exploration", now)
                self._log("explorationResumed")
            else:
                selected = self._frontier()
                if selected is None:
                    self.mode = "standby"
                    self.explore_state = "Complete"
                    self.target = None
                    self.path = []
                    self._log("noFrontiers")
                    return self.snapshot()
                self.arbiter.claim_autonomy("exploration", now)
                self.target, self.path = selected
                self._log("explorationStarted")
                self._log("frontierSelected")
            self.mode = "explore"
            self.explore_state = "Running"
        elif action == "explore_pause":
            if self.mode != "explore":
                raise RuntimeError("Exploration is not active")
            self.arbiter.release_autonomy("exploration", now)
            self.mode = "paused"
            self.explore_state = "Paused"
            self._log("explorationPaused")
        elif action == "explore_stop":
            if self.mode not in ("explore", "paused"):
                raise RuntimeError("Exploration is not active")
            if self.mode == "explore":
                self.arbiter.release_autonomy("exploration", now)
            self.mode = "standby"
            self.explore_state = "Idle"
            self.target = None
            self.path = []
            self._log("explorationStopped")
        else:
            raise ValueError("Unknown command")
        return self.snapshot()
