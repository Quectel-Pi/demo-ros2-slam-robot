# Convert map geometry into reachable exploration goals for the session to evaluate.
"""Select reachable free cells bordering unknown space in a 2D grid."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from itertools import combinations
import math
from typing import Callable, Iterable, Iterator

Cell = tuple[int, int]
Point = tuple[float, float]
NEIGHBORS_4 = ((1, 0), (-1, 0), (0, 1), (0, -1))
NEIGHBORS_8 = NEIGHBORS_4 + ((1, 1), (1, -1), (-1, 1), (-1, -1))


# Store a row-major grid with the origin and scale needed to convert between cells and metres.
@dataclass(frozen=True)
class OccupancyGrid:
    width: int
    height: int
    resolution: float
    origin_x: float
    origin_y: float
    data: tuple[int, ...]
    origin_yaw: float = 0.0

    # Reject inconsistent grid dimensions or geometry before indexing the data.
    def __post_init__(self) -> None:
        if self.width <= 0 or self.height <= 0 or len(self.data) != self.width * self.height:
            raise ValueError("Grid dimensions and data length must agree")
        if not all(math.isfinite(v) for v in (self.resolution, self.origin_x,
                                               self.origin_y, self.origin_yaw)) or self.resolution <= 0:
            raise ValueError("Grid resolution and origin must be finite")
        if min(self.data) < -1 or max(self.data) > 100:
            raise ValueError("Occupancy values must be -1 or 0..100")

    # Check bounds before looking up a cell, including negative coordinates.
    def contains(self, cell: Cell) -> bool:
        return 0 <= cell[0] < self.width and 0 <= cell[1] < self.height

    # Read one occupancy value from the flattened grid.
    def value(self, cell: Cell) -> int:
        return self.data[cell[1] * self.width + cell[0]]

    # Yield only adjacent cells that stay inside the grid.
    def neighbors(self, cell: Cell, offsets: tuple[Cell, ...]) -> Iterator[Cell]:
        for dx, dy in offsets:
            other = (cell[0] + dx, cell[1] + dy)
            if self.contains(other):
                yield other

    # Undo the map origin and rotation to locate a world point in the grid.
    def to_cell(self, point: Point) -> Cell:
        dx, dy = point[0] - self.origin_x, point[1] - self.origin_y
        cosine, sine = math.cos(self.origin_yaw), math.sin(self.origin_yaw)
        local_x = cosine * dx + sine * dy
        local_y = -sine * dx + cosine * dy
        return (math.floor(local_x / self.resolution),
                math.floor(local_y / self.resolution))

    # Convert the centre of a cell back to map coordinates in metres.
    def to_world(self, cell: Cell) -> Point:
        x, y = (cell[0] + 0.5) * self.resolution, (cell[1] + 0.5) * self.resolution
        cosine, sine = math.cos(self.origin_yaw), math.sin(self.origin_yaw)
        return (self.origin_x + cosine * x - sine * y,
                self.origin_y + sine * x + cosine * y)


# Describe the allowed strip of floor relative to the corridor start and direction.
@dataclass(frozen=True)
class CorridorBounds:
    """Straight corridor in map coordinates, inset by a conservative footprint clearance."""

    start: Point
    end: Point
    width_m: float
    clearance_m: float

    # Validate the geometry before using it to constrain a route.
    def __post_init__(self) -> None:
        length = math.dist(self.start, self.end)
        if (not all(math.isfinite(value) for value in (*self.start, *self.end, length,
                                                      self.width_m, self.clearance_m))
                or self.clearance_m <= 0
                or min(length, self.width_m) <= 2 * self.clearance_m):
            raise ValueError("Corridor must have finite dimensions and room for its clearance")

    # Decode the corridor dimensions supplied by the caller.
    @classmethod
    def from_argument(cls, argument: str) -> CorridorBounds:
        start_x, start_y, end_x, end_y, width, clearance = map(float, argument.split())
        return cls((start_x, start_y), (end_x, end_y), width, clearance)

    # Project a map point onto the corridor axes for longitudinal and lateral checks.
    def coordinates(self, point: Point) -> tuple[float, float, float]:
        axis_x, axis_y = self.end[0] - self.start[0], self.end[1] - self.start[1]
        length = math.hypot(axis_x, axis_y)
        offset_x, offset_y = point[0] - self.start[0], point[1] - self.start[1]
        along = (axis_x * offset_x + axis_y * offset_y) / length
        across = (axis_x * offset_y - axis_y * offset_x) / length
        return along, across, length

    # Check whether the rover centre leaves enough room for the requested travel.
    def contains_center(self, point: Point, *, travel_m: float = 0.0,
                        tolerance_m: float = 0.0) -> bool:
        along, across, length = self.coordinates(point)
        clearance = self.clearance_m + travel_m - tolerance_m
        return (clearance <= along <= length - clearance
                and abs(across) <= self.width_m / 2 - clearance)

    # Require the supplied route to stay within the corridor limits.
    def contains_path(self, points: Iterable[Point] | None, *,
                      tolerance_m: float = 0.0) -> bool:
        """Check a polyline's center points; the inset rectangle is convex."""
        if points is None:
            return False
        path = iter(points)
        first = next(path, None)
        return (first is not None and self.contains_center(first, tolerance_m=tolerance_m)
                and all(self.contains_center(point, tolerance_m=tolerance_m) for point in path))


# Pair a candidate position with a status explaining why selection succeeded or stopped.
@dataclass(frozen=True)
class GoalSelection:
    status: str
    position: Point | None = None
    cell: Cell | None = None
    frontier_size: int = 0
    path_distance_m: float | None = None
    opening: Point | None = None


# Find reachable viewpoints along the boundary between free and unexplored space.
class FrontierPlanner:
    """Choose one goal; a ROS/Nav2 adapter owns task dispatch and cancellation."""

    _END_APPROACH_RESERVE_M = 0.15

    # Set occupancy, distance and clearance limits and start with no rejected targets.
    def __init__(self, *, free_threshold: int = 20, min_frontier_cells: int = 2,
                 min_goal_distance_m: float = 0.3, failure_radius_m: float = 0.5,
                 corridor: CorridorBounds | None = None,
                 require_closed_end: bool = False) -> None:
        if not 0 <= free_threshold < 100 or min_frontier_cells < 1:
            raise ValueError("Invalid frontier thresholds")
        if min_goal_distance_m < 0 or failure_radius_m < 0:
            raise ValueError("Distances cannot be negative")
        self.free_threshold = free_threshold
        self.min_frontier_cells = min_frontier_cells
        self.min_goal_distance_m = min_goal_distance_m
        self.failure_radius_m = failure_radius_m
        self.corridor = corridor
        self.require_closed_end = require_closed_end
        self.failed_goals: list[Point] = []

    # Remember a failed destination so nearby candidates can be skipped.
    def report_failure(self, position: Point) -> None:
        self.failed_goals.append(position)

    # Allow previously rejected areas to be considered again.
    def clear_failures(self) -> None:
        self.failed_goals.clear()

    # Return the first selection from the candidate search.
    def select(self, grid: OccupancyGrid | None, robot: Point | None, *,
               observe_corridor_end: bool = False, observed_openings: tuple[Point, ...] = (),
               opening_only: bool = False, previous_goal: Point | None = None,
               opening_visible: Callable[[Point], bool] | None = None,
               max_path_distance_m: float | None = None,
               accept_goal: Callable[[Point], bool] | None = None) -> GoalSelection:
        candidates = self._candidates(
            grid, robot, observe_corridor_end=observe_corridor_end, observed_openings=observed_openings,
            opening_only=opening_only, previous_goal=previous_goal, opening_visible=opening_visible,
            max_path_distance_m=max_path_distance_m, require_free_goal=accept_goal is not None)
        return next(choice for choice in candidates if accept_goal is None
                    or choice.status not in ("ready", "frontier_approach") or accept_goal(choice.position))

    # Expose ordered alternatives so Nav2 can check actual route lengths.
    def ranked_navigation_goals(self, grid: OccupancyGrid, robot: Point,
                                max_path_distance_m: float) -> list[GoalSelection]:
        return list(self._candidates(grid, robot, max_path_distance_m=max_path_distance_m,
                                     require_free_goal=True))

    # Flood reachable free cells, group their frontiers and rank usable approaches.
    def _candidates(self, grid: OccupancyGrid | None, robot: Point | None, *,
                    observe_corridor_end: bool = False, observed_openings: tuple[Point, ...] = (),
                    opening_only: bool = False, previous_goal: Point | None = None,
                    opening_visible: Callable[[Point], bool] | None = None,
                    max_path_distance_m: float | None = None,
                    require_free_goal: bool) -> Iterator[GoalSelection]:
        if grid is None:
            yield GoalSelection("map_unavailable")
            return
        if robot is None or not all(math.isfinite(v) for v in robot):
            yield GoalSelection("localization_unavailable")
            return
        start = grid.to_cell(robot)
        if not grid.contains(start):
            yield GoalSelection("pose_outside_map")
            return
        if self.corridor is not None and (not self.corridor.contains_center(robot)
                                          or not self._within_corridor(grid, start)):
            yield GoalSelection("pose_outside_corridor")
            return
        if not 0 <= grid.value(start) <= self.free_threshold:
            yield GoalSelection("pose_not_free")
            return

        clearance_cells = ()
        if self.corridor is not None:
            radius = self.corridor.clearance_m / grid.resolution
            extent = math.ceil(radius)
            clearance_cells = tuple(
                (dx, dy) for dx in range(-extent, extent + 1) for dy in range(-extent, extent + 1)
                if math.hypot(max(0, abs(dx) - 0.5), max(0, abs(dy) - 0.5)) <= radius)
        # Expand through connected free cells so nearby points behind walls need a real route.
        distances: dict[Cell, int] = {start: 0}
        parents: dict[Cell, Cell] = {}
        checked = {start}
        queue = deque((start,))
        while queue:
            cell = queue.popleft()
            for other in grid.neighbors(cell, NEIGHBORS_4):
                if other in checked:
                    continue
                checked.add(other)
                if not self._is_free(grid, other):
                    continue
                x, y = other
                if any(not grid.contains((x + dx, y + dy)) or
                       grid.value((x + dx, y + dy)) > self.free_threshold
                       for dx, dy in clearance_cells):
                    continue
                distances[other] = distances[cell] + 1
                if max_path_distance_m is not None:
                    parents[other] = cell
                queue.append(other)

        if opening_only:
            if self.corridor is None or opening_visible is None:
                yield GoalSelection("no_safe_opening")
            else:
                yield self._opening_goal(grid, distances, observed_openings, previous_goal, opening_visible)
            return

        # A frontier goal stays on the reachable side of the boundary. Unknown cells have value -1.
        frontier = {
            cell for cell in distances
            if any(grid.value(other) == -1 and self._within_corridor(grid, other)
                   for other in grid.neighbors(cell, NEIGHBORS_4))
        }
        candidates: list[tuple[float, int, Cell, int]] = []
        # Join diagonal neighbours into one boundary even though the reachability search uses four directions.
        remaining = set(frontier)
        while remaining:
            seed = min(remaining)
            remaining.remove(seed)
            cluster = {seed}
            pending = [seed]
            while pending:
                cell = pending.pop()
                for other in grid.neighbors(cell, NEIGHBORS_8):
                    if other in remaining:
                        remaining.remove(other)
                        cluster.add(other)
                        pending.append(other)
            if len(cluster) < self.min_frontier_cells:
                continue

            center_x = sum(cell[0] for cell in cluster) / len(cluster)
            center_y = sum(cell[1] for cell in cluster) / len(cluster)
            eligible = [
                cell for cell in cluster
                if distances[cell] * grid.resolution >= self.min_goal_distance_m
                and self._goal_before_corridor_end(grid, cell)
                and (not require_free_goal or grid.value(cell) == 0)
                and not self._failed_near(grid.to_world(cell))
            ]
            if not eligible:
                continue
            goal = min(eligible, key=lambda cell: (
                (cell[0] - center_x) ** 2 + (cell[1] - center_y) ** 2,
                distances[cell], cell,
            ))
            path_steps = distances[goal]
            utility = len(cluster) / (0.5 + path_steps * grid.resolution)
            candidates.append((utility, -path_steps, goal, len(cluster)))

        checked_goals = set()
        for _, _, frontier_goal, cluster_size in sorted(candidates, reverse=True):
            goal = frontier_goal
            if max_path_distance_m is not None and distances[goal] * grid.resolution > max_path_distance_m:
                # Leave room for NavFn's interpolation at the ends of the grid path.
                approach_limit = max_path_distance_m - 2 * grid.resolution
                while goal != start and (distances[goal] * grid.resolution > approach_limit
                                         or grid.value(goal) != 0
                                         or self._failed_near(grid.to_world(goal))):
                    goal = parents[goal]
                if distances[goal] * grid.resolution < self.min_goal_distance_m:
                    continue
            if goal in checked_goals:
                continue
            checked_goals.add(goal)
            status = "ready" if goal == frontier_goal else "frontier_approach"
            yield GoalSelection(status, grid.to_world(goal), goal, cluster_size, distances[goal] * grid.resolution)
        if self.corridor is not None:
            opening = self._opening_goal(grid, distances, observed_openings)
            if opening.position is not None:
                yield opening
                return
        if (observe_corridor_end and self.corridor is not None
                and (self.require_closed_end or not observed_openings)):
            goal = self._corridor_end_goal(grid, robot, distances, self.corridor)
            if goal is not None:
                yield GoalSelection("corridor_end_observation", grid.to_world(goal), goal,
                                    path_distance_m=distances[goal] * grid.resolution)
                return
        if self.require_closed_end and self.corridor is not None and self._end_unconfirmed(grid, distances):
            yield GoalSelection("corridor_end_unconfirmed")
            return
        frontier_in_range = any(self._goal_before_corridor_end(grid, cell) for cell in frontier)
        yield GoalSelection("no_eligible_goal" if frontier_in_range else "no_reachable_frontier")

    # Check whether the far end still needs observation before declaring completion.
    def _end_unconfirmed(self, grid: OccupancyGrid, distances: dict[Cell, int]) -> bool:
        corridor = self.corridor
        length = math.dist(corridor.start, corridor.end)
        direction = ((corridor.end[0] - corridor.start[0]) / length,
                     (corridor.end[1] - corridor.start[1]) / length)
        observation_start = (length - corridor.clearance_m - self._END_APPROACH_RESERVE_M
                             - max(0.15, 2 * grid.resolution))
        for cell in distances:
            x, y = grid.to_world(cell)
            along, _, _ = corridor.coordinates((x, y))
            if along < observation_start:
                continue
            # A free or unobserved ray at the limit is not evidence of a closed end.
            steps = max(1, math.ceil(2 * (length - along) / grid.resolution))
            ahead = (grid.to_cell((x + direction[0] * (length - along) * step / steps,
                                   y + direction[1] * (length - along) * step / steps))
                     for step in range(1, steps + 1))
            if not any(grid.contains(other) and grid.value(other) > self.free_threshold for other in ahead):
                return True
        return False

    # Choose a viewpoint from which a possible opening can be checked.
    def _opening_goal(self, grid, distances, observed, previous_goal=None, visible=None) -> GoalSelection:
        # A turn or junction has two perpendicular arms wide enough for the rover's centerline.
        probe_m = max(0.65, 2 * self.corridor.clearance_m + 0.25)
        observed_radius = probe_m + self.corridor.clearance_m
        steps = math.ceil(probe_m / grid.resolution)
        candidates = []
        for x, y in distances:
            junction = grid.to_world((x, y))
            if any(math.dist(junction, point) <= observed_radius for point in observed):
                continue
            arms = {
                (dx, dy): (x + dx * steps, y + dy * steps)
                for dx, dy in NEIGHBORS_4
                if all((x + dx * step, y + dy * step) in distances for step in range(1, steps + 1))
            }
            if len(arms) == 4:
                continue
            for first, second in combinations(arms, 2):
                if first[0] * second[0] + first[1] * second[1]:
                    continue
                # Use the farther arm to look down the continuation instead of stopping at its mouth.
                for goal in sorted((arms[first], arms[second]), key=distances.__getitem__, reverse=True):
                    position = grid.to_world(goal)
                    if (distances[goal] * grid.resolution < self.min_goal_distance_m or
                            not self._goal_before_corridor_end(grid, goal) or self._failed_near(position) or
                            (previous_goal is not None and math.dist(position, previous_goal) <= self.failure_radius_m)):
                        continue
                    candidates.append((distances[(x, y)], -distances[goal], goal, junction))

        checked = set()
        for _, negative_steps, goal, junction in sorted(candidates):
            position = grid.to_world(goal)
            if goal not in checked and (visible is None or visible(position)):
                return GoalSelection("corridor_opening_observation", position, goal,
                                     path_distance_m=-negative_steps * grid.resolution, opening=junction)
            checked.add(goal)
        return GoalSelection("no_safe_opening")

    # Choose a reachable approach to the far end of the corridor.
    def _corridor_end_goal(self, grid: OccupancyGrid, robot: Point,
                           distances: dict[Cell, int], corridor: CorridorBounds) -> Cell | None:
        robot_along, _, length = corridor.coordinates(robot)
        direction = ((corridor.end[0] - corridor.start[0]) / length,
                     (corridor.end[1] - corridor.start[1]) / length)
        wall_standoff_m = 0.65
        forward_ranges = tuple(index * grid.resolution / 2
                               for index in range(1, math.ceil(2 * wall_standoff_m / grid.resolution) + 1))
        candidates = []
        for cell in distances:
            if grid.value(cell) != 0 or not self._goal_before_corridor_end(grid, cell):
                continue
            position = grid.to_world(cell)
            along, across, _ = corridor.coordinates(position)
            if (along >= robot_along + min(self.min_goal_distance_m, 2 * grid.resolution)
                    and not self._failed_near(position)):
                candidates.append((along, abs(across), cell))
        if not candidates:
            return None
        # Prefer the center in the farthest safe row and stop before the forward scan guard would trip.
        candidates.sort(key=lambda candidate: (-round(candidate[0] / grid.resolution, 6), candidate[1]))
        for _, _, cell in candidates:
            x, y = grid.to_world(cell)
            ahead = (grid.to_cell((x + offset * direction[0], y + offset * direction[1]))
                     for offset in forward_ranges)
            if not any(grid.contains(other) and grid.value(other) > self.free_threshold for other in ahead):
                return cell
        return None

    # Exclude unknown cells as well as cells above the occupancy limit.
    def _is_free(self, grid: OccupancyGrid, cell: Cell) -> bool:
        return 0 <= grid.value(cell) <= self.free_threshold and self._within_corridor(grid, cell)

    # Apply lateral and longitudinal bounds when corridor mode is enabled.
    def _within_corridor(self, grid: OccupancyGrid, cell: Cell) -> bool:
        return self.corridor is None or self.corridor.contains_center(grid.to_world(cell))

    # Filter destinations that would take the rover beyond the allowed end.
    def _goal_before_corridor_end(self, grid: OccupancyGrid, cell: Cell) -> bool:
        if self.corridor is None:
            return True
        along, _, length = self.corridor.coordinates(grid.to_world(cell))
        # Leave room for the local controller's projected trajectory near the end.
        return along <= length - self.corridor.clearance_m - self._END_APPROACH_RESERVE_M

    # Check the exclusion zone around previously failed destinations.
    def _failed_near(self, point: Point) -> bool:
        return any(math.dist(point, failed) <= self.failure_radius_m
                   for failed in self.failed_goals)
