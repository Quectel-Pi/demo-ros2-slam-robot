# Check the selected map against live laser evidence before autonomous travel.
"""Compare a live laser scan with the static map before allowing movement."""

from collections import Counter
import math

from rover_control.forward_stop_guard import planar_transform


WALL_TOLERANCE_M = 0.15
HIT_BIN_M = 0.10
MIN_HITS = 24
MIN_MATCH_FRACTION = 0.65
MATCH_FRAMES = 3
MATCH_MAX_AGE_S = 0.6
MAP_MATCH_MESSAGES = {
    "checking": "Checking the saved map against live lidar. Keep the rover still.",
    "insufficient": "Not enough lidar features to verify this map. Re-set the initial pose or select another map.",
    "mismatch": "Lidar does not match the saved map. Select the correct map or re-set the initial pose.",
}


# Project laser endpoints into the selected map and classify the available wall evidence.
def score_scan(grid, points, transform, *, metrics=None) -> str:
    if transform is None:
        return "checking"
    to_map = planar_transform(transform)
    robot_cell = grid.to_cell(to_map(0.0, 0.0))
    if not grid.contains(robot_cell) or grid.value(robot_cell) != 0:
        if metrics is not None:
            metrics["robot_cell_free"] = False
        return "mismatch"

    # Count distinct returns so densely sampled nearby objects cannot dominate the comparison.
    hits = set()
    matches = Counter()
    resolution = grid.resolution
    tolerance = WALL_TOLERANCE_M / resolution
    cosine, sine = math.cos(grid.origin_yaw), math.sin(grid.origin_yaw)
    for point in points:
        x, y = point["x"], point["y"]
        if not 0.25 <= math.hypot(x, y) <= 8.0:
            continue
        # Count each spatial bin once so a dense cluster of returns cannot dominate the score.
        hit = (math.floor(x / HIT_BIN_M), math.floor(y / HIT_BIN_M))
        if hit in hits:
            continue
        hits.add(hit)
        map_x, map_y = to_map(x, y)
        dx, dy = map_x - grid.origin_x, map_y - grid.origin_y
        col = (cosine * dx + sine * dy) / resolution
        row = (-sine * dx + cosine * dy) / resolution
        if any(
            grid.value((i, j)) >= 65
            and math.hypot(max(i - col, col - i - 1, 0.0),
                           max(j - row, row - j - 1, 0.0)) <= tolerance
            for j in range(max(0, math.floor(row - tolerance)),
                           min(grid.height, math.floor(row + tolerance) + 1))
            for i in range(max(0, math.floor(col - tolerance)),
                           min(grid.width, math.floor(col + tolerance) + 1))
        ):
            sector = int((math.atan2(y, x) + math.pi) / (math.pi / 4)) % 8
            matches[sector] += 1

    matched = sum(matches.values())
    # Require evidence from several directions. A single long wall can match many different poses.
    sectors = sum(count >= 3 for count in matches.values())
    if metrics is not None:
        metrics.update(robot_cell_free=True, hits=len(hits), matched_hits=matched, matched_sectors=sectors)
    if len(hits) < MIN_HITS:
        return "insufficient"
    if matched < MIN_MATCH_FRACTION * len(hits):
        return "mismatch"
    return "matched" if sectors >= 3 else "insufficient"


# Require consecutive distinct scans before accepting a saved map.
class SavedMapMatch:
    # Start without a verified map or any matching scans.
    def __init__(self) -> None:
        self.reset()

    # Forget the old verdict when the map or initial pose changes.
    def reset(self) -> None:
        self.grid = None
        self.stamp = 0
        self.received_at = -math.inf
        self.consecutive = 0
        self.result = "checking"

    # Return a verdict only for the current grid and recent evidence.
    def status(self, grid, now: float) -> str:
        if grid is not self.grid or now - self.received_at >= MATCH_MAX_AGE_S:
            return "checking"
        return self.result

    # Accumulate consecutive matches and restart the count after a gap.
    def update(self, grid, stamp: int, now: float, result: str) -> None:
        # A cached scan cannot count twice toward the required sequence of matches.
        if stamp <= self.stamp:
            return
        continuous = grid is self.grid and now - self.received_at < MATCH_MAX_AGE_S
        self.grid, self.stamp, self.received_at = grid, stamp, now
        self.consecutive = (self.consecutive if continuous else 0) + 1 if result == "matched" else 0
        self.result = "checking" if result == "matched" and self.consecutive < MATCH_FRAMES else result
