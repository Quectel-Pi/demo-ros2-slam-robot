# Store navigation files, browser previews and optional SLAM checkpoints together.
"""Keep named Nav2 maps and browser previews in the operator's map library."""

from datetime import datetime, timezone
import json
from pathlib import Path
import re
from tempfile import TemporaryDirectory

from frontier_exploration import OccupancyGrid


MAP_NAME = re.compile(r"[A-Za-z0-9][A-Za-z0-9_-]{0,47}")
GRAPH_FILES = ("map.posegraph", "map.data")
MAP_FILES = {"map.yaml", "map.pgm", "map.json", *GRAPH_FILES}


# Manage named maps and the files needed for preview and SLAM restoration.
class OperatorMaps:
    # Set the root directory for this map library.
    def __init__(self, directory: Path) -> None:
        self.directory = directory.expanduser().resolve()

    # Resolve a validated map name within the library.
    def path(self, name: str) -> Path:
        if not MAP_NAME.fullmatch(name):
            raise ValueError("Use 1–48 letters, digits, hyphens or underscores")
        target = self.directory / name
        if target.is_symlink():
            raise ValueError("Saved maps must be stored in the map library")
        return target

    # Find usable map folders containing both image and metadata.
    def list(self) -> list[str]:
        return sorted((item.parent.name for item in self.directory.glob("*/map.yaml")
                       if MAP_NAME.fullmatch(item.parent.name) and not item.parent.is_symlink()
                       and not item.is_symlink() and item.is_file()
                       and (item.parent / "map.pgm").is_file()
                       and not (item.parent / "map.pgm").is_symlink()), key=str.casefold)

    # Check for a regular preview file before loading it.
    def has_preview(self, name: str) -> bool:
        preview = self.path(name) / "map.json"
        return preview.is_file() and not preview.is_symlink()

    # Read the browser grid representation from disk.
    def preview(self, name: str) -> dict:
        if not self.has_preview(name):
            raise FileNotFoundError(name)
        return json.loads((self.path(name) / "map.json").read_text())

    # Choose the most recent usable preview and return its name and grid.
    def latest_preview(self) -> dict:
        previews = []
        for name in self.list():
            if self.has_preview(name):
                try:
                    saved_at = (self.path(name) / "map.json").stat().st_mtime_ns
                except FileNotFoundError:
                    continue
                previews.append((saved_at, name))
        for _, name in sorted(previews, reverse=True):
            try:
                return {"name": name, "grid": self.preview(name)}
            except FileNotFoundError:
                continue
        return {"name": None, "grid": None}

    # Check for the preview and both SLAM graph files required for restoration.
    def can_resume(self, name: str) -> bool:
        folder = self.path(name)
        return self.has_preview(name) and all(
            item.is_file() and not item.is_symlink() and item.stat().st_size
            for item in (folder / filename for filename in GRAPH_FILES))

    # Return the graph path prefix and reference occupancy grid together.
    def checkpoint(self, name: str) -> tuple[Path, OccupancyGrid]:
        folder = self.path(name)
        if not self.can_resume(name):
            raise ValueError("This map has no saved SLAM checkpoint")
        preview = self.preview(name)
        origin = preview["origin"]
        grid = OccupancyGrid(preview["width"], preview["height"], preview["resolution"],
                             origin["x"], origin["y"], tuple(preview["data"]), origin["yaw"])
        return folder / "map", grid

    # Validate the folder contents before removing a named map.
    def delete(self, name: str) -> None:
        target = self.path(name)
        if not target.is_dir():
            raise FileNotFoundError(name)
        files = list(target.iterdir())
        if (not {"map.yaml", "map.pgm"}.issubset(item.name for item in files)
                or any(item.name not in MAP_FILES or item.is_symlink() or not item.is_file() for item in files)):
            raise ValueError("The folder does not contain a supported saved map")
        with TemporaryDirectory(prefix=".deleting-map-", dir=self.directory) as directory:
            target.rename(Path(directory) / "map")

    # Choose a destination and save the requested map under its final name.
    def save(self, grid: OccupancyGrid, name: str | None, *, save_graph=None) -> str:
        name = name or datetime.now(timezone.utc).strftime("map-%Y%m%d-%H%M%S-%f")
        target = self.path(name)
        if target.exists():
            raise FileExistsError("A map with this name already exists")
        self.directory.mkdir(parents=True, exist_ok=True)
        with TemporaryDirectory(dir=self.directory) as directory:
            stage = Path(directory) / "map"
            stage.mkdir()
            self.write_map(stage, grid, save_graph=save_graph)
            stage.rename(target)
        return name

    # Encode the occupancy grid for Nav2 and the browser and optionally save the graph.
    @staticmethod
    def write_map(directory: Path, grid: OccupancyGrid, *, save_graph=None) -> None:
        if save_graph is not None:
            save_graph(directory / "map")
        data = [0 if 0 <= value <= 19 else 100 if value >= 65 else -1 for value in grid.data]
        pixels = bytes({0: 254, 100: 0, -1: 205}[value]
                       for row in range(grid.height - 1, -1, -1)
                       for value in data[row * grid.width:(row + 1) * grid.width])
        (directory / "map.pgm").write_bytes(f"P5\n{grid.width} {grid.height}\n255\n".encode() + pixels)
        (directory / "map.yaml").write_text(
            f"image: map.pgm\nmode: trinary\nresolution: {grid.resolution}\n"
            f"origin: [{grid.origin_x}, {grid.origin_y}, {grid.origin_yaw}]\n"
            "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.19\n"
        )
        (directory / "map.json").write_text(json.dumps({
            "width": grid.width, "height": grid.height, "resolution": grid.resolution,
            "origin": {"x": grid.origin_x, "y": grid.origin_y, "yaw": grid.origin_yaw},
            "data": data,
        }, separators=(",", ":")))
