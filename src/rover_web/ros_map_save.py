# Save a ROS occupancy map with separate free, occupied and unknown values.
"""Save occupancy classes as a Nav2 trinary map."""

from pathlib import Path
import subprocess


# Run the Nav2 map saver and report the produced files or failure.
def save_trinary_map(directory: Path) -> dict:
    directory = Path(directory)
    map_base = directory / "map"
    command = ["ros2", "run", "nav2_map_server", "map_saver_cli", "-f", str(map_base),
               "--fmt", "pgm", "--mode", "trinary", "--free", "0.19"]
    try:
        directory.mkdir(parents=True, exist_ok=True)
        completed = subprocess.run(command, capture_output=True, text=True, timeout=25)
    except (OSError, subprocess.TimeoutExpired) as exc:
        return {"ok": False, "directory": str(directory), "error": str(exc)}
    files = {suffix: str(map_base.with_suffix(suffix))
             for suffix in (".yaml", ".pgm") if map_base.with_suffix(suffix).is_file()}
    ok = completed.returncode == 0 and len(files) == 2
    return {"ok": ok, "directory": str(directory), "files": files,
            "returncode": completed.returncode,
            "error": None if ok else (completed.stderr or completed.stdout or "")[-600:]}
