"""Install only the ARM64 packages recorded for the field image and its ROS build stage."""

import hashlib
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from urllib.request import urlopen

ROOT = Path(__file__).parent
# Try the primary pool first. Archived copies must match the same signed-index digest.
UBUNTU = ("http://ports.ubuntu.com/ubuntu-ports", "https://snapshot.ubuntu.com/ubuntu/20261204T125600Z")
ROS = ("http://packages.ros.org/ros2/ubuntu", "http://snapshots.ros.org/humble/2026-11-23/ubuntu")


# Read package versions from the image itself, including packages inherited from the base.
def inventory():
    rows = subprocess.check_output(
        ["dpkg-query", "-W", "-f=${Package}=${Version} ${db:Status-Status}\\n"], text=True)
    return {row.split()[0] for row in rows.splitlines() if row.endswith(" installed")}


# Fetch an exact artifact without consulting today's package resolver or accepting a newer build.
def download(entry):
    package, digest, origin, path = entry
    mirrors = {"ros": ROS, "ubuntu": UBUNTU}[origin]
    for mirror in mirrors * 2:
        try:
            with urlopen(f"{mirror}/{path}", timeout=60) as response:
                data = response.read()
            if hashlib.sha256(data).hexdigest() != digest:
                raise ValueError(f"SHA256 mismatch for {package} from {mirror}")
            destination = Path(directory) / Path(path).name
            destination.write_bytes(data)
            return str(destination)
        except OSError as exc:
            error = exc
    raise RuntimeError(f"Cannot fetch {package}: {error}")


# The builder starts from the checked runtime and replaces only the listed tools.
def expected(stage):
    versions = (ROOT / "runtime.lock").read_text().splitlines()
    if stage == "runtime":
        return set(versions)
    if stage != "builder":
        raise ValueError(stage)
    packages = dict(line.split("=", 1) for line in versions)
    packages.update(line.split("=", 1) for line in (ROOT / "builder.lock").read_text().splitlines())
    return {f"{name}={version}" for name, version in packages.items()}


target = expected(sys.argv[1])
artifacts = {line.split()[0]: line.split() for line in (ROOT / "deb.lock").read_text().splitlines()}
changes = sorted(target - inventory())
print(f"Fetching {len(changes)} locked packages", flush=True)
with tempfile.TemporaryDirectory() as directory:
    with ThreadPoolExecutor(10) as pool:
        paths = list(pool.map(download, [artifacts[key] for key in changes]))
    if paths:
        subprocess.run(["apt-get", "install", "-y", "--no-install-recommends", *paths], check=True)
actual = inventory()
if actual != target:
    sys.exit(f"Package drift: missing {sorted(target - actual)}, unexpected {sorted(actual - target)}")
print(f"Verified {len(actual)} packages for {sys.argv[1]}")
