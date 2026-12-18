#!/usr/bin/env bash
# Collect the runtime files for distribution separately from the container image.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
project=$(cd "$here/../../.." && pwd)
dist=${1:-"$project/dist"}
dist=$(cd "$dist" && pwd)
image=demo-ros2-slam-robot-humble-arm64.tar
name=demo-ros2-slam-robot-m2-runtime.tar.gz
(cd "$dist" && sha256sum -c "$image.sha256")
stage=$(mktemp -d "$dist/.runtime.XXXXXXXX")
trap 'rm -rf "$stage"' EXIT
out="$stage/m2-runtime"
mkdir -p "$out"/{docker,runtime/rover_control,scripts}
cp "$project"/docker/{run_m2_base.sh,rover-operator-base.service} "$out/docker/"
cp "$project"/src/rover_control/{motor_safety,protocol}.py "$out/runtime/rover_control/"
touch "$out/runtime/rover_control/__init__.py"
cp "$here"/{push,preflight,deploy,verify,rollback,lib}.sh "$out/scripts/"
cp "$dist/$image.sha256" "$out/"
python3 - "$project/config.json" "$out/motor_hw_config.json" <<'PY'
import json,sys
from pathlib import Path
config=json.loads(Path(sys.argv[1]).read_text())
config['hardware_enabled']=False
Path(sys.argv[2]).write_text(json.dumps(config,indent=2)+'\n')
PY
wheel=pyserial-3.5-py2.py3-none-any.whl
python3 -m pip download --disable-pip-version-check --no-deps --only-binary=:all: -d "$out" pyserial==3.5
(cd "$out" && echo "c4451db6ba391ca6ca299fb3ec7bae67a5c55dde170964c7a14ceefec02f2cf0  $wheel" | sha256sum -c -)
tar --owner=0 --group=0 --numeric-owner -C "$stage" -czf "$stage/$name" m2-runtime
mv "$stage/$name" "$dist/$name"
(cd "$dist" && sha256sum "$name" > "$name.sha256")
echo "RUNTIME_TAR=$dist/$name"
