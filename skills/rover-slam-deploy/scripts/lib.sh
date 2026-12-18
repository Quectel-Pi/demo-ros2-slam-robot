#!/usr/bin/env bash
# Share board paths, checks and recovery routines across the deployment scripts.
# These shared deployment routines run on the board.
# Default paths are relative to the login user's home and can be overridden by environment variables.

BOARD_PROJECT=${BOARD_PROJECT:-$HOME/projects/demo-ros2-slam-robot}
BOARD_DATA=${BOARD_DATA:-$HOME/projects/run-data/operator-web}
MOTOR_CONFIG=${MOTOR_CONFIG:-$HOME/projects/run-data/corridor-precheck/motor_hw_config.json}
IMAGE_PROJECT=${IMAGE_PROJECT:-/opt/demo-ros2-slam-robot}
UNIT=${UNIT:-rover-operator-base.service}
CONTAINER=${CONTAINER:-rover-operator-base}
URL=${URL:-http://192.168.4.1:8767}
VENV="$BOARD_PROJECT/.venv"

export XDG_RUNTIME_DIR=${XDG_RUNTIME_DIR:-/run/user/$(id -u)}

pass=0
fail=0
warn=0

# Record a successful verification step.
ok() { printf 'PASS  %s\n' "$*"; pass=$((pass + 1)); }
# Count a failed check for the final result.
no() { printf 'FAIL  %s\n' "$*"; fail=$((fail + 1)); }
# Report a warning separately from blocking failures.
meh() { printf 'WARN  %s\n' "$*"; warn=$((warn + 1)); }
# Write timestamped deployment progress to standard error.
log() { printf '[%s] %s\n' "$(date +%H:%M:%S)" "$*" >&2; }
# Abort the current operation with a diagnostic.
die() {
    log "中止：$*"
    exit 1
}

# Print the accumulated check totals.
summary() {
    printf '\n%d 通过，%d 警告，%d 失败\n' "$pass" "$warn" "$fail"
    ((fail == 0))
}

# Read the local operator session state.
session_json() { curl --noproxy '*' -fsS --max-time 5 "$URL/api/operator/session"; }

# Compute a digest for comparing map data across a deployment.
maps_hash() {
    find "$BOARD_DATA/maps" -type f -print0 2>/dev/null |
        sort -z | xargs -0r sha256sum | sha256sum | cut -d' ' -f1
}

# List running containers for deployment checks.
running_containers() { docker ps --format '{{.Names}}'; }

# Poll until the operator reports standby or the wait expires.
wait_standby() {
    local attempts=${1:-30} _
    for _ in $(seq 1 "$attempts"); do
        if curl --noproxy '*' -fsS --max-time 3 "$URL/api/operator/session" 2>/dev/null |
            python3 -c 'import json,sys; s=json.load(sys.stdin); sys.exit(0 if s.get("state")=="standby" else 1)' 2>/dev/null; then
            return 0
        fi
        sleep 1
    done
    return 1
}

bundle=$(cd "$here/.." && pwd)
unit_file="$HOME/.config/systemd/user/$UNIT"
backup="$BOARD_DATA/base/previous-release"
runtime_files=(docker/run_m2_base.sh docker/rover-operator-base.service runtime/rover_control/{__init__,motor_safety,protocol}.py)

# Reinstate the saved release during rollback.
restore_release() {
    local file
    systemctl --user stop "$UNIT"
    for file in "${runtime_files[@]}"; do
        if [[ -f $backup/$file ]]; then install -Dm644 "$backup/$file" "$BOARD_PROJECT/$file"; fi
    done
    install -Dm644 "$backup/unit" "$unit_file"
    cp -p "$backup/base_image_id.txt" "$BOARD_DATA/base_image_id.txt"
    systemctl --user daemon-reload
    systemctl --user reset-failed "$UNIT" || true
    systemctl --user start "$UNIT"
}
