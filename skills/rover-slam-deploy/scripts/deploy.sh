#!/usr/bin/env bash
# Install the packaged release on the board and recover if activation fails.
set -Eeuo pipefail
here=$(cd "$(dirname "$0")" && pwd)
source "$here/lib.sh"
initial=()
dry=0
while (($#)); do
    case $1 in
    --initial) initial=(--initial) ;;
    --dry-run) dry=1 ;;
    -h|--help) echo '用法: deploy.sh [--initial] [--dry-run]（从同一发布目录安装运行包和镜像）'; exit 0 ;;
    *) die "未知参数 $1" ;;
    esac
    shift
done
image=demo-ros2-slam-robot-humble-arm64.tar
cd "$bundle/.."
sha256sum -c "$bundle/$image.sha256"
"$here/preflight.sh" "${initial[@]}"
if ((dry)); then
    log "预检通过，未加载镜像或修改服务"
    exit 0
fi
loaded=$(docker load -i "$image")
tag=$(sed -n 's/^Loaded image: //p' <<<"$loaded" | tail -1)
[[ -n $tag ]] || die "未找到加载的镜像标签"
image_id=$(docker image inspect --format '{{.Id}}' "$tag")
[[ $image_id =~ ^sha256:[a-f0-9]{64}$ && $(docker image inspect --format '{{.Architecture}}' "$image_id") == arm64 ]] || die "镜像 ID 或架构错误"

if ((${#initial[@]})); then
    mkdir -p "$BOARD_PROJECT" "$BOARD_DATA"/{maps,base} "$(dirname "$MOTOR_CONFIG")"
    if [[ ! -x $VENV/bin/python ]]; then python3 -m venv "$VENV"; fi
    "$VENV/bin/python" -m pip install --no-index --no-deps "$bundle/pyserial-3.5-py2.py3-none-any.whl"
else
    old_id=$(<"$BOARD_DATA/base_image_id.txt")
    [[ $(docker inspect --format '{{.Image}}' "$CONTAINER") == "$old_id" ]] || die "运行镜像与记录不一致"
fi
PYTHONPATH="$bundle/runtime" "$VENV/bin/python" -B -c 'import serial, rover_control.motor_safety'
maps_before=$(maps_hash)
venv_before=$(stat -c '%d:%i' "$VENV")

# Recover the previous installation if a deployment step fails.
recover() {
    local status=$?
    trap - EXIT HUP INT TERM
    if ((${#initial[@]})); then
        systemctl --user disable --now "$UNIT" || true
        rm -f "$unit_file" "$BOARD_DATA/base_image_id.txt" "$MOTOR_CONFIG"
        systemctl --user daemon-reload
        log "首次启动失败，已撤销本次服务注册"
    else
        log "升级失败，恢复原运行文件和镜像"
        restore_release
        "$here/verify.sh" --wait 40 --expect-image "$old_id" --expect-maps "$maps_before"
    fi
    exit "$status"
}

if ((${#initial[@]})); then
    python3 -c 'import json,sys; sys.exit(json.load(open(sys.argv[1])).get("hardware_enabled") is not False)' "$bundle/motor_hw_config.json"
    [[ -e $BOARD_DATA/camera_device.txt ]] || echo /dev/video0 > "$BOARD_DATA/camera_device.txt"
    install -m600 "$bundle/motor_hw_config.json" "$MOTOR_CONFIG"
else
    same=1
    for file in "${runtime_files[@]}"; do
        cmp -s "$bundle/$file" "$BOARD_PROJECT/$file" || same=0
    done
    cmp -s "$bundle/docker/$UNIT" "$unit_file" || same=0
    if [[ $image_id == "$old_id" && $same == 1 ]]; then
        log "镜像与最小运行包均一致，无需重启"
        exec "$here/verify.sh" --expect-image "$image_id" --expect-maps "$maps_before"
    fi
    stage=$(mktemp -d "$BOARD_DATA/base/.previous.XXXXXXXX")
    cp "$BOARD_DATA/base_image_id.txt" "$stage/"
    cp "$unit_file" "$stage/unit"
    for file in "${runtime_files[@]}"; do
        if [[ -f $BOARD_PROJECT/$file ]]; then install -Dm644 "$BOARD_PROJECT/$file" "$stage/$file"; fi
    done
    "$here/preflight.sh" >/dev/null
    rm -rf "$backup"
    mv "$stage" "$backup"
fi
trap recover EXIT
trap 'exit 1' HUP INT TERM
motor_before=$(sha256sum "$MOTOR_CONFIG")
if ((! ${#initial[@]})); then systemctl --user stop "$UNIT"; fi
for file in "${runtime_files[@]}"; do
    install -Dm644 "$bundle/$file" "$BOARD_PROJECT/$file"
done
install -Dm644 "$bundle/docker/$UNIT" "$unit_file"
systemctl --user daemon-reload
printf '%s\n' "$image_id" > "$BOARD_DATA/base_image_id.txt.tmp"
mv "$BOARD_DATA/base_image_id.txt.tmp" "$BOARD_DATA/base_image_id.txt"
systemctl --user enable --now "$UNIT"
"$here/verify.sh" --wait 40 --expect-image "$image_id" --expect-maps "$maps_before"
[[ $(sha256sum "$MOTOR_CONFIG") == "$motor_before" ]] || die "电机配置发生变化"
[[ $(stat -c '%d:%i' "$VENV") == "$venv_before" ]] || die "虚拟环境被重建"
trap - EXIT HUP INT TERM
log "部署完成：$image_id"
