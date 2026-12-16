#!/usr/bin/env bash
# Start the installed image with the board devices and persistent operation directories.
set -euo pipefail

data_dir=$1
image_id=$(<"$data_dir/base_image_id.txt")
camera=$(<"$data_dir/camera_device.txt")
motor_config="$data_dir/../corridor-precheck/motor_hw_config.json"
maps="$data_dir/maps"
runs="$data_dir/base"
name=rover-operator-base

[[ $image_id =~ ^sha256:[a-f0-9]{64}$ ]]
[[ $(docker image inspect --format '{{.Id}}' "$image_id") == "$image_id" ]]
[[ -f $motor_config && -d $maps ]]
[[ $camera == /dev/video* && -c $camera ]]
[[ -c /dev/ttyS1 && -c /dev/ttyUSB0 && -c /dev/i2c-3 ]]
[[ -w /dev/ttyS1 ]]
mkdir -p "$runs"

exec docker run --rm --init --pull=never --name "$name" --network host \
    --cap-drop ALL --security-opt no-new-privileges \
    --group-add "$(stat -c %g "$maps")" \
    --device /dev/ttyS1 --device /dev/ttyUSB0 --device /dev/i2c-3 --device "$camera:/dev/video0" \
    -e ROS_LOCALHOST_ONLY=1 -e ROS_DOMAIN_ID=94 \
    -v "$maps:/maps" -v "$runs:/operation-runs" -v "$motor_config:/run/rover/motor_hw_config.json:ro" \
    "$image_id" python3 -m rover_web.rover_base \
    --motor-config /run/rover/motor_hw_config.json --maps /maps --runs /operation-runs
