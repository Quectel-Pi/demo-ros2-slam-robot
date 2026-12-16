#!/usr/bin/env bash
# Transfer release artifacts over SSH and SCP and invoke the board deployment workflow.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
if [[ -f $here/sources.env ]]; then source "$here/sources.env"; fi
board=${BOARD:-${ROVER_BOARD:-}}
archive=""
while (($#)); do
    case $1 in
    --image-tar) archive=${2:?}; shift 2 ;;
    --board) board=${2:?}; shift 2 ;;
    --no-source) shift ;;
    -h|--help) echo '用法: push.sh --image-tar PATH --board USER@HOST（同目录须有运行包和两份校验文件）'; exit 0 ;;
    *) echo "未知参数 $1" >&2; exit 2 ;;
    esac
done
image=demo-ros2-slam-robot-humble-arm64.tar
runtime=demo-ros2-slam-robot-m2-runtime.tar.gz
[[ $board == *@* && $board != -* && ${archive##*/} == "$image" ]] || { echo '请提供 --board user@host 和标准镜像归档' >&2; exit 2; }
cd "$(dirname "$archive")"
sha256sum -c "$image.sha256" "$runtime.sha256"
tar -xOzf "$runtime" "m2-runtime/$image.sha256" | cmp - "$image.sha256"
ssh -o BatchMode=yes -o ConnectTimeout=8 "$board" 'mkdir -p ~/projects/dist'
scp -p "$image" "$image.sha256" "$runtime" "$runtime.sha256" "$board:projects/dist/"
ssh -o BatchMode=yes "$board" 'set -e
cd ~/projects/dist
sha256sum -c demo-ros2-slam-robot-humble-arm64.tar.sha256 demo-ros2-slam-robot-m2-runtime.tar.gz.sha256
tar -xzf demo-ros2-slam-robot-m2-runtime.tar.gz
cmp m2-runtime/demo-ros2-slam-robot-humble-arm64.tar.sha256 demo-ros2-slam-robot-humble-arm64.tar.sha256'
