#!/usr/bin/env bash
# Check deployment and standby prerequisites without changing services or runtime data.
set -Eeuo pipefail

here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
# shellcheck source=lib.sh
source "$here/lib.sh"

case ${1:-} in
-h | --help)
    cat <<'EOF'
用法: preflight.sh [--initial]
只读检查板端环境，全部通过退出 0，否则退出 1。
EOF
    exit 0
    ;;
""|--initial) ;;
*)
    echo "未知参数：$1（使用 --help 查看用法）" >&2
    exit 2
    ;;
esac

echo "== 板端基础 =="
if [[ $(uname -m) == aarch64 ]]; then ok "架构 aarch64"; else no "架构 $(uname -m)，镜像为 ARM64"; fi
if systemctl --user show-environment >/dev/null 2>&1; then ok "systemd 用户总线可用"; else no "systemd 用户总线不可用，需 loginctl enable-linger"; fi
if loginctl show-user "$(id -un)" 2>/dev/null | grep -q 'Linger=yes'; then ok "Linger 已开启"; else no "Linger 未开启（sudo loginctl enable-linger $(id -un)）"; fi
if docker info >/dev/null 2>&1; then ok "docker 可用"; else no "docker 不可用或当前用户不在 docker 组"; fi

echo
echo "== 最小运行包 =="
for file in "${runtime_files[@]}"; do
    [[ -r $bundle/$file ]] || no "运行包缺少 $file"
done
if /bin/bash -n "$bundle/docker/run_m2_base.sh" && PYTHONPATH="$bundle/runtime" python3 -B -c 'import rover_control.motor_safety'; then
    ok "启动脚本与停车保护可加载"
else
    no "运行包检查失败"
fi
if [[ ${1:-} == --initial ]]; then
    if [[ -e $BOARD_DATA/base_image_id.txt || -e $unit_file || -e $BOARD_PROJECT/src ]] ||
       systemctl --user is-active --quiet "$UNIT" || docker inspect "$CONTAINER" >/dev/null 2>&1; then
        no "已有部署，禁止首次安装"
    fi
    if [[ -e $MOTOR_CONFIG ]]; then no "已有电机配置，首次安装不会覆盖"; fi
    python3 -c 'import venv, ensurepip' || no "请安装 python3-venv"
    [[ -r $bundle/pyserial-3.5-py2.py3-none-any.whl ]] || no "缺少离线串口依赖"
else
    echo "== 当前运行目录与虚拟环境 =="
    if [[ -d $BOARD_PROJECT ]]; then ok "工程目录 $BOARD_PROJECT"; else no "缺少工程目录 $BOARD_PROJECT"; fi
    launcher="$BOARD_PROJECT/docker/run_m2_base.sh"
    if [[ -f $launcher && -r $launcher ]] && /bin/bash -n "$launcher"; then
        ok "docker/run_m2_base.sh 可读且通过 Bash 语法检查"
    else
        no "请检查 docker/run_m2_base.sh 是否存在、可读且 Bash 语法正确"
    fi
    if [[ -x $VENV/bin/python ]]; then ok ".venv 存在"; else no "缺少 .venv"; fi
    if "$VENV/bin/python" -c 'import serial' 2>/dev/null; then ok ".venv 可导入 pyserial"; else no ".venv 缺少 pyserial（服务 ExecStartPre 会失败）"; fi

    echo
    echo "== 运行数据 =="
    if [[ -d $BOARD_DATA ]]; then ok "运行目录 $BOARD_DATA"; else no "缺少运行目录 $BOARD_DATA"; fi
    if [[ -s $BOARD_DATA/base_image_id.txt ]]; then
        if [[ $(<"$BOARD_DATA/base_image_id.txt") =~ ^sha256:[a-f0-9]{64}$ ]]; then ok "base_image_id.txt 格式正确"; else no "base_image_id.txt 不是 sha256 ID"; fi
    else
        no "缺少 base_image_id.txt"
    fi
    if [[ -s $BOARD_DATA/camera_device.txt ]]; then ok "camera_device.txt = $(<"$BOARD_DATA/camera_device.txt")"; else no "缺少 camera_device.txt"; fi
    if [[ -d $BOARD_DATA/maps ]]; then ok "地图目录存在，共 $(find "$BOARD_DATA/maps" -name 'map.yaml' | wc -l) 份"; else no "缺少 maps 目录"; fi
    if [[ -r $MOTOR_CONFIG ]]; then ok "电机配置存在"; else no "缺少电机配置 $MOTOR_CONFIG"; fi

    echo
    echo "== 镜像 =="
    if [[ -s $BOARD_DATA/base_image_id.txt ]]; then
        image_id=$(<"$BOARD_DATA/base_image_id.txt")
        if docker image inspect "$image_id" >/dev/null 2>&1; then
            arch=$(docker image inspect --format '{{.Architecture}}' "$image_id")
            ok "运行镜像已加载 $image_id（$arch）"
            [[ $arch == arm64 ]] || no "镜像架构为 $arch，板端需要 arm64"
        else
            no "运行镜像 $image_id 未加载（--pull=never 会导致服务重启循环）"
        fi
    fi

    echo
    [[ -r $unit_file ]] || no "缺少用户服务文件"
fi
echo "== 设备 =="
for dev in /dev/ttyS1 /dev/ttyUSB0 /dev/i2c-3; do
    if [[ -c $dev ]]; then ok "$dev 存在"; else no "缺少 $dev"; fi
done
if [[ -w /dev/ttyS1 ]]; then ok "/dev/ttyS1 可写"; else no "/dev/ttyS1 不可写"; fi
camera=/dev/video0
if [[ -s $BOARD_DATA/camera_device.txt ]]; then
    camera=$(<"$BOARD_DATA/camera_device.txt")
fi
if [[ -c ${camera:-/nonexistent} ]]; then ok "相机 $camera 存在"; else no "相机 ${camera:-未配置} 不存在，需更新 camera_device.txt"; fi

echo
if [[ ${1:-} != --initial ]]; then
    echo "== 常驻服务与待机 =="
    if [[ $(systemctl --user is-enabled "$UNIT" 2>/dev/null) == enabled ]]; then ok "$UNIT 已启用自启"; else no "$UNIT 未启用自启"; fi
    if [[ $(systemctl --user is-active "$UNIT" 2>/dev/null) == active ]]; then ok "$UNIT 运行中"; else no "$UNIT 未运行"; fi
    names=$(running_containers | tr '\n' ' ')
    if [[ $names == "$CONTAINER " ]]; then ok "只有常驻容器在运行"; else meh "运行中容器：${names:-无}"; fi
    if session_json 2>/dev/null | python3 -c '
import json, sys
s = json.load(sys.stdin)
assert s["state"] == "standby", s["state"]
assert s["wired"] is True, "wired=False"
assert s["idle_remaining_s"] is None, "空闲倒计时进行中"
' 2>/dev/null; then
        ok "8767 处于有线待机"
    else
        no "8767 不是有线待机会话（会话进行中或服务异常）"
    fi
fi
if [[ $(cat /sys/class/net/eth0/carrier 2>/dev/null) == 1 ]]; then ok "网线已接入"; else no "请接入网线后部署"; fi

echo
echo "== 容量 =="
avail=$(df -BG --output=avail / | tail -1 | tr -dc '0-9')
if ((avail >= 3)); then ok "根分区可用 ${avail}G"; else no "根分区仅剩 ${avail}G，加载镜像至少需要 3G"; fi

summary
