#!/usr/bin/env bash
# Check the expected image and standby readiness without changing the running service.
set -Eeuo pipefail

here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
# shellcheck source=lib.sh
source "$here/lib.sh"

# Show the supported verification options.
usage() {
    cat <<'EOF'
用法: verify.sh [选项]
  --wait N            最多等待 N 秒出现 standby，默认 0
  --expect-image ID   断言容器运行该镜像 ID
  --expect-maps HASH  断言地图文件集合未被改动
  -h, --help          显示本帮助
EOF
}

wait_s=0
expect_image=""
expect_maps=""

while (($#)); do
    case $1 in
    --wait) wait_s=${2:?}; shift 2 ;;
    --expect-image) expect_image=${2:?}; shift 2 ;;
    --expect-maps) expect_maps=${2:?}; shift 2 ;;
    -h | --help) usage; exit 0 ;;
    *) echo "未知参数：$1" >&2; exit 2 ;;
    esac
done

if ((wait_s > 0)); then
    wait_standby "$wait_s" || true
fi

echo "== 常驻服务 =="
if [[ $(systemctl --user is-active "$UNIT") == active ]]; then ok "$UNIT active"; else no "$UNIT 不是 active"; fi
if [[ $(systemctl --user is-enabled "$UNIT") == enabled ]]; then ok "$UNIT enabled"; else no "$UNIT 未启用自启"; fi

names=$(running_containers 2>/dev/null | tr '\n' ' ' || true)
if [[ $names == "$CONTAINER " ]]; then ok "只有 $CONTAINER 在运行"; else no "运行中容器：${names:-无}"; fi

if [[ $(docker inspect --format '{{.State.Status}}' "$CONTAINER" 2>/dev/null) == running ]]; then
    ok "容器 $CONTAINER 运行中"
else
    no "容器 $CONTAINER 未运行"; summary || exit 1
fi

container_image=$(docker inspect --format '{{.Image}}' "$CONTAINER")
if [[ -n $expect_image ]]; then
    if [[ $container_image == "$expect_image" ]]; then ok "容器镜像 = $expect_image"; else no "容器镜像 $container_image != $expect_image"; fi
else
    ok "容器镜像 $container_image"
fi
if [[ $(<"$BOARD_DATA/base_image_id.txt") == "$container_image" ]]; then
    ok "base_image_id.txt 与容器一致"
else
    no "base_image_id.txt 与容器镜像不一致"
fi
if docker image inspect --format '{{.Id}}' "$container_image" >/dev/null 2>&1; then
    ok "镜像仍在本地"
else
    no "镜像不在本地"
fi

echo
echo "== 会话与页面 =="
if state=$(session_json 2>/dev/null); then
    if python3 -c '
import json, sys
s = json.load(sys.stdin)
assert s["state"] == "standby", "state=" + str(s.get("state"))
assert s["wired"] is True, "wired=False"
assert s["idle_remaining_s"] is None, "idle_remaining_s=" + str(s.get("idle_remaining_s"))
' <<<"$state" 2>/dev/null; then
        ok "8767 standby、有线、无空闲倒计时（地图 $(python3 -c 'import json,sys;print(len(json.load(sys.stdin)["maps"]))' <<<"$state") 份）"
    else
        no "8767 会话状态异常：$(tr -d '\n' <<<"$state" | cut -c1-160)"
    fi
else
    no "8767 /api/operator/session 不可访问"
fi

index="$IMAGE_PROJECT/web/operator-dist/index.html"
if curl --noproxy '*' -fsS --max-time 5 "$URL/" | docker exec -i "$CONTAINER" cmp -s - "$index"; then
    ok "首页与运行容器内的前端产物一致"
else
    no "无法确认首页与运行容器内的 web/operator-dist/index.html 一致"
fi

echo
echo "== 数据 =="
if [[ -r $MOTOR_CONFIG ]]; then ok "电机配置可读"; else no "电机配置不可读"; fi
current_maps=$(maps_hash)
if [[ -n $expect_maps ]]; then
    if [[ $current_maps == "$expect_maps" ]]; then ok "地图未变化"; else no "地图集合已变化"; fi
else
    ok "地图哈希 ${current_maps:0:12}"
fi
if [[ -d $BOARD_DATA/base ]]; then ok "运行记录目录存在"; else meh "缺少 $BOARD_DATA/base（首次部署可忽略）"; fi

summary
