#!/usr/bin/env bash
# Restore the saved release using the board deployment helpers.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
source "$here/lib.sh"
if (($#)); then echo '用法: rollback.sh（恢复上一次升级前的镜像和运行文件）'; exit 2; fi
"$here/preflight.sh"
[[ -r $backup/base_image_id.txt && -r $backup/unit && -r $backup/docker/run_m2_base.sh ]] || die "无有效回滚点"
target=$(<"$backup/base_image_id.txt")
[[ $target =~ ^sha256:[a-f0-9]{64}$ ]] || die "回滚 ID 无效"
docker image inspect "$target" >/dev/null
before=$(maps_hash)
restore_release
"$here/verify.sh" --wait 40 --expect-image "$target" --expect-maps "$before"
