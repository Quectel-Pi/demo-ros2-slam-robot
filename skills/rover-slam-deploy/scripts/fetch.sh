#!/usr/bin/env bash
# Resolve the image archive on the development host before transfer to the board.
# Prefer a local image, then a download, then a build from checked sources.
# Exit codes: 0 success, 2 bad arguments, 3 source mismatch, 4 no usable input, 5 verification failed.
set -Eeuo pipefail

here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
root=$(cd "$here/../../../.." && pwd)
default_source="$root/demo-ros2-slam-robot"
manifest="$here/../assets/source-manifest.txt"

BOARD=${ROVER_BOARD:-}

# Release locations are configured centrally in sources.env.
if [[ -f $here/sources.env ]]; then
    # shellcheck disable=SC1091
    source "$here/sources.env"
    BOARD=${BOARD:-${ROVER_BOARD:-}}
fi

# Keep progress messages separate from machine-readable results.
log() { printf '[%s] %s\n' "$(date +%H:%M:%S)" "$*" >&2; }
# Report the failure and exit with its designated status.
die() {
    log "中止：$1"
    exit "${2:-4}"
}

# Detect a distribution setting that still needs a real value.
is_placeholder() {
    [[ -z $1 || $1 == *"<"* || $1 == *"TODO"* || $1 == *"EXAMPLE"* || $1 == *"example.com"* ]]
}

# Show the supported archive and source options.
usage() {
    cat <<'EOF'
用法: fetch.sh [选项]

  --check              只检测并给出下一步建议，不下载不构建
  --archive PATH       指定镜像归档；默认在 dist/ 与源码目录里找最新的 .tar
  --source DIR         指定源码目录；默认仓库内的 demo-ros2-slam-robot
  --image-url URL      下载镜像归档（也可写在 sources.env）
  --repo-url URL       克隆源码（也可写在 sources.env）
  --build              强制从开发机源码构建镜像和最小运行包
  --no-build           只做检查与补全，不构建
  --allow-modified     源码与仓库不一致时仍允许构建（须客户确认后使用）
  -h, --help           显示本帮助

退出码: 0 成功 | 2 参数错误 | 3 需客户确认 | 4 无可用输入 | 5 校验失败
成功时输出 IMAGE_TAR=、PROJECT=、BOARD= 三行。
EOF
}

archive=""
source_dir=""
image_url=${ROVER_IMAGE_URL:-}
repo_url=${ROVER_REPO_URL:-}
do_check=0
force_build=0
do_build=1
allow_modified=0

while (($#)); do
    case $1 in
    --check) do_check=1; shift ;;
    --archive) archive=${2:?}; shift 2 ;;
    --source) source_dir=${2:?}; shift 2 ;;
    --image-url) image_url=${2:?}; shift 2 ;;
    --repo-url) repo_url=${2:?}; shift 2 ;;
    --build) force_build=1; do_build=1; shift ;;
    --no-build) do_build=0; shift ;;
    --allow-modified) allow_modified=1; shift ;;
    -h | --help) usage; exit 0 ;;
    *) usage >&2; exit 2 ;;
    esac
done

source_dir=${source_dir:-$default_source}
dist="$source_dir/dist"

# Print the resolved release details for the caller.
print_result() {
    echo "IMAGE_TAR=$1"
    echo "PROJECT=$source_dir"
    echo "BOARD=$BOARD"
    if [[ -z $BOARD ]]; then
        echo "提示：开发板地址未配置。需要用户提供 SSH 地址（user@host），填入 sources.env 的 ROVER_BOARD 或 push.sh --board"
    fi
}

# Locate an existing image archive before attempting a download or build.
find_archive() {
    local dirs=("$dist" "$source_dir")
    local found=""
    for d in "${dirs[@]}"; do
        [[ -d $d ]] || continue
        found=$(find "$d" -maxdepth 1 -name 'demo-ros2-slam-robot-humble-arm64.tar' -printf '%T@ %p\n' 2>/dev/null | sort -nr | head -1 | cut -d' ' -f2-)
        [[ -n $found ]] && {
            printf '%s' "$found"
            return 0
        }
    done
    return 1
}

# Check the archive against the expected release information.
verify_archive() {
    local tar=$1
    [[ -f $tar ]] || die "归档不存在：$tar" 5
    local runtime=demo-ros2-slam-robot-m2-runtime.tar.gz
    (cd "$(dirname "$tar")" && sha256sum -c "$(basename "$tar").sha256" "$runtime.sha256" &&
        tar -xOzf "$runtime" "m2-runtime/$(basename "$tar").sha256" | cmp - "$(basename "$tar").sha256") ||
        die "镜像或运行包缺失、损坏或版本不匹配" 5
    tar -tf "$tar" >/dev/null 2>&1 || die "归档结构损坏：$tar" 5
    log "归档结构可读"
}

# Check the local source tree before using it for a build.
check_source() {
    local missing=()
    local entry path
    while IFS= read -r entry; do
        [[ -z $entry || $entry == \#* ]] && continue
        path="$source_dir/${entry}"
        if [[ $entry == */ ]]; then
            [[ -d $path ]] && [[ -n $(ls -A "$path" 2>/dev/null) ]] || missing+=("$entry")
        else
            [[ -f $path ]] || missing+=("$entry")
        fi
    done <"$manifest"
    ((${#missing[@]} == 0)) && return 0
    printf '%s\n' "${missing[@]}"
}

if ((force_build)); then
    archive=""
    image_url=""
elif [[ -z $archive ]]; then
    archive=$(find_archive || true)
fi

echo "== 镜像归档 =="
if [[ -n $archive ]]; then
    echo "FOUND $archive（$(du -h "$archive" | cut -f1)）"
else
    echo "MISS  未找到 .tar 归档"
fi

echo
echo "== 源码 =="
if [[ -d $source_dir ]]; then
    mapfile -t missing < <(check_source)
    if ((${#missing[@]} == 0)); then
        echo "FOUND $source_dir（清单齐全）"
    else
        echo "PART  $source_dir 缺少 ${#missing[@]} 项："
        printf '        %s\n' "${missing[@]}"
    fi
else
    echo "MISS  源码目录不存在：$source_dir"
    missing=()
fi

echo
if ((do_check)); then
    if [[ -n $archive ]]; then
        echo "下一步：验证并下发 —— fetch.sh 已完成一半，接着用 push.sh --image-tar <归档>"
    elif ((${#missing[@]} == 0)); then
        echo "下一步：源码齐全，执行 fetch.sh 即按源码构建镜像（默认构建，--no-build 可只检查）"
    elif [[ -n $image_url && ! $image_url =~ TODO ]]; then
        echo "下一步：无源码但有镜像地址，可执行 fetch.sh --image-url <地址>"
    else
        echo "下一步：镜像与源码都不可用，需向用户索取地址或文件"
        exit 4
    fi
    exit 0
fi

# Verify a local archive and skip the build.
if [[ -n $archive ]]; then
    verify_archive "$archive"
    echo
    print_result "$archive"
    exit 0
fi

# Try the configured download when no local archive is present.
if [[ -n $image_url ]]; then
    is_placeholder "$image_url" && die "镜像地址仍是占位符，请填写 sources.env 或传真实地址" 2
    mkdir -p "$dist"
    name=demo-ros2-slam-robot-humble-arm64.tar
    runtime=demo-ros2-slam-robot-m2-runtime.tar.gz
    for file in "$name" "$name.sha256" "$runtime" "$runtime.sha256"; do
        curl -fL --retry 3 --progress-bar -o "$dist/$file.part" "${image_url%/*}/$file" || die "下载失败：$file" 5
        mv "$dist/$file.part" "$dist/$file"
    done
    verify_archive "$dist/$name"
    echo
    print_result "$dist/$name"
    exit 0
fi

# Fall back to building from source.
if [[ ! -d $source_dir ]]; then
    if [[ -n $repo_url ]] && ! is_placeholder "$repo_url"; then
        command -v git >/dev/null || die "未安装 git" 4
        log "克隆源码：$repo_url"
        git clone --depth 1 "$repo_url" "$source_dir" || die "克隆失败" 4
    else
        die "没有镜像归档，也没有源码。请向用户索取镜像地址或源码仓库地址，填入 sources.env" 4
    fi
fi

is_git=0
git -C "$source_dir" rev-parse --is-inside-work-tree >/dev/null 2>&1 && is_git=1

mapfile -t missing < <(check_source)
if ((${#missing[@]} > 0)); then
    echo "== 补全缺失文件 =="
    if ((is_git)); then
        log "源码是 git 工作区，尝试从仓库恢复"
        git -C "$source_dir" checkout -- "${missing[@]}" || die "git 恢复失败，请检查源码完整性" 4
        mapfile -t missing < <(check_source)
    elif [[ -n $repo_url ]] && ! is_placeholder "$repo_url"; then
        log "从 $repo_url 拉取缺项补全"
        tmp=$(mktemp -d)
        trap 'rm -rf "$tmp"' EXIT
        git clone --depth 1 "$repo_url" "$tmp/repo" >/dev/null 2>&1 || die "克隆仓库失败" 4
        base="$tmp/repo/demo-ros2-slam-robot"
        [[ -d $base ]] || base="$tmp/repo"
        for entry in "${missing[@]}"; do
            [[ -e $base/$entry ]] || die "仓库中也没有 $entry，无法补全" 4
            mkdir -p "$(dirname "$source_dir/$entry")"
            cp -a "$base/$entry" "$source_dir/$entry"
        done
        mapfile -t missing < <(check_source)
    fi
    ((${#missing[@]} == 0)) || die "源码缺少 ${#missing[@]} 项且无法自动补全：${missing[*]}" 4
    log "缺失项已补全"
fi

echo "== 源码一致性 =="
if ((is_git)); then
    changed=$(git -C "$source_dir" status --porcelain --untracked-files=no | head -20 || true)
    if [[ -z $changed ]]; then
        echo "SAME  源码与仓库一致（git 工作区无改动）"
    else
        echo "DIFF  源码与仓库不一致："
        printf '%s\n' "$changed"
        if ((allow_modified == 0)); then
            die "源码有本地改动，须客户确认后再加 --allow-modified 重新执行" 3
        fi
        log "客户已确认，按 --allow-modified 继续"
    fi
else
    echo "UNKNOWN  非 git 源码，无法与仓库比对"
    if ((allow_modified == 0)); then
        die "无法确认源码与仓库一致，须客户确认后再加 --allow-modified 重新执行" 3
    fi
fi

if ((do_build == 0)); then
    echo
    echo "源码已就绪（--no-build 模式未构建），去掉 --no-build 即可构建镜像"
    exit 0
fi

docker buildx version >/dev/null 2>&1 || die "需要 docker buildx（含 QEMU 的 ARM64 构建）" 4
mkdir -p "$dist"
out="$dist/demo-ros2-slam-robot-humble-arm64.tar"
log "构建 ARM64 镜像（需联网拉取基础镜像，耗时较长）"
docker buildx build --progress plain --platform linux/arm64 \
    --tag demo-ros2-slam-robot:humble-arm64 \
    --output "type=docker,dest=$out" "$source_dir" || die "构建失败" 5
[[ -f $out ]] || die "构建未产出 $out" 5
(cd "$dist" && sha256sum "$(basename "$out")" > "$(basename "$out").sha256")
bash "$source_dir/skills/rover-slam-deploy/scripts/package-runtime.sh" "$dist"
verify_archive "$out"

echo
print_result "$out"
