#!/usr/bin/env bash
# Optional helper: build K1Muse packages natively on the K1 board (colcon, 7 + extra_ros2).
set -euo pipefail

BOARD_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=lib/common.sh
source "$BOARD_DIR/lib/common.sh"

usage() {
  cat <<'EOF'
用法: bash build_on_board.sh [选项] [-- colcon/CMake 额外参数]

在 K1 板端原生编译 robo_k1 的 7 个包与 extra_ros2 的 6 个第三方包，并安装到
--install-base（默认 $HOME/k1_install）。不会自动运行节点或修改系统配置。
首次使用前请确认 01_install_board_deps.sh 与前端构建已完成。

选项:
  --install-base DIR   安装前缀（默认 $HOME/k1_install）
  --build-base DIR     构建目录（默认 $HOME/k1-board-build）
  --log-base DIR       日志目录（默认 $HOME/k1-board-log）
  --extra-source DIR   附带 ROS 包目录（默认本工具 extra_ros2）
  --packages-select P  只构建指定包（可重复或逗号分隔）
  --jobs N             并行线程数（默认 nproc）
  -h, --help           显示本帮助
EOF
}

INSTALL_BASE="$HOME/k1_install"
BUILD_BASE="$HOME/k1-board-build"
LOG_BASE="$HOME/k1-board-log"
EXTRA_SOURCE="$K1_CROSS_DIR/extra_ros2"
JOBS="$(nproc 2>/dev/null || echo 4)"
SELECTED=()
while [[ $# -gt 0 ]]; do
  case "$1" in
    --install-base) [[ $# -ge 2 ]] || die "--install-base 需要路径"; INSTALL_BASE="$2"; shift ;;
    --build-base) [[ $# -ge 2 ]] || die "--build-base 需要路径"; BUILD_BASE="$2"; shift ;;
    --log-base) [[ $# -ge 2 ]] || die "--log-base 需要路径"; LOG_BASE="$2"; shift ;;
    --extra-source) [[ $# -ge 2 ]] || die "--extra-source 需要路径"; EXTRA_SOURCE="$2"; shift ;;
    --packages-select) [[ $# -ge 2 ]] || die "--packages-select 需要包名"; SELECTED+=("$2"); shift ;;
    --jobs) [[ $# -ge 2 ]] || die "--jobs 需要数字"; JOBS="$2"; shift ;;
    -h|--help) usage; exit 0 ;;
    --) shift; break ;;
    *) die "未知参数: $1（使用 --help 查看用法）" ;;
  esac
  shift
done

[[ -f "$K1_SOURCE_ROOT/ros2_ws/src/k1muse_web/web/index.html" ]] || die "缺少前端产物，请先执行 01_install_board_deps.sh 或构建 apps/k1muse_web"
[[ -d "$EXTRA_SOURCE" ]] || die "附带源码目录不存在: $EXTRA_SOURCE"
have_cmd colcon || die "缺少 colcon，请先运行 01_install_board_deps.sh"
# shellcheck disable=SC1091
set +u
source /opt/ros/humble/setup.bash
set -u

mkdir -p "$INSTALL_BASE" "$BUILD_BASE" "$LOG_BASE"
cmd=(/usr/bin/colcon --log-base "$LOG_BASE" build
  --base-paths "$K1_SOURCE_ROOT/ros2_ws/src" "$EXTRA_SOURCE"
  --build-base "$BUILD_BASE" --install-base "$INSTALL_BASE"
  --merge-install --executor parallel --parallel-workers 4)
if [[ ${#SELECTED[@]} -gt 0 ]]; then
  IFS=',' read -r -a _parts <<< "${SELECTED[*]}"
  cmd+=(--packages-select "${_parts[@]}")
fi
cmd+=(--cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF)
cmd+=("$@")
export MAKEFLAGS="-j${JOBS}" CMAKE_BUILD_PARALLEL_LEVEL="$JOBS"
log "执行: ${cmd[*]}"
"${cmd[@]}"
log "板端编译完成，安装前缀: $INSTALL_BASE"
