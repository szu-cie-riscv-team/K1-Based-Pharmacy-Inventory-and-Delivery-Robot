#!/usr/bin/env bash
# Set up the WSL cross-compilation environment for K1Muse from a board-exported sysroot tar.
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
CROSS_DIR="$(cd -- "$SCRIPT_DIR/.." && pwd)"
REPO_ROOT="$(cd -- "$CROSS_DIR/../.." && pwd)"
DEFAULT_SOURCE="$REPO_ROOT/2.上位机/源码文件/ros2_ws/src"
DEFAULT_EXTRA="$CROSS_DIR/extra_ros2"
VERSIONS_FILE="$CROSS_DIR/board/manifests/versions.json"

usage() {
  cat <<'EOF'
用法: bash setup_cross_env.sh --sysroot-tar <板端导出的 sysroot tar> [选项]

在 WSL Ubuntu 22.04 x86_64 中准备 K1 交叉编译环境：
  1) 检查/安装主机依赖（可选调用 install_host_deps.sh）
  2) 下载并校验 SpacemiT 工具链 v1.2.4
  3) 校验 sysroot tar 及其 .sha256 sidecar，解压并整理到 <env-root>/sysroots/<名>
  4) 安装 k1 工具与配置 config/build-k1.ini
  5) 必要时构建前端静态资源
  6) 运行 check_env.py 与 k1 config

选项:
  --sysroot-tar PATH       板端 03_export_sysroot.sh 生成的 tar（必填，需同目录 .sha256）
  --env-root DIR           交叉环境根目录（默认 $HOME/k1-cross；测试可用临时目录）
  --source PATH            上位机源码 ros2_ws/src（默认本仓库 2.上位机/源码文件/ros2_ws/src）
  --extra-source PATH      附带第三方 ROS 包目录（默认本工具 extra_ros2）
  --workspace PATH         k1 构建工作区（默认 $HOME/ros2_ws，必须在 Linux 文件系统）
  --zip PATH               k1 build 输出的 ZIP（默认自动探测 Windows 桌面）
  --name NAME              sysroot 快照名（默认取 tar 文件名去掉后缀）
  --toolchain-archive PATH 本地工具链 tar.xz（避免重复下载）
  --replace                替换同名 sysroot 快照（保留其他历史快照）
  --install-host-deps      主机依赖缺失时自动调用 install_host_deps.sh（不升级已有包）
  --skip-frontend          跳过前端构建检查
  --force-config           重新生成 config/build-k1.ini（覆盖现有配置）
  --link-command           尝试创建 /usr/local/bin/k1 软链接（可交互输入 sudo 密码）
  --no-link-command        不创建 /usr/local/bin/k1 软链接
  -h, --help               显示本帮助
EOF
}

SYSROOT_TAR=""
ENV_ROOT="${K1_CROSS_HOME:-$HOME/k1-cross}"
SOURCE_PATH="$DEFAULT_SOURCE"
EXTRA_PATH="$DEFAULT_EXTRA"
WORKSPACE_PATH="$HOME/ros2_ws"
ZIP_PATH=""
NAME=""
TOOLCHAIN_ARCHIVE=""
REPLACE=0
INSTALL_HOST=0
SKIP_FRONTEND=0
FORCE_CONFIG=0
LINK_MODE="auto"
while [[ $# -gt 0 ]]; do
  case "$1" in
    --sysroot-tar) [[ $# -ge 2 ]] || { echo "--sysroot-tar 需要参数" >&2; exit 2; }; SYSROOT_TAR="$2"; shift ;;
    --env-root) [[ $# -ge 2 ]] || { echo "--env-root 需要参数" >&2; exit 2; }; ENV_ROOT="$2"; shift ;;
    --source) [[ $# -ge 2 ]] || { echo "--source 需要参数" >&2; exit 2; }; SOURCE_PATH="$2"; shift ;;
    --extra-source) [[ $# -ge 2 ]] || { echo "--extra-source 需要参数" >&2; exit 2; }; EXTRA_PATH="$2"; shift ;;
    --workspace) [[ $# -ge 2 ]] || { echo "--workspace 需要参数" >&2; exit 2; }; WORKSPACE_PATH="$2"; shift ;;
    --zip) [[ $# -ge 2 ]] || { echo "--zip 需要参数" >&2; exit 2; }; ZIP_PATH="$2"; shift ;;
    --name) [[ $# -ge 2 ]] || { echo "--name 需要参数" >&2; exit 2; }; NAME="$2"; shift ;;
    --toolchain-archive) [[ $# -ge 2 ]] || { echo "--toolchain-archive 需要参数" >&2; exit 2; }; TOOLCHAIN_ARCHIVE="$2"; shift ;;
    --replace) REPLACE=1 ;;
    --install-host-deps) INSTALL_HOST=1 ;;
    --skip-frontend) SKIP_FRONTEND=1 ;;
    --force-config) FORCE_CONFIG=1 ;;
    --link-command) LINK_MODE=yes ;;
    --no-link-command) LINK_MODE=no ;;
    -h|--help) usage; exit 0 ;;
    *) echo "未知参数: $1" >&2; usage; exit 2 ;;
  esac
  shift
done

log()  { printf '[setup] %s\n' "$*"; }
warn() { printf '[setup] WARN: %s\n' "$*" >&2; }
die()  { printf '[setup] ERROR: %s\n' "$*" >&2; exit 1; }
have_cmd() { command -v "$1" >/dev/null 2>&1; }

to_linux_path() {
  local value="$1"
  if [[ "$value" =~ ^[A-Za-z]:[\\/] ]]; then
    have_cmd wslpath || die "无法转换 Windows 路径（缺 wslpath）: $value"
    wslpath -u "$value"
  elif [[ "$value" == "~"* ]]; then
    printf '%s\n' "${value/#\~/$HOME}"
  else
    python3 -c 'import os,sys; print(os.path.abspath(os.path.expanduser(sys.argv[1])))' "$value"
  fi
}

vget() {
  python3 - "$VERSIONS_FILE" "$@" <<'PY'
import json, sys
value = json.load(open(sys.argv[1], encoding='utf-8'))
for key in sys.argv[2:]:
    value = value[key]
print(value)
PY
}

# ---------- platform and host preflight ----------
OS_ID="$(. /etc/os-release 2>/dev/null; printf '%s' "${ID:-}")"
OS_VERSION_ID="$(. /etc/os-release 2>/dev/null; printf '%s' "${VERSION_ID:-}")"
[[ "$OS_ID" == "ubuntu" && "$OS_VERSION_ID" == "22.04" && "$(uname -m)" == "x86_64" ]] \
  || die "需要 WSL Ubuntu 22.04 x86_64（当前 ${OS_ID:-?} ${OS_VERSION_ID:-?} $(uname -m)）"
[[ -n "$SYSROOT_TAR" ]] || { usage; die "必须提供 --sysroot-tar"; }

ENV_ROOT="$(to_linux_path "$ENV_ROOT")"
WORKSPACE_PATH="$(to_linux_path "$WORKSPACE_PATH")"
SOURCE_PATH="$(to_linux_path "$SOURCE_PATH")"
EXTRA_PATH="$(to_linux_path "$EXTRA_PATH")"
SYSROOT_TAR="$(readlink -f "$SYSROOT_TAR" 2>/dev/null || true)"
[[ -n "$SYSROOT_TAR" && -f "$SYSROOT_TAR" ]] || die "sysroot tar 不存在: $SYSROOT_TAR"
[[ "$ENV_ROOT" != /mnt/* && "$ENV_ROOT" != "/" ]] || die "--env-root 必须位于 WSL Linux 文件系统: $ENV_ROOT"
[[ "$WORKSPACE_PATH" != /mnt/* ]] || die "--workspace 必须位于 WSL Linux 文件系统: $WORKSPACE_PATH"
[[ -d "$SOURCE_PATH" ]] || die "源码目录不存在: $SOURCE_PATH"
[[ -d "$EXTRA_PATH" ]] || die "附带源码目录不存在: $EXTRA_PATH"
python3 - "$SOURCE_PATH" "$EXTRA_PATH" <<'PY' || die "source/extra-source 不能互相包含"
import os, sys
a = os.path.realpath(sys.argv[1]); b = os.path.realpath(sys.argv[2])
assert a != b and not a.startswith(b + os.sep) and not b.startswith(a + os.sep)
PY

missing_host=()
for cmd in cmake make rsync ccache colcon unzip zip zstd pkg-config gcc g++ git patch node npm; do
  have_cmd "$cmd" || missing_host+=("$cmd")
done
for qt in qmake moc rcc uic; do
  [[ -f "/usr/lib/qt5/bin/$qt" ]] || missing_host+=("qt5:$qt")
done
[[ -f /opt/ros/humble/setup.bash ]] || missing_host+=("ros-humble")
node_ok=1
if have_cmd node; then
  major="$(node -p 'parseInt(process.versions.node.split(".")[0],10)' 2>/dev/null || echo 0)"
  [[ "$major" -ge 18 ]] || node_ok=0
else
  node_ok=0
fi
if [[ ${#missing_host[@]} -gt 0 || "$node_ok" == "0" ]]; then
  log "缺少主机依赖: ${missing_host[*]:-node>=18}"
  do_install=0
  if [[ "$INSTALL_HOST" == "1" ]]; then
    do_install=1
  elif [[ -t 0 ]]; then
    read -r -p "是否运行 install_host_deps.sh 安装（不执行 apt upgrade）? [y/N] " answer || true
    [[ "${answer:-}" =~ ^[Yy]$ ]] && do_install=1
  fi
  if [[ "$do_install" == "1" ]]; then
    bash "$SCRIPT_DIR/install_host_deps.sh"
  else
    die "请运行 bash $SCRIPT_DIR/install_host_deps.sh 后重试，或加 --install-host-deps。"
  fi
fi

mkdir -p "$ENV_ROOT/archives" "$ENV_ROOT/toolchains" "$ENV_ROOT/sysroots" \
  "$ENV_ROOT/bin" "$ENV_ROOT/config" "$ENV_ROOT/libexec" "$ENV_ROOT/cache/ccache"

# ---------- toolchain ----------
TC_NAME="$(basename "$(vget toolchain name)")"
TC_URL="$(vget toolchain url)"
TC_SHA="$(vget toolchain sha256)"
TC_DIR="$ENV_ROOT/toolchains/$TC_NAME"
if [[ -x "$TC_DIR/bin/riscv64-unknown-linux-gnu-g++" ]]; then
  log "工具链已存在: $TC_DIR"
else
  TC_ARCHIVE="$ENV_ROOT/archives/${TC_NAME}.tar.xz"
  if [[ -n "$TOOLCHAIN_ARCHIVE" ]]; then
    src_archive="$(readlink -f "$TOOLCHAIN_ARCHIVE" 2>/dev/null || true)"
    [[ -f "$src_archive" ]] || die "本地工具链归档不存在: $TOOLCHAIN_ARCHIVE"
    if [[ "$src_archive" != "$TC_ARCHIVE" ]]; then cp -f "$src_archive" "$TC_ARCHIVE"; fi
  fi
  if [[ ! -s "$TC_ARCHIVE" ]] || [[ "$(sha256sum "$TC_ARCHIVE" | awk '{print $1}')" != "$TC_SHA" ]]; then
    log "下载 SpacemiT 工具链: $TC_URL"
    part="${TC_ARCHIVE}.part.$$"
    curl -fL --retry 3 --retry-delay 2 -o "$part" "$TC_URL" || { rm -f "$part"; die "工具链下载失败"; }
    [[ "$(sha256sum "$part" | awk '{print $1}')" == "$TC_SHA" ]] || { rm -f "$part"; die "工具链 SHA-256 校验失败"; }
    mv -f "$part" "$TC_ARCHIVE"
  else
    log "使用已校验的工具链归档: $TC_ARCHIVE"
  fi
  log "解压工具链 -> $TC_DIR"
  rm -rf "$TC_DIR"
  tar -xJf "$TC_ARCHIVE" -C "$ENV_ROOT/toolchains"
  [[ -x "$TC_DIR/bin/riscv64-unknown-linux-gnu-g++" ]] || die "工具链解压后目录不符合预期: $TC_DIR"
fi

# ---------- sysroot ----------
prepare_args=(--cross-home "$ENV_ROOT" --archive "$SYSROOT_TAR")
[[ -n "$NAME" ]] && prepare_args+=(--name "$NAME")
[[ "$REPLACE" == "1" ]] && prepare_args+=(--replace)
python3 "$SCRIPT_DIR/prepare_sysroot.py" "${prepare_args[@]}" || die "sysroot 准备失败"

# ---------- install k1 tool files ----------
install -m 755 "$SCRIPT_DIR/k1.py" "$ENV_ROOT/bin/k1"
install -m 644 "$SCRIPT_DIR/k1.py" "$ENV_ROOT/libexec/k1.py"
install -m 644 "$SCRIPT_DIR/env-k1.sh" "$ENV_ROOT/env-k1.sh"
install -m 644 "$SCRIPT_DIR/k1-spacemit.cmake" "$ENV_ROOT/config/k1-spacemit.cmake"
install -m 644 "$SCRIPT_DIR/k1-qt-host-tools.cmake" "$ENV_ROOT/config/k1-qt-host-tools.cmake"
install -m 755 "$SCRIPT_DIR/build_k1.sh" "$ENV_ROOT/bin/build_k1.sh"

# ---------- config/build-k1.ini ----------
if [[ -z "$ZIP_PATH" ]]; then
  win_desktop=""
  if have_cmd powershell.exe; then
    win_desktop="$(powershell.exe -NoProfile -Command "[Environment]::GetFolderPath('Desktop')" 2>/dev/null | tr -d '\r\n' || true)"
  fi
  if [[ -n "$win_desktop" ]] && have_cmd wslpath; then
    zip_dir="$(wslpath -u "$win_desktop" | sed 's#/$##')"
    ZIP_PATH="$zip_dir/k1_install.zip"
  else
    ZIP_PATH="$HOME/k1_install.zip"
    warn "未探测到 Windows 桌面路径，zip 默认 $ZIP_PATH；可用 --zip 覆盖。"
  fi
fi
ZIP_PATH="$(to_linux_path "$ZIP_PATH")"
if [[ -f "$ENV_ROOT/config/build-k1.ini" && "$FORCE_CONFIG" != "1" ]]; then
  log "保留已有配置: $ENV_ROOT/config/build-k1.ini（使用 --force-config 可覆盖）"
else
  cat > "$ENV_ROOT/config/build-k1.ini" <<EOF
[paths]
# Generated by setup_cross_env.sh; Linux/Windows paths are both accepted by k1.
source = $SOURCE_PATH
extra_source = $EXTRA_PATH
workspace = $WORKSPACE_PATH
zip = $ZIP_PATH

[build]
jobs = auto
parallel_workers = 4
executor = parallel
ccache = true
zip_level = 1
type = Release
EOF
  log "写入配置: $ENV_ROOT/config/build-k1.ini"
fi

# ---------- frontend ----------
WEB_INDEX="$SOURCE_PATH/k1muse_web/web/index.html"
if [[ "$SKIP_FRONTEND" == "1" ]]; then
  log "跳过前端构建检查 (--skip-frontend)。"
elif [[ -f "$WEB_INDEX" ]]; then
  log "前端静态资源已存在: $WEB_INDEX"
else
  FRONTEND_DIR="$(cd -- "$SOURCE_PATH/../.." && pwd)/apps/k1muse_web"
  [[ -d "$FRONTEND_DIR" ]] || die "前端源码目录不存在: $FRONTEND_DIR"
  log "构建前端 -> $WEB_INDEX"
  (cd "$FRONTEND_DIR" && npm ci && npm run build) || die "前端构建失败"
  [[ -f "$WEB_INDEX" ]] || die "前端构建后未生成 $WEB_INDEX"
fi

# ---------- link k1 command ----------
if [[ "$LINK_MODE" != "no" && "$ENV_ROOT" == "$HOME/k1-cross" ]]; then
  target_link=/usr/local/bin/k1
  if [[ -e "$target_link" || -L "$target_link" ]]; then
    if [[ "$(readlink -f "$target_link" 2>/dev/null || true)" != "$ENV_ROOT/bin/k1" ]]; then
      warn "$target_link 已被其他程序占用；请把 $ENV_ROOT/bin 加入 PATH 或运行完整路径。"
    fi
  elif [[ "$LINK_MODE" == "yes" ]]; then
    sudo ln -sfn "$ENV_ROOT/bin/k1" "$target_link"
  elif [[ -w /usr/local/bin ]]; then
    ln -sfn "$ENV_ROOT/bin/k1" "$target_link"
  elif sudo -n true 2>/dev/null; then
    sudo ln -sfn "$ENV_ROOT/bin/k1" "$target_link"
  else
    warn "未创建 $target_link（需要 sudo）；可将 $ENV_ROOT/bin 加入 PATH，或重跑加 --link-command。"
  fi
fi

# ---------- verify ----------
log "运行环境检查 ..."
K1_CROSS_HOME="$ENV_ROOT" python3 "$SCRIPT_DIR/check_env.py" --cross-home "$ENV_ROOT" \
  || die "check_env.py 检查失败"
log "k1 config:"
K1_CROSS_HOME="$ENV_ROOT" "$ENV_ROOT/bin/k1" config
cat <<EOF

环境准备完成。下一步:
  export K1_CROSS_HOME="$ENV_ROOT"
  "$ENV_ROOT/bin/build_k1.sh"        # 等价于 k1 build，成功后 ZIP 输出到 Windows 桌面
部署到板端:
  unzip -t <k1_install.zip>
  mkdir -p "\$HOME/k1-staging" && unzip <k1_install.zip> -d "\$HOME/k1-staging"
EOF
