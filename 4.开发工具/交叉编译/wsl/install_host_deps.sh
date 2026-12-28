#!/usr/bin/env bash
# Install WSL (Ubuntu 22.04 x86_64) host packages for K1Muse cross compilation.
# Does not run apt upgrade and never installs RISC-V ROM packages on the host.
set -euo pipefail

usage() {
  cat <<'EOF'
用法: bash install_host_deps.sh [--check]

在 WSL Ubuntu 22.04 x86_64 主机安装交叉编译所需软件包：构建工具、RSync/zip/zstd、
ccache、Qt5 主机工具、ROS 2 Humble 主机端（仅用于代码生成）与 Node.js 18+。
不会执行 apt upgrade；不安装任何目标 RISC-V 库到主机。--check 只检查缺失项。
EOF
}

CHECK_ONLY=0
if [[ $# -gt 0 ]]; then
  case "$1" in
    --check) CHECK_ONLY=1 ;;
    -h|--help) usage; exit 0 ;;
    *) echo "未知参数: $1" >&2; usage; exit 2 ;;
  esac
fi

source /etc/os-release
if [[ "${ID:-}" != "ubuntu" || "${VERSION_ID:-}" != "22.04" || "$(uname -m)" != "x86_64" ]]; then
  echo "需要在 WSL Ubuntu 22.04 x86_64 主机运行（当前 ${ID:-?} ${VERSION_ID:-?} $(uname -m)）。" >&2
  exit 1
fi

if [[ "${EUID}" -eq 0 ]]; then
  SUDO=()
else
  SUDO=(sudo)
fi

BASE_PACKAGES=(
  locales curl ca-certificates gnupg software-properties-common
  build-essential cmake ninja-build git git-lfs patch pkg-config
  rsync zip unzip zstd ccache file xz-utils
  python3-pip python3-dev python3-setuptools python3-distutils
  python3-empy python3-lark python3-numpy python3-yaml python3-packaging python3-pytest
  qtbase5-dev-tools qt5-qmake-bin
)
ROS_PACKAGES=(
  ros-humble-ros-base ros-humble-rosidl-default-generators ros-dev-tools
)

missing_packages() {
  local pkg
  for pkg in "$@"; do
    dpkg-query -W -f='${Status}\n' "$pkg" 2>/dev/null | grep -q '^install ok installed$' || printf '%s\n' "$pkg"
  done
}

if [[ "$CHECK_ONLY" == "1" ]]; then
  status=0
  missing="$(missing_packages "${BASE_PACKAGES[@]}" "${ROS_PACKAGES[@]}" || true)"
  if [[ -n "$missing" ]]; then
    printf 'MISSING apt: %s\n' $missing
    status=1
  else
    echo 'OK apt: 主机基础包与 ROS 2 Humble 已安装'
  fi
  for cmd in cmake colcon rsync ccache node npm; do
    command -v "$cmd" >/dev/null 2>&1 || { echo "MISSING command: $cmd"; status=1; }
  done
  [[ -f /opt/ros/humble/setup.bash ]] || { echo 'MISSING /opt/ros/humble/setup.bash'; status=1; }
  for qt in qmake moc rcc uic; do
    [[ -f "/usr/lib/qt5/bin/$qt" ]] || { echo "MISSING Qt5 host tool: $qt"; status=1; }
  done
  exit "$status"
fi

if [[ "${EUID}" -ne 0 ]]; then
  echo '需要 sudo 权限，可将 sudo 密码提示后继续。'
fi

"${SUDO[@]}" apt-get update
"${SUDO[@]}" apt-get install -y locales curl ca-certificates gnupg software-properties-common
"${SUDO[@]}" locale-gen en_US.UTF-8
"${SUDO[@]}" update-locale LANG=en_US.UTF-8
export LANG=en_US.UTF-8
"${SUDO[@]}" add-apt-repository -y universe
"${SUDO[@]}" apt-get update

# ROS 2 apt source (Ubuntu jammy), using the official ros-apt-source package.
ros_apt_version="$(curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
  | /usr/bin/python3 -c 'import json,sys; print(json.load(sys.stdin)["tag_name"])')"
[[ -n "$ros_apt_version" ]] || { echo '无法获取 ros-apt-source 版本。' >&2; exit 1; }
ros_deb="$(mktemp --suffix=.deb)"
trap 'rm -f "${ros_deb:-}"' EXIT
curl -fL --retry 3 -o "$ros_deb" \
  "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ros_apt_version}/ros2-apt-source_${ros_apt_version}.jammy_all.deb"
"${SUDO[@]}" dpkg -i "$ros_deb"
rm -f "$ros_deb"
trap - EXIT
"${SUDO[@]}" apt-get update

"${SUDO[@]}" apt-get install -y "${BASE_PACKAGES[@]}" "${ROS_PACKAGES[@]}"

# Ubuntu 22.04 ships Node.js 12; Vite 6 needs Node.js 18+. Install Node.js 20 LTS if needed.
node_major=0
if command -v node >/dev/null 2>&1; then
  node_major="$(node -p 'parseInt(process.versions.node.split(".")[0],10)' 2>/dev/null || echo 0)"
fi
if [[ "${node_major}" -lt 18 ]]; then
  echo '安装 Node.js 20 LTS（NodeSource 官方脚本）...'
  node_setup="$(mktemp --suffix=.sh)"
  trap 'rm -f "${node_setup:-}"' EXIT
  curl -fsSL --retry 3 -o "$node_setup" https://deb.nodesource.com/setup_20.x
  "${SUDO[@]}" bash "$node_setup"
  rm -f "$node_setup"
  trap - EXIT
  "${SUDO[@]}" apt-get update
  "${SUDO[@]}" apt-get install -y nodejs
fi

echo '主机依赖安装完成。接下来运行: bash setup_cross_env.sh --sysroot-tar <板端导出的tar>'
