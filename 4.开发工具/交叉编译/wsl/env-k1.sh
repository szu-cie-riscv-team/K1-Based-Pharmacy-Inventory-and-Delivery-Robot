#!/usr/bin/env bash
# Source this in a separate terminal used for K1 cross builds.
export K1_CROSS_HOME="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export K1_SYSROOT="$K1_CROSS_HOME/sysroot"
export SPACEMIT_TOOLCHAIN="$K1_CROSS_HOME/toolchains/spacemit-toolchain-linux-glibc-x86_64-v1.2.4"
export K1_TOOLCHAIN_FILE="$K1_CROSS_HOME/config/k1-spacemit.cmake"
export K1_OVERLAY_PREFIX="${K1_OVERLAY_PREFIX:-$K1_CROSS_HOME/ws/install}"
if [[ ! -f "$K1_SYSROOT/usr/include/stdio.h" || ! -x "$SPACEMIT_TOOLCHAIN/bin/riscv64-unknown-linux-gnu-g++" ]]; then
  echo "K1 sysroot/toolchain is not ready: $K1_SYSROOT" >&2
  return 1 2>/dev/null || exit 1
fi
# Keep x86_64 host Python packages for ament/rosidl code generation.
source /opt/ros/humble/setup.bash
export PATH="$SPACEMIT_TOOLCHAIN/bin:$K1_CROSS_HOME/bin:$PATH"
export CC="$SPACEMIT_TOOLCHAIN/bin/riscv64-unknown-linux-gnu-gcc"
export CXX="$SPACEMIT_TOOLCHAIN/bin/riscv64-unknown-linux-gnu-g++"
export CROSS_COMPILE="$SPACEMIT_TOOLCHAIN/bin/riscv64-unknown-linux-gnu-"
export AMENT_PREFIX_PATH="$K1_SYSROOT/opt/ros/humble"
export CMAKE_PREFIX_PATH="$K1_SYSROOT/opt/ros/humble:$K1_SYSROOT/usr:$K1_SYSROOT/usr/local"
export PKG_CONFIG_SYSROOT_DIR="$K1_SYSROOT"
export PKG_CONFIG_LIBDIR="$K1_SYSROOT/usr/lib/riscv64-linux-gnu/pkgconfig:$K1_SYSROOT/usr/lib/pkgconfig:$K1_SYSROOT/usr/share/pkgconfig:$K1_SYSROOT/usr/local/lib/pkgconfig:$K1_SYSROOT/opt/ros/humble/lib/pkgconfig"
unset PKG_CONFIG_PATH
export ROS_DISTRO=humble
export K1_HOST_PYTHON=/usr/bin/python3
echo "K1 sysroot: $K1_SYSROOT"
echo "K1 compiler: $($CC -dumpfullversion)"
