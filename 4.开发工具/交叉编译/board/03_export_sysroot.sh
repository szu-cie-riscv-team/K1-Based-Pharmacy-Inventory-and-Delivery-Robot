#!/usr/bin/env bash
# Export a read-only K1 board development sysroot archive for WSL cross compilation.
set -euo pipefail

BOARD_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=lib/common.sh
source "$BOARD_DIR/lib/common.sh"

usage() {
  cat <<'EOF'
用法: bash 03_export_sysroot.sh [选项]

以普通用户只读打包板端开发依赖，输出 sysroot 归档、sha256 sidecar、manifest.json
和 dpkg 包清单。不修改板端系统或配置。推荐在板端存放 Linux 文件系统目录。

选项:
  --output-dir DIR      输出目录（默认 $HOME/k1-sysroot-out）
  --name NAME           归档与快照名（默认 k1-bianbu-<VERSION_ID>-humble-<YYYYMMDD>）
  --format zst|gz|tar   归档格式（默认 zst）
  --force               覆盖同名输出文件
  -h, --help            显示本帮助

环境变量:
  K1_AI_SDK_STAGING  AI SDK staging 路径（默认 $HOME/AI_SDK/ai-sdk/output/staging）
  K1_USER_HOME       目标用户 home（sudo 时默认取 SUDO_USER 的 home）
EOF
}

OUTPUT_DIR=""
NAME=""
FORMAT="zst"
FORCE=0
while [[ $# -gt 0 ]]; do
  case "$1" in
    --output-dir) [[ $# -ge 2 ]] || die "--output-dir 需要路径"; OUTPUT_DIR="$2"; shift ;;
    --name) [[ $# -ge 2 ]] || die "--name 需要名称"; NAME="$2"; shift ;;
    --format) [[ $# -ge 2 ]] || die "--format 需要 zst|gz|tar"; FORMAT="$2"; shift ;;
    --force) FORCE=1 ;;
    -h|--help) usage; exit 0 ;;
    *) die "未知参数: $1（使用 --help 查看用法）" ;;
  esac
  shift
done

[[ "$FORMAT" == "zst" || "$FORMAT" == "gz" || "$FORMAT" == "tar" ]] || die "--format 只支持 zst、gz 或 tar"
have_cmd tar && have_cmd sha256sum && have_cmd python3 || die "缺少 tar/sha256sum/python3"
case "$FORMAT" in
  zst) have_cmd zstd || die "缺少 zstd，请先安装 zstd" ;;
  gz)  have_cmd gzip || die "缺少 gzip" ;;
esac
[[ "$(uname -m)" == "riscv64" ]] || warn "当前架构为 $(uname -m)，该脚本预期在 K1 (riscv64) 板端运行。"

TARGET_HOME="$(k1_user_home)"
OS_VERSION_ID="$(. /etc/os-release 2>/dev/null; printf '%s' "${VERSION_ID:-unknown}")"
OUTPUT_DIR="${OUTPUT_DIR:-$TARGET_HOME/k1-sysroot-out}"
NAME="${NAME:-k1-bianbu-${OS_VERSION_ID}-humble-$(date +%Y%m%d)}"
AI_SDK_STAGING="${K1_AI_SDK_STAGING:-$TARGET_HOME/AI_SDK/ai-sdk/output/staging}"
AI_SDK_STAGING="${AI_SDK_STAGING%/}"
AI_SDK_REL="${AI_SDK_STAGING#/}"

mkdir -p "$OUTPUT_DIR"
OUTPUT_DIR="$(cd "$OUTPUT_DIR" && pwd)"
[[ "$AI_SDK_STAGING" == /* ]] || die "AI SDK staging 必须为绝对路径: $AI_SDK_STAGING"

case "$FORMAT" in
  zst) EXT="tar.zst"; ZARGS=(-I "zstd -T0 -3"); LISTARGS=(-I "zstd -T0 -3" -tf) ;;
  gz)  EXT="tar.gz";  ZARGS=(-I "gzip -6");     LISTARGS=(-I "gzip -6" -tf) ;;
  tar) EXT="tar";     ZARGS=();                 LISTARGS=(-tf) ;;
esac

ARCHIVE="$OUTPUT_DIR/$NAME.$EXT"
SIDECAR="$ARCHIVE.sha256"
MANIFEST_OUT="$OUTPUT_DIR/$NAME.manifest.json"
PACKAGES_OUT="$OUTPUT_DIR/$NAME.packages.tsv"
if [[ "$FORCE" != "1" ]]; then
  for existing in "$ARCHIVE" "$SIDECAR" "$MANIFEST_OUT" "$PACKAGES_OUT"; do
    [[ -e "$existing" ]] && die "输出已存在: $existing（使用 --force 覆盖）"
  done
fi

TMPDIR_RUN="$(mktemp -d "${TMPDIR:-/tmp}/k1-export.XXXXXX")"
PART="$OUTPUT_DIR/.${NAME}.${EXT}.part.$$"
cleanup() { rm -rf "$TMPDIR_RUN"; rm -f "$PART"; }
trap cleanup EXIT

# Required target files: keep in sync with WSL prepare_sysroot.py / check_env.py.
REQUIRED=(
  usr/include/stdio.h
  usr/include/python3.12/Python.h
  usr/lib/riscv64-linux-gnu/crt1.o
  usr/lib/riscv64-linux-gnu/libc.so
  usr/lib/riscv64-linux-gnu/libc.so.6
  usr/lib/ld-linux-riscv64-lp64d.so.1
  usr/lib/riscv64-linux-gnu/libstdc++.so.6
  usr/lib/riscv64-linux-gnu/libpython3.12.so
  usr/lib/riscv64-linux-gnu/libyaml-cpp.so
  usr/lib/riscv64-linux-gnu/libQt5Core.so
  usr/share/cmake/nanoflann/nanoflannConfig.cmake
  opt/ros/humble/share/rclcpp/cmake/rclcppConfig.cmake
  opt/ros/humble/lib/librclcpp.so
  opt/ros/humble/share/vision_msgs/cmake/vision_msgsConfig.cmake
  opt/ros/humble/share/robot_localization/package.xml
  opt/ros/humble/share/nav2_bringup/package.xml
  opt/ros/humble/share/slam_toolbox/package.xml
  usr/include/onnxruntime_cxx_api.h
  usr/include/spacemit_ort_env.h
  usr/lib/libonnxruntime.so
  usr/lib/libspacemit_ep.so
  opt/opencv-spacemit/include/opencv4/opencv2/core.hpp
  opt/opencv-spacemit/lib/libopencv_core.so
  opt/k1muse-deps/sherpa-onnx/1.13.1/lib/libsherpa-onnx-core.a
  opt/k1muse-deps/sherpa-onnx/1.13.1/lib/cmake/K1MuseSherpa/K1MuseSherpaConfig.cmake
  opt/k1muse-deps/sherpa-onnx/1.13.1/include/sherpa-onnx/csrc/keyword-spotter.h
  usr/local/lib/librealsense2.so
  usr/local/lib/cmake/realsense2/realsense2Config.cmake
  usr/local/include/librealsense2/rs.hpp
  usr/include/llama.h
  usr/include/llama-cpp.h
  usr/lib/libllama.so
  usr/lib/libllama-common.so
  usr/lib/libggml.so
  usr/lib/libggml-base.so
  usr/lib/libggml-cpu.so
  usr/lib/libggml-spacemit.so
)

AI_SDK_REQUIRED=(
  "${AI_SDK_REL}/include/asr_service.h"
  "${AI_SDK_REL}/include/vad_service.h"
  "${AI_SDK_REL}/lib/libasr.a"
  "${AI_SDK_REL}/lib/libstt.a"
  "${AI_SDK_REL}/lib/libsensevoice.a"
  "${AI_SDK_REL}/lib/libzipformer.a"
  "${AI_SDK_REL}/lib/libvad.a"
  "${AI_SDK_REL}/lib/libsilero_vad.a"
  "${AI_SDK_REL}/lib/libkaldi-native-fbank-core.a"
  "${AI_SDK_REL}/lib/libkissfft-float.a"
)
REQUIRED+=("${AI_SDK_REQUIRED[@]}")

missing=()
for rel in "${REQUIRED[@]}"; do
  [[ -f "/$rel" && -r "/$rel" ]] || missing+=("$rel")
done
if [[ ${#missing[@]} -gt 0 ]]; then
  for rel in "${missing[@]}"; do printf '缺少必需文件: /%s\n' "$rel" >&2; done
  die "板端依赖不完整，请先运行 sudo bash 01_install_board_deps.sh"
fi

ROOTS=(
  lib
  usr/include
  usr/lib
  usr/libexec
  usr/share
  usr/local
  opt/ros/humble
  opt/opencv-spacemit
  opt/k1muse-deps
  usr/bin/python3
  usr/bin/python3.12
  etc/os-release
  etc/alternatives
  etc/ld.so.conf.d
  "${AI_SDK_REL}/include"
  "${AI_SDK_REL}/lib"
)
EXCLUDES=(
  usr/lib/modules
  usr/lib/firmware
  usr/share/doc
  usr/share/doc-base
  usr/share/man
  usr/share/help
  usr/share/info
  usr/share/icons
  usr/share/fonts
  usr/share/locale
  usr/share/locale-langpack
  usr/share/locales
  usr/share/i18n
  usr/share/wallpapers
  usr/share/images
  usr/share/sounds
  usr/share/libreoffice
  usr/share/installed-tests
  usr/share/chrony/chrony.keys
)

: > "$TMPDIR_RUN/roots.txt"
tar_roots=()
for rel in "${ROOTS[@]}"; do
  [[ -e "/$rel" ]] || die "缺少导出根目录: /$rel"
  printf '%s\n' "$rel" >> "$TMPDIR_RUN/roots.txt"
  tar_roots+=("$rel")
done
printf '%s\n' "${EXCLUDES[@]}" > "$TMPDIR_RUN/excludes.txt"
exclude_args=()
for rel in "${EXCLUDES[@]}"; do
  exclude_args+=("--exclude=$rel")
done
exclude_args+=(--exclude=__pycache__ --exclude='*.pyc' --exclude='*.pyo' --exclude=.k1-sysroot-metadata)

: > "$TMPDIR_RUN/required.tsv"
for rel in "${REQUIRED[@]}"; do
  abs="/$rel"
  size="$(stat -Lc %s "$abs")"
  digest="$(sha256sum "$abs" | awk '{print $1}')"
  printf '%s\t%s\t%s\n' "$rel" "$size" "$digest" >> "$TMPDIR_RUN/required.tsv"
done

log "开始导出 sysroot: $ARCHIVE"
log "根目录 ${#tar_roots[@]} 项，排除 ${#EXCLUDES[@]} 项，必需文件 ${#REQUIRED[@]} 项"
start_ts=$SECONDS
tar --create --file "$PART" --directory / --numeric-owner \
  "${ZARGS[@]}" "${exclude_args[@]}" "${tar_roots[@]}"
log "归档写入完成，用时 $((SECONDS - start_ts)) 秒；开始完整性校验"
tar "${LISTARGS[@]}" "$PART" >/dev/null || die "归档完整性校验失败"
mv -f "$PART" "$ARCHIVE"

(
  cd "$OUTPUT_DIR"
  sha256sum "$(basename "$ARCHIVE")" > "$(basename "$SIDECAR")"
)
ARCHIVE_SHA="$(awk '{print $1}' "$SIDECAR")"
ARCHIVE_BYTES="$(stat -c %s "$ARCHIVE")"

python3 "$BOARD_DIR/lib/sysroot_manifest.py" \
  --name "$NAME" --format "$FORMAT" --archive-name "$(basename "$ARCHIVE")" \
  --archive-bytes "$ARCHIVE_BYTES" --archive-sha256 "$ARCHIVE_SHA" \
  --roots-file "$TMPDIR_RUN/roots.txt" \
  --excludes-file "$TMPDIR_RUN/excludes.txt" \
  --required-file "$TMPDIR_RUN/required.tsv" \
  --ai-sdk-rel "$AI_SDK_REL" \
  --manifest-output "$MANIFEST_OUT" --packages-output "$PACKAGES_OUT" \
  || die "manifest 生成失败"

log "导出完成:"
printf '  ARCHIVE=%s\n  BYTES=%s\n  SHA256=%s\n  MANIFEST=%s\n  PACKAGES=%s\n' \
  "$ARCHIVE" "$ARCHIVE_BYTES" "$ARCHIVE_SHA" "$MANIFEST_OUT" "$PACKAGES_OUT"
printf '下一步: 将 %s 与 %s 拷贝到 WSL，运行 wsl/setup_cross_env.sh --sysroot-tar <文件>\n' \
  "$(basename "$ARCHIVE")" "$(basename "$SIDECAR")"
