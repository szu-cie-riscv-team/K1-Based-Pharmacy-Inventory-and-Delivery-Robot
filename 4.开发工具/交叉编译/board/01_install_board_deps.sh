#!/usr/bin/env bash
# One-shot board dependency / model / frontend installer for K1Muse (Bianbu 2.3.5, K1, ROS 2 Humble).
set -euo pipefail

BOARD_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=lib/common.sh
source "$BOARD_DIR/lib/common.sh"

usage() {
  cat <<'EOF'
用法: sudo bash 01_install_board_deps.sh [选项]

在 K1 板端安装 K1Muse 上位机编译与运行所需依赖、构建固定版本的非 apt 依赖、
构建前端静态资源并下载官方模型。默认会修改系统（apt、/usr、/opt、用户目录），
重复运行会跳过已满足的步骤。--check 为只读校验。

选项:
  --check               只读校验并打印缺失项，不修改系统、不联网
  --skip-custom-deps    跳过 ORT / AI SDK / sherpa / librealsense / robot_localization / llama.cpp
  --skip-models         跳过官方模型下载与校验
  --skip-frontend       跳过前端 npm 构建
  --force-custom-deps   忽略已安装判断，重新构建并安装全部自定义依赖
  --jobs N              并行编译线程数（默认 nproc）
  -h, --help            显示本帮助

环境变量:
  K1_DEPS_DIR   下载/源码/构建缓存目录（默认 $HOME/k1-deps）
  K1_AI_SDK_DIR AI SDK 检出与 staging 目录（默认 $HOME/AI_SDK/ai-sdk）
  K1_USER_HOME  目标用户 home（sudo 默认取 SUDO_USER 的 home）
  K1_LOG_DIR    日志目录（默认 $HOME/k1-build-logs）
EOF
}

CHECK_ONLY=0
SKIP_CUSTOM=0
SKIP_MODELS=0
SKIP_FRONTEND=0
FORCE_CUSTOM=0
JOBS=""
while [[ $# -gt 0 ]]; do
  case "$1" in
    --check) CHECK_ONLY=1 ;;
    --skip-custom-deps) SKIP_CUSTOM=1 ;;
    --skip-models) SKIP_MODELS=1 ;;
    --skip-frontend) SKIP_FRONTEND=1 ;;
    --force-custom-deps) FORCE_CUSTOM=1 ;;
    --jobs) [[ $# -ge 2 ]] || die "--jobs 需要参数"; JOBS="$2"; shift ;;
    -h|--help) usage; exit 0 ;;
    *) die "未知参数: $1（使用 --help 查看用法）" ;;
  esac
  shift
done

TARGET_HOME="$(k1_user_home)"
DEPS_ROOT="${K1_DEPS_DIR:-$TARGET_HOME/k1-deps}"
ARCHIVES="$DEPS_ROOT/archives"
SRC="$DEPS_ROOT/src"
BUILD="$DEPS_ROOT/build"
AI_SDK_DIR="${K1_AI_SDK_DIR:-$TARGET_HOME/AI_SDK/ai-sdk}"
AI_SDK_STAGING="$AI_SDK_DIR/output/staging"
SHERPA_PREFIX="/opt/k1muse-deps/sherpa-onnx/1.13.1"
VERSIONS_FILE="$BOARD_DIR/manifests/versions.json"
MODELS_MANIFEST="$BOARD_DIR/manifests/models.json"
CONFIG_ROOT="$K1_SOURCE_ROOT/config"
FRONTEND_DIR="$K1_SOURCE_ROOT/apps/k1muse_web"
WEB_INDEX="$K1_SOURCE_ROOT/ros2_ws/src/k1muse_web/web/index.html"
JOBS="${JOBS:-$(nproc 2>/dev/null || echo 4)}"
export DEBIAN_FRONTEND=noninteractive

vget() {
  python3 - "$VERSIONS_FILE" "$@" <<'PY'
import json, sys
value = json.load(open(sys.argv[1], encoding='utf-8'))
for key in sys.argv[2:]:
    value = value[key]
print(value)
PY
}

APT_PACKAGES=(
  build-essential cmake pkg-config ninja-build patch git git-lfs
  curl ca-certificates wget unzip zip zstd jq
  python3-pip python3-setuptools python3-yaml python3-numpy python3-colcon-common-extensions
  libyaml-cpp-dev nlohmann-json3-dev libcurl4-openssl-dev libasound2-dev
  libfftw3-dev libsndfile1-dev libssl-dev zlib1g-dev
  libwebsocketpp-dev libasio-dev rapidjson-dev libnanoflann-dev
  libusb-1.0-0-dev libudev-dev libjpeg-dev libpng-dev libtiff-dev libeigen3-dev
  opencv-spacemit eigen-spacemit openblas-spacemit
  nodejs npm
  ros-humble-ros-base ros-humble-rosidl-default-generators ros-dev-tools
  ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-slam-toolbox
  ros-humble-vision-msgs ros-humble-xacro ros-humble-robot-state-publisher ros-humble-rviz2
  ros-humble-diagnostic-updater ros-humble-image-transport ros-humble-image-geometry
  ros-humble-cv-bridge ros-humble-rosbag2-cpp ros-humble-resource-retriever
  ros-humble-rosgraph-msgs ros-humble-fastcdr ros-humble-ros-environment
)
FORBIDDEN_APT=(
  ros-humble-robot-localization
  ros-humble-librealsense2
  ros-humble-realsense2-camera
)

# ---------- read-only checks ----------

apt_missing() {
  local pkg
  for pkg in "${APT_PACKAGES[@]}"; do
    if ! dpkg-query -W -f='${Status}\n' "$pkg" 2>/dev/null | grep -q '^install ok installed$'; then
      printf '%s\n' "$pkg"
    fi
  done
}

ort_ok() {
  [[ -f /usr/include/onnxruntime_cxx_api.h && -f /usr/include/spacemit_ort_env.h \
     && -e /usr/lib/libonnxruntime.so && -e /usr/lib/libspacemit_ep.so ]]
}

asr_ok() {
  [[ -f "$AI_SDK_STAGING/include/asr_service.h" \
     && -f "$AI_SDK_STAGING/include/vad_service.h" ]] || return 1
  local lib rel
  for rel in lib/libasr.a lib/libstt.a lib/libsensevoice.a lib/libzipformer.a \
             lib/libkaldi-native-fbank-core.a lib/libkissfft-float.a \
             lib/libvad.a lib/libsilero_vad.a; do
    [[ -f "$AI_SDK_STAGING/$rel" ]] || return 1
  done
  grep -q 'ep_intra_thread_affinity' "$AI_SDK_STAGING/include/asr_service.h"
}

sherpa_ok() {
  [[ -f "$SHERPA_PREFIX/lib/cmake/K1MuseSherpa/K1MuseSherpaConfig.cmake" \
     && -f "$SHERPA_PREFIX/include/sherpa-onnx/csrc/keyword-spotter.h" ]] || return 1
  local lib
  for lib in libsherpa-onnx-core.a libkaldi-decoder-core.a libsherpa-onnx-kaldifst-core.a \
             libsherpa-onnx-fstfar.a libsherpa-onnx-fst.a libssentencepiece_core.a; do
    [[ -f "$SHERPA_PREFIX/lib/$lib" ]] || return 1
  done
}

realsense_ok() {
  [[ -e /usr/local/lib/librealsense2.so \
     && -f /usr/local/lib/cmake/realsense2/realsense2Config.cmake \
     && -f /usr/local/include/librealsense2/rs.hpp ]]
}

robot_ok() {
  [[ -f /opt/ros/humble/share/robot_localization/package.xml \
     && -f /opt/ros/humble/share/robot_localization/cmake/robot_localizationConfig.cmake ]] \
    && grep -q '<version>3.5.4</version>' /opt/ros/humble/share/robot_localization/package.xml
}

llama_ok() {
  [[ -f /usr/include/llama.h && -f /usr/include/llama-cpp.h \
     && -f /usr/include/ggml.h && -f /usr/include/gguf.h ]] || return 1
  local lib
  for lib in libllama.so libllama-common.so libggml.so libggml-base.so libggml-cpu.so libggml-spacemit.so; do
    [[ -e "/usr/lib/$lib" ]] || return 1
  done
}

frontend_ok() {
  [[ -f "$WEB_INDEX" ]]
}

run_check() {
  local failed=0 missing pkg
  printf '\n== apt packages ==\n'
  missing="$(apt_missing || true)"
  if [[ -n "$missing" ]]; then
    failed=1
    while IFS= read -r pkg; do printf 'MISSING apt: %s\n' "$pkg"; done <<< "$missing"
  else
    printf 'OK apt: %d 个软件包均已安装\n' "${#APT_PACKAGES[@]}"
  fi

  printf '\n== custom dependencies ==\n'
  if [[ "$SKIP_CUSTOM" == "1" ]]; then
    printf 'SKIP custom dependencies (--skip-custom-deps)\n'
  else
    local pair
    for pair in "ORT/EP 2.0.8:ort_ok" "AI SDK ASR/VAD:asr_ok" "sherpa-onnx 1.13.1:sherpa_ok" \
                "librealsense 2.58.2:realsense_ok" "robot_localization 3.5.4:robot_ok" \
                "llama.cpp 0.2.2:llama_ok"; do
      if "${pair#*:}"; then printf 'OK %s\n' "${pair%%:*}"; else printf 'MISSING %s\n' "${pair%%:*}"; failed=1; fi
    done
  fi

  printf '\n== frontend ==\n'
  if [[ "$SKIP_FRONTEND" == "1" ]]; then
    printf 'SKIP frontend (--skip-frontend)\n'
  elif frontend_ok; then
    printf 'OK frontend: %s\n' "$WEB_INDEX"
  else
    printf 'MISSING frontend: %s\n' "$WEB_INDEX"
    failed=1
  fi

  printf '\n== models ==\n'
  if [[ "$SKIP_MODELS" == "1" ]]; then
    printf 'SKIP models (--skip-models)\n'
  else
    if ! python3 "$BOARD_DIR/lib/models.py" --manifest "$MODELS_MANIFEST" \
         --config-root "$CONFIG_ROOT" --check; then
      failed=1
    fi
  fi

  if [[ "$failed" == "0" ]]; then
    printf '\n检查完成：全部满足。\n'
    return 0
  fi
  printf '\n检查完成：存在缺失项。安装请运行 sudo bash %s\n' "$(basename "$0")"
  return 1
}

# ---------- install steps ----------

install_apt() {
  local missing=() pkg plan
  while IFS= read -r pkg; do
    [[ -n "$pkg" ]] && missing+=("$pkg")
  done < <(apt_missing || true)
  if [[ ${#missing[@]} -eq 0 ]]; then
    log "apt 软件包已齐全，跳过。"
    return 0
  fi
  log "安装 ${#missing[@]} 个缺失 apt 包: ${missing[*]}"
  apt-get update
  plan="$(mktemp)"
  LC_ALL=C apt-get -s install -y "${missing[@]}" >"$plan" 2>&1 || { cat "$plan"; rm -f "$plan"; die "apt 模拟安装失败"; }
  for pkg in "${FORBIDDEN_APT[@]}"; do
    if grep -qE "^Inst ${pkg}( |$)" "$plan"; then
      rm -f "$plan"
      die "apt 计划安装冲突包 ${pkg}（应由源码构建提供）；已中止，请检查依赖关系。"
    fi
  done
  rm -f "$plan"
  apt-get install -y "${missing[@]}"
  log "apt 安装完成。"
}

install_ort() {
  if [[ "$FORCE_CUSTOM" != "1" ]] && ort_ok; then
    log "ORT/EP 2.0.8 已存在，跳过。"
    return 0
  fi
  local tag url sha archive tmp top actual_ort actual_ep providers
  tag="$(vget ort tag)"
  url="$(vget ort url)"
  sha="$(vget ort archive_sha256)"
  archive="$ARCHIVES/spacemit-ort-2.0.8+${tag}.tar.gz"
  download_file "$url" "$archive"
  [[ "$(sha256_file "$archive")" == "$sha" ]] || die "ORT 归档 SHA-256 不一致: $archive"
  tmp="$(mktemp -d)"
  trap 'rm -rf "${tmp:-}"' RETURN
  tar -xzf "$archive" -C "$tmp"
  top="$(find "$tmp" -mindepth 1 -maxdepth 1 -type d | head -n 1)"
  [[ -n "$top" ]] || die "ORT 归档结构异常"
  install -d /usr/include /usr/lib
  install -m 644 "$top"/include/*.h /usr/include/
  actual_ort="$(basename "$(find "$top/lib" -maxdepth 1 -type f -name 'libonnxruntime.so.1*' | head -n 1)")"
  actual_ep="$(basename "$(find "$top/lib" -maxdepth 1 -type f -name 'libspacemit_ep.so.2.0.8*' | head -n 1)")"
  [[ -n "$actual_ort" && -n "$actual_ep" ]] || die "ORT 归档缺少库文件"
  install -m 644 "$top/lib/$actual_ort" "$top/lib/$actual_ep" \
    "$top/lib/libonnxruntime_providers_shared.so" /usr/lib/
  ln -sfn "$actual_ort" /usr/lib/libonnxruntime.so.1
  ln -sfn 'libonnxruntime.so.1' /usr/lib/libonnxruntime.so
  ln -sfn "$actual_ep" /usr/lib/libspacemit_ep.so.2
  ln -sfn 'libspacemit_ep.so.2' /usr/lib/libspacemit_ep.so
  ldconfig
  log "ORT/EP 已安装到 /usr（tag=$tag）。"
}

build_ai_sdk() {
  if [[ "$FORCE_CUSTOM" != "1" ]] && asr_ok; then
    log "AI SDK ASR/VAD 已存在，跳过。"
    return 0
  fi
  local patch_dir="$BOARD_DIR/patches"
  fetch_source_archive "ai-sdk" "$(vget ai_sdk archive_url)" "$SRC/ai-sdk"
  fetch_source_archive "ai-sdk-asr" "$(vget ai_sdk submodules asr archive_url)" "$SRC/ai-sdk/asr"
  fetch_source_archive "ai-sdk-vad" "$(vget ai_sdk submodules vad archive_url)" "$SRC/ai-sdk/vad"
  apply_patch_once "$SRC/ai-sdk/asr" "$patch_dir/asr-sensevoice-ep-affinity.patch"
  apply_patch_once "$SRC/ai-sdk/asr" "$patch_dir/spacemit-sensevoice-verbose-perf.patch"

  rm -rf "$BUILD/ai-sdk-asr" "$BUILD/ai-sdk-vad"
  log "构建 AI SDK ASR -> $AI_SDK_STAGING"
  cmake -S "$SRC/ai-sdk/asr" -B "$BUILD/ai-sdk-asr" \
    -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$AI_SDK_STAGING" \
    -DCMAKE_POSITION_INDEPENDENT_CODE=ON \
    -DBUILD_STREAM_DEMO=OFF -DBUILD_PYTHON_BINDINGS=OFF \
    -DASR_MODEL_FETCH_OFF=ON -DUSE_SPACEMIT_EP=ON
  cmake --build "$BUILD/ai-sdk-asr" --parallel "$JOBS"
  cmake --install "$BUILD/ai-sdk-asr"

  log "构建 AI SDK VAD -> $AI_SDK_STAGING"
  cmake -S "$SRC/ai-sdk/vad" -B "$BUILD/ai-sdk-vad" \
    -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$AI_SDK_STAGING" \
    -DCMAKE_POSITION_INDEPENDENT_CODE=ON \
    -DBUILD_VAD_EXAMPLES=OFF -DBUILD_VAD_PYTHON=OFF -DBUILD_STREAM_DEMO=OFF
  cmake --build "$BUILD/ai-sdk-vad" --parallel "$JOBS"
  cmake --install "$BUILD/ai-sdk-vad"

  asr_ok || die "AI SDK 构建后校验失败，请检查 $AI_SDK_STAGING"
  log "AI SDK ASR/VAD 构建安装完成。"
}

copy_header_tree() {
  local src="$1" dst="$2" file rel
  [[ -d "$src" ]] || die "头文件目录不存在: $src"
  install -d "$dst"
  while IFS= read -r -d '' file; do
    rel="${file#"$src"/}"
    install -Dm644 "$file" "$dst/$rel"
  done < <(find "$src" -type f \( -name '*.h' -o -name '*.hpp' -o -name '*.inc' \) -print0)
}

build_sherpa() {
  if [[ "$FORCE_CUSTOM" != "1" ]] && sherpa_ok; then
    log "sherpa-onnx 1.13.1 已存在，跳过。"
    return 0
  fi
  fetch_source_archive "sherpa-onnx" "$(vget sherpa_onnx archive_url)" "$SRC/sherpa-onnx"
  rm -rf "$BUILD/sherpa-onnx"
  log "构建 sherpa-onnx 1.13.1 静态 core"
  SHERPA_ONNXRUNTIME_INCLUDE_DIR=/usr/include SHERPA_ONNXRUNTIME_LIB_DIR=/usr/lib \
  cmake -S "$SRC/sherpa-onnx" -B "$BUILD/sherpa-onnx" \
    -DCMAKE_BUILD_TYPE=Release -DCMAKE_POSITION_INDEPENDENT_CODE=ON \
    -DCMAKE_C_FLAGS_RELEASE="-O3 -DNDEBUG -ffunction-sections -fdata-sections" \
    -DCMAKE_CXX_FLAGS_RELEASE="-O3 -DNDEBUG -ffunction-sections -fdata-sections" \
    -DCMAKE_INSTALL_PREFIX="$SHERPA_PREFIX" \
    -DBUILD_SHARED_LIBS=OFF -DSHERPA_ONNX_LINK_LIBSTDCPP_STATICALLY=OFF \
    -DSHERPA_ONNX_USE_PRE_INSTALLED_ONNXRUNTIME_IF_AVAILABLE=ON \
    -DSHERPA_ONNX_ENABLE_PYTHON=OFF -DSHERPA_ONNX_ENABLE_TESTS=OFF \
    -DSHERPA_ONNX_ENABLE_PORTAUDIO=OFF -DSHERPA_ONNX_ENABLE_JNI=OFF \
    -DSHERPA_ONNX_ENABLE_C_API=OFF -DSHERPA_ONNX_ENABLE_WEBSOCKET=OFF \
    -DSHERPA_ONNX_ENABLE_BINARY=OFF -DSHERPA_ONNX_ENABLE_TTS=OFF \
    -DSHERPA_ONNX_ENABLE_SPEAKER_DIARIZATION=OFF -DSHERPA_ONNX_ENABLE_GPU=OFF \
    -DSHERPA_ONNX_ENABLE_SPACEMIT=OFF
  cmake --build "$BUILD/sherpa-onnx" --target sherpa-onnx-core --parallel "$JOBS"

  local dep="$BUILD/sherpa-onnx/_deps" lib
  [[ -d "$dep" ]] || die "未找到 sherpa 依赖目录: $dep"
  install -d "$SHERPA_PREFIX/lib" "$SHERPA_PREFIX/include" "$SHERPA_PREFIX/lib/cmake/K1MuseSherpa"
  for lib in libsherpa-onnx-core.a libkaldi-decoder-core.a libsherpa-onnx-kaldifst-core.a \
             libsherpa-onnx-fstfar.a libsherpa-onnx-fst.a libssentencepiece_core.a; do
    [[ -f "$BUILD/sherpa-onnx/lib/$lib" ]] || die "缺少 sherpa 静态库: $lib"
    install -m 644 "$BUILD/sherpa-onnx/lib/$lib" "$SHERPA_PREFIX/lib/$lib"
  done
  rm -rf "$SHERPA_PREFIX/include/sherpa-onnx" "$SHERPA_PREFIX/include/Eigen" \
    "$SHERPA_PREFIX/include/kaldifst" "$SHERPA_PREFIX/include/kaldi-decoder" "$SHERPA_PREFIX/include/fst"
  copy_header_tree "$SRC/sherpa-onnx/sherpa-onnx/csrc" "$SHERPA_PREFIX/include/sherpa-onnx/csrc"
  install -d "$SHERPA_PREFIX/include"
  cp -a "$dep/eigen-src/Eigen" "$SHERPA_PREFIX/include/Eigen"
  copy_header_tree "$dep/kaldifst-src/kaldifst/csrc" "$SHERPA_PREFIX/include/kaldifst/csrc"
  local kaldi_dir
  kaldi_dir="$(find "$dep" -maxdepth 2 -type d -name 'kaldi-decoder' | head -n 1)"
  [[ -n "$kaldi_dir" ]] || die "未找到 kaldi-decoder 头目录"
  copy_header_tree "$kaldi_dir/csrc" "$SHERPA_PREFIX/include/kaldi-decoder/csrc"
  copy_header_tree "$dep/openfst-src/src/include/fst" "$SHERPA_PREFIX/include/fst"
  python3 - "$BOARD_DIR/config/K1MuseSherpaConfig.cmake" \
    "$SHERPA_PREFIX/lib/cmake/K1MuseSherpa/K1MuseSherpaConfig.cmake" \
    "home/bianbu/AI_SDK/ai-sdk/output/staging" "$AI_SDK_REL" <<'PYCFG'
import sys
source, destination, old, new = sys.argv[1:5]
text = open(source, encoding='utf-8').read().replace(old, new)
open(destination, 'w', encoding='utf-8', newline='\n').write(text)
PYCFG
  sherpa_ok || die "sherpa-onnx 安装后校验失败"
  log "sherpa-onnx 安装完成: $SHERPA_PREFIX"
}

build_realsense() {
  if [[ "$FORCE_CUSTOM" != "1" ]] && realsense_ok; then
    log "librealsense 2.58.2 已存在，跳过。"
    return 0
  fi
  fetch_source_archive "librealsense" "$(vget librealsense archive_url)" "$SRC/librealsense"
  apply_patch_once "$SRC/librealsense" "$BOARD_DIR/patches/librealsense-2.58.2-use-system-json.patch"
  rm -rf "$BUILD/librealsense"
  log "构建 librealsense 2.58.2 (RSUSB, 系统 nlohmann_json 3.11.3)"
  cmake -S "$SRC/librealsense" -B "$BUILD/librealsense" \
    -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/usr/local \
    -DFORCE_RSUSB_BACKEND=ON -DBUILD_EXAMPLES=OFF -DBUILD_GRAPHICAL_EXAMPLES=OFF \
    -DBUILD_GLSL_EXTENSIONS=OFF -DBUILD_PYTHON_BINDINGS=OFF -DBUILD_WITH_DDS=OFF \
    -DBUILD_ROSBAG2=OFF -DBUILD_UNIT_TESTS=OFF -DCHECK_FOR_UPDATES=OFF -DBUILD_TOOLS=ON \
    -UNLOHMANN_JSON_SOURCE_DIR -DK1_USE_SYSTEM_JSON=ON
  cmake --build "$BUILD/librealsense" --parallel "$JOBS"
  cmake --install "$BUILD/librealsense"
  mkdir -p "$DEPS_ROOT/backup"
  if [[ -e /etc/udev/rules.d/99-realsense-libusb.rules ]]; then
    cp -a /etc/udev/rules.d/99-realsense-libusb.rules "$DEPS_ROOT/backup/realsense-udev-before-install.rules"
  fi
  install -m 644 "$SRC/librealsense/config/99-realsense-libusb.rules" /etc/udev/rules.d/99-realsense-libusb.rules
  udevadm control --reload-rules || true
  udevadm trigger --action=change --subsystem-match=usb \
    --attr-match=idVendor=8086 --attr-match=idProduct=0b3a || true
  ldconfig
  realsense_ok || die "librealsense 安装后校验失败"
  log "librealsense 2.58.2 安装完成。"
}

build_robot_localization() {
  if [[ "$FORCE_CUSTOM" != "1" ]] && robot_ok; then
    log "robot_localization 3.5.4 已存在，跳过。"
    return 0
  fi
  fetch_source_archive "robot_localization" "$(vget robot_localization archive_url)" "$SRC/robot_localization"
  rm -rf "$BUILD/robot_localization"
  log "构建 robot_localization 3.5.4 并安装到 /opt/ros/humble"
  (
    # shellcheck disable=SC1091
    set +u
    source /opt/ros/humble/setup.bash
    set -u
    cmake -S "$SRC/robot_localization" -B "$BUILD/robot_localization" \
      -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/opt/ros/humble -DBUILD_TESTING=OFF
    cmake --build "$BUILD/robot_localization" --parallel "$JOBS"
    cmake --install "$BUILD/robot_localization"
  )
  ldconfig
  robot_ok || die "robot_localization 安装后校验失败"
  log "robot_localization 3.5.4 安装完成。"
}

build_llama() {
  if [[ "$FORCE_CUSTOM" != "1" ]] && llama_ok; then
    log "llama.cpp 0.2.2 已存在，跳过。"
    return 0
  fi
  fetch_source_archive "llama.cpp" "$(vget llama_cpp archive_url)" "$SRC/llama.cpp"
  apply_patch_once "$SRC/llama.cpp" "$BOARD_DIR/patches/llama-0.2.2-honor-disable-tcm.patch"
  rm -rf "$BUILD/llama.cpp"
  log "构建 llama.cpp 0.2.2（含 TCM 开关补丁）并安装到 /usr"
  cmake -S "$SRC/llama.cpp" -B "$BUILD/llama.cpp" \
    -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/usr \
    -DCMAKE_C_FLAGS_RELEASE="-O3 -DNDEBUG -fno-tree-vectorize -fno-tree-loop-vectorize" \
    -DCMAKE_CXX_FLAGS_RELEASE="-O3 -DNDEBUG -fno-tree-vectorize -fno-tree-loop-vectorize" \
    -DGGML_SPACEMIT=ON -DGGML_CPU_RISCV64_SPACEMIT=ON \
    -DGGML_CPU_REPACK=OFF -DGGML_OPENMP=OFF -DGGML_NATIVE=OFF \
    -DGGML_RVV=ON -DGGML_RV_ZVFH=ON -DGGML_RV_ZFH=ON \
    -DGGML_RV_ZICBOP=ON -DGGML_RV_ZIHINTPAUSE=ON -DGGML_RV_ZBA=ON \
    -DSPERT_DIR=/usr -DSPACEMIT_ORT_DIR=/usr \
    -DLLAMA_BUILD_TESTS=OFF -DLLAMA_BUILD_EXAMPLES=OFF -DLLAMA_BUILD_TOOLS=OFF \
    -DLLAMA_BUILD_SERVER=OFF -DLLAMA_BUILD_APP=OFF -DLLAMA_BUILD_UI=OFF \
    -DLLAMA_TOOLS_INSTALL=OFF -DLLAMA_TESTS_INSTALL=OFF \
    -DLLAMA_BUILD_COMMON=ON -DLLAMA_OPENSSL=OFF -DLLAMA_CURL=OFF
  cmake --build "$BUILD/llama.cpp" --parallel "$JOBS"
  cmake --install "$BUILD/llama.cpp"
  ldconfig
  llama_ok || die "llama.cpp 安装后校验失败"
  log "llama.cpp 0.2.2 安装完成。"
}

run_as_build_user() {
  if [[ "${EUID}" -eq 0 && -n "${SUDO_USER:-}" && "${SUDO_USER}" != "root" ]]; then
    sudo -u "$SUDO_USER" -H env PATH="$PATH" "$@"
  else
    "$@"
  fi
}

build_frontend() {
  if [[ "$SKIP_FRONTEND" == "1" ]]; then
    log "跳过前端构建 (--skip-frontend)。"
    return 0
  fi
  if frontend_ok; then
    log "前端静态资源已存在，跳过。"
    return 0
  fi
  have_cmd node && have_cmd npm || die "缺少 node/npm，请先执行 apt 安装步骤"
  [[ -d "$FRONTEND_DIR" ]] || die "前端源码目录不存在: $FRONTEND_DIR"
  log "构建前端: $FRONTEND_DIR"
  (
    cd "$FRONTEND_DIR"
    run_as_build_user npm ci
    run_as_build_user npm run build
  )
  [[ -f "$WEB_INDEX" ]] || die "前端构建后未生成 $WEB_INDEX"
  log "前端构建完成: $WEB_INDEX"
}

run_models() {
  if [[ "$SKIP_MODELS" == "1" ]]; then
    log "跳过模型下载 (--skip-models)。"
    return 0
  fi
  log "校验/下载官方模型到 $CONFIG_ROOT/models"
  local extra=()
  [[ "$FORCE_CUSTOM" == "1" ]] && extra+=(--force)
  python3 "$BOARD_DIR/lib/models.py" --manifest "$MODELS_MANIFEST" \
    --config-root "$CONFIG_ROOT" --cache "$DEPS_ROOT/cache/models" "${extra[@]}"
}

main() {
  if [[ "$CHECK_ONLY" == "1" ]]; then
    run_check
    exit $?
  fi
  require_root
  init_log "install-board-deps"
  log "目标用户 home: $TARGET_HOME；缓存: $DEPS_ROOT；并行: $JOBS"
  mkdir -p "$DEPS_ROOT" "$ARCHIVES" "$SRC" "$BUILD"
  install_apt
  install_ort
  if [[ "$SKIP_CUSTOM" == "1" ]]; then
    log "跳过自定义依赖 (--skip-custom-deps)。"
  else
    build_ai_sdk
    build_sherpa
    build_realsense
    build_robot_localization
    build_llama
  fi
  build_frontend
  run_models
  ldconfig
  k1_chown_cache "$DEPS_ROOT"
  k1_chown_cache "$TARGET_HOME/k1-build-logs"
  if [[ -d "$AI_SDK_DIR" ]]; then k1_chown_cache "$AI_SDK_DIR"; fi
  if [[ "${EUID}" -eq 0 && -n "${SUDO_USER:-}" && "${SUDO_USER}" != "root" ]]; then
    chown "$SUDO_USER:$SUDO_USER" "$K1_SOURCE_ROOT/ros2_ws/src/k1muse_web/web" \
      "$FRONTEND_DIR/node_modules" 2>/dev/null || true
  fi
  log "全部安装步骤完成。下一步: sudo bash 02_configure_board.sh"
}

main "$@"
