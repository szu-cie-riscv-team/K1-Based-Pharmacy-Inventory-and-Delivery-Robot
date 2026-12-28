#!/usr/bin/env bash
# Configure the K1 board (DTB, udev, IRQ affinity service, Bluetooth SPP, runtime configs, start script).
set -euo pipefail

BOARD_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=lib/common.sh
source "$BOARD_DIR/lib/common.sh"

usage() {
  cat <<'EOF'
用法: sudo bash 02_configure_board.sh [选项]

校验并安装与 K1Muse 一致的板端配置。默认在执行过程中提示部署路径；路径会以
相对启动脚本/源码目录的形式写入生成的 start_robot.sh，不在文件内写死用户名绝对路径。
默认不修改 env_k1-x.txt、不重启。修改前自动备份到 $HOME/k1-board-backups/<时间>/。

选项:
  --dry-run              只打印计划与路径，不修改板端（可不用 root）
  --skip-bluetooth       不改蓝牙 SPP drop-in
  --skip-runtime-config  不部署运行配置、地图和 start_robot.sh
  --apply-env            显式允许写入 /boot/env_k1-x.txt（默认只校验）
  --reboot               全部完成后重启板端（默认不重启）
  --restore <备份目录>   从指定备份目录回滚
  --config-dir PATH      运行配置部署目录（默认 $HOME/k1muse_config）
  --maps-dir PATH        地图部署目录（默认 $HOME/maps）
  --start-script PATH    生成的启动脚本路径（默认 $HOME/start_robot.sh）
  --source-root PATH     上位机源码根（含 config/，默认本仓库 2.上位机/源码文件）
  --install-prefix PATH  板端 ROS 安装前缀（默认 $HOME/k1_install）
  --fetch-config NAME    默认取送配置（fetch.yaml 或 fetch-restock.yaml，默认 fetch.yaml）
  -h, --help             显示本帮助

环境变量:
  K1_USER_HOME  目标用户 home（sudo 默认取 SUDO_USER 的 home）
  K1_LOG_DIR    日志目录（默认 $HOME/k1-build-logs）
EOF
}

DRY_RUN=0
SKIP_BLUETOOTH=0
SKIP_RUNTIME=0
APPLY_ENV=0
DO_REBOOT=0
RESTORE_DIR=""
CONFIG_DIR=""
MAPS_DIR=""
START_SCRIPT=""
SOURCE_ROOT_ARG=""
INSTALL_PREFIX_ARG=""
FETCH_CONFIG=""

while [[ $# -gt 0 ]]; do
  case "$1" in
    --dry-run) DRY_RUN=1 ;;
    --skip-bluetooth) SKIP_BLUETOOTH=1 ;;
    --skip-runtime-config) SKIP_RUNTIME=1 ;;
    --apply-env) APPLY_ENV=1 ;;
    --reboot) DO_REBOOT=1 ;;
    --restore) [[ $# -ge 2 ]] || die "--restore 需要目录参数"; RESTORE_DIR="$2"; shift ;;
    --config-dir) [[ $# -ge 2 ]] || die "--config-dir 需要路径"; CONFIG_DIR="$2"; shift ;;
    --maps-dir) [[ $# -ge 2 ]] || die "--maps-dir 需要路径"; MAPS_DIR="$2"; shift ;;
    --start-script) [[ $# -ge 2 ]] || die "--start-script 需要路径"; START_SCRIPT="$2"; shift ;;
    --source-root) [[ $# -ge 2 ]] || die "--source-root 需要路径"; SOURCE_ROOT_ARG="$2"; shift ;;
    --install-prefix) [[ $# -ge 2 ]] || die "--install-prefix 需要路径"; INSTALL_PREFIX_ARG="$2"; shift ;;
    --fetch-config) [[ $# -ge 2 ]] || die "--fetch-config 需要文件名"; FETCH_CONFIG="$2"; shift ;;
    -h|--help) usage; exit 0 ;;
    *) die "未知参数: $1（使用 --help 查看用法）" ;;
  esac
  shift
done

TARGET_HOME="$(k1_user_home)"
VERSIONS_FILE="$BOARD_DIR/manifests/versions.json"
EXPECTED_KERNEL="$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["board_config"]["kernel"])' "$VERSIONS_FILE")"
EXPECTED_DTB_SHA="$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["board_config"]["dtb_sha256"])' "$VERSIONS_FILE")"
REPO_DTB="$K1_BOARD_CONFIG_DIR/设备树配置/k1-x_MUSE-Pi-Pro.dtb"
REPO_ENV="$K1_BOARD_CONFIG_DIR/设备树配置/env_k1-x.txt"
KERNEL_RELEASE="$(uname -r)"
BOARD_DTB="/boot/spacemit/${KERNEL_RELEASE}/k1-x_MUSE-Pi-Pro.dtb"
BOARD_ENV="/boot/env_k1-x.txt"
BACKUP_ROOT="$TARGET_HOME/k1-board-backups/$(date +%Y%m%d_%H%M%S)"
MANIFEST="$BACKUP_ROOT/manifest.tsv"

abs_path() { python3 -c 'import os,sys; print(os.path.abspath(os.path.expanduser(sys.argv[1])))' "$1"; }
rel_path()  { python3 -c 'import os,sys; print(os.path.relpath(sys.argv[1], sys.argv[2]))' "$1" "$2"; }

ask_path() {
  local __var="$1" __default="$2" __prompt="$3" __reply=""
  if [[ -n "${!__var}" ]]; then
    return 0
  fi
  if [[ -t 0 ]]; then
    read -r -p "$__prompt [$__default]: " __reply || true
    if [[ -n "${__reply:-}" ]]; then printf -v "$__var" '%s' "$__reply"; else printf -v "$__var" '%s' "$__default"; fi
  else
    printf -v "$__var" '%s' "$__default"
  fi
}

if [[ -n "$RESTORE_DIR" ]]; then
  [[ -d "$RESTORE_DIR" ]] || die "备份目录不存在: $RESTORE_DIR"
  [[ -f "$RESTORE_DIR/manifest.tsv" ]] || die "备份目录缺少 manifest.tsv: $RESTORE_DIR"
  if [[ "$DRY_RUN" == "0" ]]; then require_root; init_log "configure-board-restore"; fi
  while IFS=$'\t' read -r original relative existed; do
    [[ -n "$original" ]] || continue
    if [[ "$DRY_RUN" == "1" ]]; then
      if [[ "$existed" == "1" ]]; then
        printf '[dry-run] 恢复文件 %s <- %s\n' "$original" "$RESTORE_DIR/files/$relative"
      else
        printf '[dry-run] 删除新增文件 %s\n' "$original"
      fi
      continue
    fi
    if [[ "$existed" == "1" ]]; then
      mkdir -p "$(dirname "$original")"
      cp -a "$RESTORE_DIR/files/$relative" "$original"
    else
      rm -f "$original"
    fi
  done < "$RESTORE_DIR/manifest.tsv"
  if [[ "$DRY_RUN" == "0" ]]; then
    have_cmd udevadm && { udevadm control --reload-rules || true; udevadm trigger || true; }
    have_cmd systemctl && { systemctl daemon-reload || true; systemctl try-restart bluetooth.service || true; }
    log "回滚完成: $RESTORE_DIR"
  fi
  exit 0
fi

if [[ "$DRY_RUN" == "0" ]]; then
  require_root
  init_log "configure-board"
fi

# Board identity checks (read-only).
MODEL="$(tr -d '\000' < /proc/device-tree/model 2>/dev/null || true)"
[[ "$MODEL" == *"MUSE-Pi-Pro"* ]] || die "板型不匹配: ${MODEL:-未知}（需要 MUSE-Pi-Pro）"
[[ "$KERNEL_RELEASE" == "$EXPECTED_KERNEL" ]] || die "内核版本 $KERNEL_RELEASE 与目标 $EXPECTED_KERNEL 不一致"
[[ -f "$REPO_DTB" ]] || die "仓库设备树不存在: $REPO_DTB"
[[ "$(sha256_file "$REPO_DTB")" == "$EXPECTED_DTB_SHA" ]] || die "仓库设备树 SHA-256 与清单不一致: $REPO_DTB"
[[ -f "$BOARD_DTB" ]] || die "板端设备树不存在: $BOARD_DTB"
BOARD_DTB_SHA="$(sha256_file "$BOARD_DTB")"
log "板型: $MODEL；内核: $KERNEL_RELEASE；板端 DTB SHA-256: $BOARD_DTB_SHA"

# Interactive path selection (skip when skipped runtime config or paths passed by flags).
if [[ "$SKIP_RUNTIME" == "0" ]]; then
  if [[ -t 0 ]]; then
    printf '\n部署路径（回车采用默认值；脚本写入相对路径，不写死用户绝对路径）\n'
    ask_path START_SCRIPT "$TARGET_HOME/start_robot.sh" "启动脚本路径"
    ask_path CONFIG_DIR "$TARGET_HOME/k1muse_config" "运行配置目录"
    ask_path MAPS_DIR "$TARGET_HOME/maps" "地图目录"
    ask_path SOURCE_ROOT_ARG "$K1_SOURCE_ROOT" "上位机源码根（含 config/）"
    ask_path INSTALL_PREFIX_ARG "$TARGET_HOME/k1_install" "板端 ROS 安装前缀"
    ask_path FETCH_CONFIG "fetch.yaml" "默认取送配置（fetch.yaml/fetch-restock.yaml）"
  fi
  [[ -n "$START_SCRIPT" ]] || START_SCRIPT="$TARGET_HOME/start_robot.sh"
  [[ -n "$CONFIG_DIR" ]] || CONFIG_DIR="$TARGET_HOME/k1muse_config"
  [[ -n "$MAPS_DIR" ]] || MAPS_DIR="$TARGET_HOME/maps"
  [[ -n "$SOURCE_ROOT_ARG" ]] || SOURCE_ROOT_ARG="$K1_SOURCE_ROOT"
  [[ -n "$INSTALL_PREFIX_ARG" ]] || INSTALL_PREFIX_ARG="$TARGET_HOME/k1_install"
  [[ -n "$FETCH_CONFIG" ]] || FETCH_CONFIG="fetch.yaml"
  START_SCRIPT="$(abs_path "$START_SCRIPT")"
  CONFIG_DIR="$(abs_path "$CONFIG_DIR")"
  MAPS_DIR="$(abs_path "$MAPS_DIR")"
  SOURCE_ROOT_ARG="$(abs_path "$SOURCE_ROOT_ARG")"
  INSTALL_PREFIX_ARG="$(abs_path "$INSTALL_PREFIX_ARG")"
  [[ -d "$SOURCE_ROOT_ARG/config" ]] || die "源码根不含 config/ 目录: $SOURCE_ROOT_ARG"
  [[ -f "$SOURCE_ROOT_ARG/config/$FETCH_CONFIG" ]] || die "取送配置不存在: $SOURCE_ROOT_ARG/config/$FETCH_CONFIG"
  [[ -f "$SOURCE_ROOT_ARG/config/maps/pharmacy.c9ec58cfa976.warehouse.json" ]] || die "地图仓库文件缺失"
fi

backup_file() {
  local path="$1"
  if [[ "$DRY_RUN" == "1" ]]; then
    printf '[dry-run] 备份（若存在）: %s\n' "$path"
    return 0
  fi
  if awk -F '\t' -v p="$path" '$1==p{found=1} END{exit !found}' "$MANIFEST" 2>/dev/null; then
    return 0
  fi
  mkdir -p "$BACKUP_ROOT/files"
  if [[ -e "$path" || -L "$path" ]]; then
    local rel="${path#/}"
    mkdir -p "$BACKUP_ROOT/files/$(dirname "$rel")"
    cp -a "$path" "$BACKUP_ROOT/files/$rel"
    printf '%s\t%s\t1\n' "$path" "$rel" >> "$MANIFEST"
  else
    printf '%s\t-\t0\n' "$path" >> "$MANIFEST"
  fi
}

install_managed() {
  local src="$1" dst="$2" mode="${3:-644}"
  if [[ "$DRY_RUN" == "1" ]]; then
    printf '[dry-run] 安装 %s -> %s (mode %s)\n' "$src" "$dst" "$mode"
    return 0
  fi
  backup_file "$dst"
  mkdir -p "$(dirname "$dst")"
  install -m "$mode" "$src" "$dst"
}

if [[ "$DRY_RUN" == "0" ]]; then
  mkdir -p "$BACKUP_ROOT"
  : > "$MANIFEST"
  log "备份目录: $BACKUP_ROOT"
fi

# 1. DTB (backup + install + verify).
if [[ "$BOARD_DTB_SHA" == "$EXPECTED_DTB_SHA" ]]; then
  log "设备树已与仓库一致，跳过替换。"
else
  log "安装设备树 -> $BOARD_DTB"
  install_managed "$REPO_DTB" "$BOARD_DTB" 644
  if [[ "$DRY_RUN" == "0" ]]; then
    [[ "$(sha256_file "$BOARD_DTB")" == "$EXPECTED_DTB_SHA" ]] || die "写入设备树后 SHA-256 不一致"
  fi
fi

# 2. env_k1-x.txt (verify only unless --apply-env).
if [[ -f "$BOARD_ENV" ]] && cmp -s "$REPO_ENV" "$BOARD_ENV"; then
  log "env_k1-x.txt 与仓库一致。"
else
  if [[ "$APPLY_ENV" == "1" ]]; then
    log "写入 env_k1-x.txt -> $BOARD_ENV (--apply-env)"
    install_managed "$REPO_ENV" "$BOARD_ENV" 644
  else
    warn "env_k1-x.txt 与仓库内容不一致；默认不修改，如需写入请加 --apply-env。"
    if [[ "$DRY_RUN" == "0" && -f "$BOARD_ENV" ]]; then
      log "当前板端 env_k1-x.txt:"; sed 's/^/    /' "$BOARD_ENV"
    fi
  fi
fi

# 3. udev rules + RealSense rule.
for rule in 99-ros2-communicate.rules 99-ros2-slam.rules 99-spacemit-tcm.rules; do
  install_managed "$K1_BOARD_CONFIG_DIR/系统配置/udev/$rule" "/etc/udev/rules.d/$rule" 644
done
if [[ -f /etc/udev/rules.d/99-realsense-libusb.rules ]]; then
  log "RealSense udev 规则已存在: /etc/udev/rules.d/99-realsense-libusb.rules"
else
  warn "缺少 /etc/udev/rules.d/99-realsense-libusb.rules（请先运行 01_install_board_deps.sh 安装 librealsense）"
fi
if [[ "$DRY_RUN" == "0" ]]; then
  udevadm control --reload-rules
  udevadm trigger --subsystem-match=tty || true
  udevadm trigger --subsystem-match=usb || true
fi

# 4. IRQ affinity helper/service.
install_managed "$K1_BOARD_CONFIG_DIR/系统配置/scripts/k1-resource-affinity" /usr/local/sbin/k1-resource-affinity 755
install_managed "$K1_BOARD_CONFIG_DIR/系统配置/systemd/k1-resource-affinity.service" /etc/systemd/system/k1-resource-affinity.service 644
if [[ "$DRY_RUN" == "0" ]]; then
  systemctl daemon-reload
  systemctl enable --now k1-resource-affinity.service
  systemctl is-active --quiet k1-resource-affinity.service || warn "k1-resource-affinity.service 未处于 active"
fi

# 5. Bluetooth SPP drop-in.
if [[ "$SKIP_BLUETOOTH" == "1" ]]; then
  log "跳过蓝牙 SPP drop-in (--skip-bluetooth)。"
else
  install_managed "$K1_BOARD_CONFIG_DIR/系统配置/systemd/bluetooth/k1muse-spp.conf" \
    /etc/systemd/system/bluetooth.service.d/k1muse-spp.conf 644
  if [[ "$DRY_RUN" == "0" ]]; then
    systemctl daemon-reload
    systemctl try-restart bluetooth.service || true
  fi
fi

# 6. Runtime configs, maps and generated start_robot.sh.
if [[ "$SKIP_RUNTIME" == "1" ]]; then
  log "跳过运行配置与启动脚本 (--skip-runtime-config)。"
else
  log "部署运行配置 -> $CONFIG_DIR"
  for file in "$K1_BOARD_CONFIG_DIR"/运行配置/*.yaml; do
    install_managed "$file" "$CONFIG_DIR/$(basename "$file")" 644
  done
  log "部署地图 -> $MAPS_DIR"
  for file in "$K1_BOARD_CONFIG_DIR"/运行配置/maps/*; do
    [[ -f "$file" ]] || continue
    install_managed "$file" "$MAPS_DIR/$(basename "$file")" 644
  done

  START_DIR="$(dirname "$START_SCRIPT")"
  SOURCE_REL="$(rel_path "$SOURCE_ROOT_ARG" "$START_DIR")"
  CONFIG_REL="$(rel_path "$CONFIG_DIR" "$START_DIR")"
  MAPS_REL="$(rel_path "$MAPS_DIR" "$START_DIR")"
  if [[ "$INSTALL_PREFIX_ARG" == "$TARGET_HOME/k1_install" ]]; then
    INSTALL_EXPR='$HOME/k1_install'
  else
    INSTALL_EXPR='$START_DIR/'"$(rel_path "$INSTALL_PREFIX_ARG" "$START_DIR")"
  fi
  TMP_START="$(mktemp)"
  cat > "$TMP_START" <<'EOF'
#!/usr/bin/env bash
# Generated by 02_configure_board.sh. Paths are relative to this script; override with K1_* env vars.
set -eo pipefail
START_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
SOURCE_ROOT="${K1_SOURCE_ROOT:-$START_DIR/@SOURCE_REL@}"
CONFIG_DIR="${K1_CONFIG_DIR:-$START_DIR/@CONFIG_REL@}"
MAPS_DIR="${K1_MAPS_DIR:-$START_DIR/@MAPS_REL@}"
K1_INSTALL_PREFIX="${K1_INSTALL_PREFIX:-@INSTALL_EXPR@}"
ROS_SETUP="${ROS_SETUP:-/opt/ros/humble/setup.bash}"
# shellcheck source=/dev/null
source "$ROS_SETUP"
# shellcheck source=/dev/null
source "$K1_INSTALL_PREFIX/setup.bash"
cd "$SOURCE_ROOT"
ros2 launch k1muse_web robot.launch.py \
  config_dir:="$CONFIG_DIR" \
  fetch_config_file:="$CONFIG_DIR/@FETCH_CONFIG@" \
  warehouse_config_file:="$MAPS_DIR/pharmacy.c9ec58cfa976.warehouse.json" \
  survey_config_file:="$CONFIG_DIR/survey.yaml" \
  web_config:="$CONFIG_DIR/web.yaml" \
  camera_params_file:="$CONFIG_DIR/camera_front.yaml" \
  voice_input_params:="$CONFIG_DIR/voice_input.yaml" \
  voice_command_params:="$CONFIG_DIR/voice_command.yaml" \
  yolo_params:="$CONFIG_DIR/yolo.yaml" \
  ocr_params:="$CONFIG_DIR/ocr.yaml" \
  depth_params_file:="$CONFIG_DIR/depth.yaml" \
  target_transform_params_file:="$CONFIG_DIR/target_transform.yaml" \
  cv_params_file:="$CONFIG_DIR/cv.yaml" \
  enable_ocr:=true enable_voice:=true voice_backend:=config \
  start_at_origin_empty:=true 2>&1 | tee "$START_DIR/k1-robot.log"
EOF
  python3 - "$TMP_START" "$SOURCE_REL" "$CONFIG_REL" "$MAPS_REL" "$INSTALL_EXPR" "$FETCH_CONFIG" <<'PY'
import sys
path = sys.argv[1]
fields = {'@SOURCE_REL@': sys.argv[2], '@CONFIG_REL@': sys.argv[3], '@MAPS_REL@': sys.argv[4], '@INSTALL_EXPR@': sys.argv[5], '@FETCH_CONFIG@': sys.argv[6]}
text = open(path, encoding='utf-8').read()
for key, value in fields.items():
    text = text.replace(key, value)
open(path, 'w', encoding='utf-8', newline='\n').write(text)
PY
  if [[ "$DRY_RUN" == "1" ]]; then
    printf '[dry-run] 生成启动脚本 %s (source_rel=%s, config_rel=%s, maps_rel=%s, install=%s, fetch=%s)\n' \
      "$START_SCRIPT" "$SOURCE_REL" "$CONFIG_REL" "$MAPS_REL" "$INSTALL_EXPR" "$FETCH_CONFIG"
  else
    mkdir -p "$(dirname "$START_SCRIPT")"
    backup_file "$START_SCRIPT"
    install -m 755 "$TMP_START" "$START_SCRIPT"
  fi
  rm -f "$TMP_START"
fi

if [[ "$DRY_RUN" == "0" ]]; then
  log "配置写入完成；备份与回滚清单: $BACKUP_ROOT"
fi

cat <<EOF

重启后请核对（默认不自动重启；加 --reboot 可自动重启）:
  sha256sum $BOARD_DTB
  cat $BOARD_ENV
  for n in d4017300 d4017400; do cat /proc/device-tree/soc/uart@\$n/status; echo; done
  cat /proc/device-tree/soc/pcie@ca800000/status; echo
  ls -l /dev/mymcu /dev/mylidar /dev/myimu
  systemctl status k1-resource-affinity.service --no-pager
  systemctl status bluetooth.service --no-pager
需要回滚时执行:
  sudo bash "$BOARD_DIR/02_configure_board.sh" --restore "$BACKUP_ROOT"
EOF

if [[ "$DO_REBOOT" == "1" ]]; then
  if [[ "$DRY_RUN" == "1" ]]; then
    printf '[dry-run] 将执行 systemctl reboot\n'
  else
    log "执行重启..."
    systemctl reboot
  fi
fi
