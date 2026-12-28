#!/usr/bin/env bash
# K1Muse 现场启动脚本（与 4.开发工具/交叉编译/board/02_configure_board.sh 生成的默认脚本一致）。
# 仅可在机器人位于地图保存的建图起点、保持初始朝向、夹爪与左右载物台均为空时运行；
# 准备阶段会重置里程并可能动作机械臂与升降，业务命令会驱动机器人移动。
#
# 标准部署布局：本脚本位于 $HOME/start_robot.sh，仓库位于 $HOME/robo_k1，
# 运行配置位于 $HOME/k1muse_config，地图位于 $HOME/maps，安装前缀为 $HOME/k1_install。
# 其他布局请用 K1_SOURCE_ROOT / K1_CONFIG_DIR / K1_MAPS_DIR / K1_INSTALL_PREFIX 覆盖，
# 或直接运行 02_configure_board.sh 按实际目录重新生成本脚本。
set -eo pipefail
START_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
SOURCE_ROOT="${K1_SOURCE_ROOT:-$START_DIR/robo_k1/2.上位机/源码文件}"
CONFIG_DIR="${K1_CONFIG_DIR:-$START_DIR/k1muse_config}"
MAPS_DIR="${K1_MAPS_DIR:-$START_DIR/maps}"
K1_INSTALL_PREFIX="${K1_INSTALL_PREFIX:-$HOME/k1_install}"
ROS_SETUP="${ROS_SETUP:-/opt/ros/humble/setup.bash}"

# shellcheck source=/dev/null
source "$ROS_SETUP"
# shellcheck source=/dev/null
source "$K1_INSTALL_PREFIX/setup.bash"

# 运行配置中的模型路径相对上位机源码根目录
cd "$SOURCE_ROOT"
ros2 launch k1muse_web robot.launch.py \
  config_dir:="$CONFIG_DIR" \
  fetch_config_file:="$CONFIG_DIR/fetch.yaml" \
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
