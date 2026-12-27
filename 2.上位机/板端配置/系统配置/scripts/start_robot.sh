#!/usr/bin/env bash
# Run only with the robot at the saved map origin, original heading and empty transport slots.
# Preparation resets odometry and may move the arm; business commands may move the robot.
set -e
set -o pipefail
source /opt/ros/humble/setup.bash
source /home/bianbu/k1_install/setup.bash

K1_CONFIG_DIR=/home/bianbu/k1muse_config
ros2 launch k1muse_web robot.launch.py \
  config_dir:="$K1_CONFIG_DIR" \
  fetch_config_file:="$K1_CONFIG_DIR/fetch.yaml" \
  warehouse_config_file:=/home/bianbu/maps/test2.c9ec58cfa976.warehouse.json \
  survey_config_file:="$K1_CONFIG_DIR/survey.yaml" \
  web_config:="$K1_CONFIG_DIR/web.yaml" \
  camera_params_file:="$K1_CONFIG_DIR/camera_front.yaml" \
  voice_input_params:="$K1_CONFIG_DIR/voice_input.yaml" \
  voice_command_params:="$K1_CONFIG_DIR/voice_command.yaml" \
  yolo_params:="$K1_CONFIG_DIR/yolo.yaml" \
  depth_params_file:="$K1_CONFIG_DIR/depth.yaml" \
  target_transform_params_file:="$K1_CONFIG_DIR/target_transform.yaml" \
  cv_params_file:="$K1_CONFIG_DIR/cv.yaml" \
  start_at_origin_empty:=true \
  enable_voice:=true voice_backend:=config \
  2>&1 | tee /home/bianbu/asr-chain-cloud.log
