# k1muse_web

`k1muse_web` 是网页操作台的板端服务包：提供静态网页 HTTP 服务、Foxglove Bridge 启动、`web_operator` 会话/操作槽/地图与仓库状态转发，以及地图/仓库/药名目录的离线文件工具。网页前端源码在 `apps/k1muse_web/`，构建后的静态资源输出到本包 `web/` 目录。

## 结构

| 路径 | 说明 |
| --- | --- |
| `src/web_operator.cpp` | 节点 `web_operator`：控制会话、单操作槽、模式切换、导航/任务/恢复转发、地图与遥测展示 |
| `include/k1muse_web/control.hpp`、`child.hpp` | 单操作槽与子进程/能力辅助 |
| `launch/web.launch.py` | 启动 `web_operator`、`foxglove_bridge` 与 `python3 -m http.server` |
| `launch/robot.launch.py` | 组合启动入口（web、相机、深度、TF、AI、准备节点，可选 CV） |
| `launch/robot_no_voice.launch.py` | 兼容入口：`robot.launch.py` + `enable_voice:=false` |
| `config/web.yaml` | `web_operator` 与 `foxglove_bridge` 参数模板 |
| `scripts/map_helper.py`、`map_store.py` | 地图/标点/仓库/库存文件操作与 PGM 地图哈希校验 |
| `scripts/warehouse_store.py` | 仓库 schema v2 校验、v1 迁移、版本比较与原子保存 |
| `scripts/drug_catalog_store.py` | 药品目录 YAML 规范化、读写与原子替换 |
| `web/` | 前端构建产物（`npm run build` 生成，已被 `.gitignore` 排除） |

## 节点：`web_operator`

主要参数（`config/web.yaml`）：

| 参数 | 默认/说明 |
| --- | --- |
| `maps_directory` | 整机启动时取仓库 JSON 所在目录。独立启动时默认使用 `web.yaml` 的 `config/maps`，相对上位机源码根目录 |
| `serial_device` / `laser_device` | 串口/雷达设备名（launch 透传硬件别名） |
| `use_ekf` | 是否使用 EKF 里程计模式 |
| `navigation_use_composition` | Nav2 是否使用隔离容器（配置文件默认 `false`，launch 默认 `true`） |
| `imu_xyz` / `imu_rpy` | EKF 模式下 IMU 安装位姿 |
| `debug_sequence_echo` | 是否发布接收序号调试话题 |
| `mode_prepare_timeout_sec` | 模式/导航准备超时（默认 60 s） |
| `config_dir`、`voice_config_dir`、`fetch_config_file`、`drug_catalog_file` | 统一配置路径与取送/目录文件 |

发布：

| 话题 | 类型 | 说明 |
| --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/Twist` | 组合模式下的最终速度输出（唯一发布者）；遥控/导航/Manager 局部速度交接后发布 |
| `/k1muse/web/state` | `WebState`（latch） | 模式、就绪、地图、操作槽与结果摘要 |
| `/k1muse/web/map`、`/pose`、`/scan_pose`、`/odom`、`/imu`、`/chassis`、`/global_path`、`/local_path`、`/scan` | 各类可视化话题 | 按页面 `set_views` 需求订阅后转发，无页面展示时释放订阅 |
| `/k1muse/web/intent_status` | `String` | 转发意图节点状态 |
| `/k1muse/web/received_sequence` | `UInt32` | 仅在 `debug_sequence_echo=true` 时发布 |

订阅：

| 话题 | 说明 |
| --- | --- |
| `/k1muse/web/teleop` | 网页遥控 `WebTeleop`（token/序号校验后转到 `/cmd_vel`） |
| `/k1muse/task/ocr` | 接收 Manager OCR 摘要并并入 `web/state.operation_result.ocr` |
| `/k1muse/voice/intent/status` | 同步意图配置/状态展示 |
| `/odom`、`/map`、`/scan`、`/amcl_pose`、`/plan`、`/local_plan`、`/cmd_vel_nav` 等 | 页面显示/导航诊断按需订阅 |

服务：

| 服务 | 类型 | 说明 |
| --- | --- | --- |
| `/k1muse/web/request` | `WebRequest` | 网页/工具主入口，所有 operation 见下表 |
| `/k1muse/web/navigation/control` | `WebRequest` | 给 Manager/准备节点使用的导航控制：`set_navigation_compute`、`wait_stopped`、`set_navigation`、`set_motion`、`confirm_motion_ready` 等 |

`/k1muse/web/request` 操作分组：

- 会话/控制槽：`claim_control`、`release_control`、`get_operation`、`set_views`、`set_teleop_enabled`；
- 模式与地图：`set_mode`（`MANUAL/NAVIGATION/MAPPING`）、`list_maps`、`get_points`、`save_points`、`save_map`、`set_initial_pose`、`navigate`、`cancel_navigation`；
- 仓库/库存/药单：`warehouse_get`、`warehouse_sync`、`warehouse_status`、`inventory_get`、`inventory_set`、`prescription_record/claim/list/clear_delivered/clear_all/mark_picked`；
- 药品目录：`drug_catalog_get`、`drug_catalog_save`；
- 业务任务：`survey_warehouse`、`fetch_drug`、`start_restock`（补货进度经 `warehouse_status`/`debug_status` 或 Manager `inspect` 查询）、`cancel_task`；
- 语音/调试：`voice_intent_get`、`voice_intent_save_cloud`、`voice_intent_save_prompt`、`voice_intent_set_mode`、`voice_intent_set_cloud_enabled`、`voice_intent_check_cloud`、`voice_intent_restart`、`simulate_kws`、`inject_text`、`debug_status`；
- 人工恢复：`recover_lower`、`recover_upper`、`recover_origin`。

行为约定：

- 本地文件读写通过 `map_helper.py` 等 Python 工具子进程完成，不在 ROS 回调中做重文件解析；仓库更新带 `base_revision` 乐观锁，库存与药单经 Manager 同一文件锁/原子写。
- `web/state` 中 `operation_result` 保留当前/最近操作结果；OCR 摘要放在独立 `ocr` 字段，占位不影响业务状态。
- 前端页面仅按当前可见性订阅所需话题；中断/重连不会重放机器人任务。
- 模式切换时 `web_operator` 负责启动/停止/接管导航组（`navigation.launch.py`）与定位、里程或地图文件切换。

## 文件工具脚本

| 脚本 | 操作 | 说明 |
| --- | --- | --- |
| `map_helper.py` | `list_maps`、`save_target`、`saved_map`、`select_map`、`get_points`、`save_points`、`warehouse_get`、`warehouse_sync`、`inventory_get/set` | 地图列表与 PGM 哈希 `map_id`、标点读写、仓库与库存文件入口 |
| `map_store.py` | 库函数 | 解析/校验二进制 P5 PGM、计算内容哈希 `map_id`、生成/读取 `<map>.<id12>.points.yaml` |
| `warehouse_store.py` | 库函数 | 仓库 schema v2 严格校验、v1 迁移备份、锚点一致性检查、原子保存与 revision 递增 |
| `drug_catalog_store.py` | `drug_catalog_get`、`drug_catalog_save` | 药品名称/别名/OCR 关键词去重与规范化，原子替换 YAML |

## 启动

```bash
# 独立网页服务
ros2 launch k1muse_web web.launch.py config_dir:=config http_port:=8080

# 从 2.上位机/源码文件 目录启动盘点与取送
ros2 launch k1muse_web robot.launch.py \
  config_dir:=config fetch_config_file:=config/fetch.yaml \
  survey_config_file:=config/survey.yaml \
  warehouse_config_file:=config/maps/pharmacy.c9ec58cfa976.warehouse.json \
  enable_voice:=true enable_ocr:=true ocr_params:=config/ocr.yaml \
  start_at_origin_empty:=true
```

`robot.launch.py` 参数：`fetch_config_file`、`warehouse_config_file`、`survey_config_file`、`enable_voice`、`enable_ocr`、`ocr_params`、`voice_backend`、`voice_input_params`、`voice_command_params`、`yolo_params`、`depth_params_file`、`target_transform_params_file`、`cv_params_file`、`config_dir`、`voice_config_dir`、`drug_catalog_file`、`start_at_origin_empty`、`start_at_restock_shelf_loaded`（两者互斥）、`camera_params_file`、`web_config`。

## 构建与测试

- 前端先构建：`cd apps/k1muse_web && npm ci && npm run build`，生成 `ros2_ws/src/k1muse_web/web/index.html`；CMake 在缺少该文件时直接报错。
- `colcon build --packages-select k1muse_web`。
- 测试：C++ gtest（`test_control`、`test_child`、`test_intent_web`、`test_navigation_web`、`test_warehouse_web`）与 pytest（`test_catalog_launch`、`test_drug_catalog_store`、`test_maps`、`test_warehouse_store`）。
