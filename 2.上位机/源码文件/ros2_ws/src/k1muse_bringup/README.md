# k1muse_bringup

`k1muse_bringup` 提供组合启动入口、设备启动参数与一次性启动准备节点。包本身不承担任务编排或运动控制，仅组织已有节点并把资源所有者（Manager、web_operator、STM32 通信）连接起来。

## 目录与文件

| 路径 | 说明 |
| --- | --- |
| `launch/ai.launch.py` | 启动 `task_manager_node` 与共享 `ai_inference` 进程 |
| `launch/camera.launch.py` | RealSense 驱动（`/k1muse/front_camera`） |
| `launch/ld06_bringup.launch.py` | LD06 激光雷达与 `base_link -> base_laser` 静态 TF |
| `launch/navigation.launch.py` | Nav2 定位与导航节点组（支持独立进程/隔离容器） |
| `launch/slam_mapping.launch.py` | slam_toolbox 在线建图与可选 RViz |
| `launch/save_map.launch.py` | 调用 `nav2_map_server/map_saver_cli` 保存 `/map` |
| `launch/stm32_communication.launch.py` | STM32 通信、底盘里程计及可选 IMU/EKF |
| `k1muse_bringup/startup_prepare.py` | 一次性启动准备助手（`startup_prepare` 可执行程序） |
| `config/` | 相机、导航、SLAM、里程计、IMU、EKF 参数及无 Spin 行为树 XML |
| `rviz/` | 导航与建图 RViz 配置 |
| `scripts/k1-resource-affinity` | K1 设备 IRQ 绑核一次性脚本 |
| `test/` | launch 参数、准备助手、里程计模式等测试 |

## 启动入口

### ai.launch.py

同时启动：

- `k1muse_manager/task_manager_node`：任务编排、推理许可与业务状态。
- `k1muse_manager/ai_inference`：共享推理进程，按参数决定是否创建 `voice_input`、`voice_command`、`yolo_detector` 与可选 `ocr_detector`，统一使用 `SingleThreadedExecutor`；CPU 绑定 `taskset -c 4-7`（仅 RISC-V 目标启用）。

主要 launch 参数：

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `enable_voice` | `true` | 是否启用语音输入与意图节点 |
| `enable_yolo` | `true` | 是否启用 YOLO 检测（OCR 要求为 true） |
| `enable_ocr` | `false` | 是否创建 OCR 组件；OCR 构造失败只记录错误，不退出共享进程 |
| `ocr_params` | 包内 `config/ocr.yaml` | OCR 模型与参数文件 |
| `config_dir` | `config` | 统一配置目录（从上位机源码根目录启动时使用相对路径，也可指定绝对路径） |
| `voice_config_dir` | 同 `config_dir` | 语音意图/云端/本地配置文件目录 |
| `voice_startup_mode` | 空 | 覆盖 `voice_intent.yaml` 的 `rules/cloud/local` |
| `voice_input_params`、`voice_command_params` | 包内默认 YAML | 语音输入与意图节点参数 |
| `yolo_params` | 包内默认 YAML | YOLO 参数文件 |
| `drug_catalog_file` | `<config_dir>/drug_catalog.yaml` | 药品目录 |
| `fetch_config_file` | `k1muse_manager/config/fetch.default.yaml` | 取送/补货任务配置 |
| `survey_config_file` | `k1muse_manager/config/survey.yaml` | 盘点配置 |
| `warehouse_config_file` | 空 | 仓库布局 JSON（启动时加载） |

启用 OCR 时 `ai_inference` 会强制 YOLO 使用 3 个 EP 线程并绑定 CPU1-3，OCR worker 固定在 CPU0。

### camera.launch.py

启动官方 `realsense2_camera_node`，命名空间 `/k1muse` 节点名 `front_camera`，参数文件默认包内 `config/camera.yaml`。取送使用 `config/camera_front.yaml`（640×360 彩色 30 FPS、深度 15 FPS、RGB8、Z16，启动时对齐深度由 Manager 按阶段开启）。

### ld06_bringup.launch.py

启动 `ldlidar_stl_ros2_node`（`/scan`，`base_laser` 帧，串口波特率 230400，裁剪车体后方 135°–225° 遮挡区），并发布静态 TF `base_link -> base_laser`（x=0.164284 m, z=0.084 m）。

### navigation.launch.py

按同一节点表启动 Nav2：

- 定位组：`map_server`、`amcl`、`lifecycle_manager_localization`；
- 导航组：`controller_server`、`planner_server`、`behavior_server`、`bt_navigator`、`velocity_smoother`、`lifecycle_manager_navigation`。

关键参数：`map`（必需，地图 YAML 路径）、`use_sim_time=false`、`visualize=false`、`navigation_autostart=true`、`navigation_output=/cmd_vel`、`use_composition=true`。`use_composition=true` 时把九个节点装入 `component_container_isolated`；`false` 时各自独立进程。行为树使用包内 `config/navigate_to_pose_w_replanning_and_recovery_no_spin.xml`，避免默认 Spin 恢复破坏末端朝向；导航速度话题重映射为 `/cmd_vel_nav`，最终输出到 `/cmd_vel`，由 `web_operator` 统一做速度交接。默认参数文件为上游 `nav2_bringup/params/nav2_params.yaml` 叠加本包 `config/nav2_navigation.yaml`。

### slam_mapping.launch.py / save_map.launch.py

- `slam_mapping.launch.py`：`slam_toolbox/async_slam_toolbox_node`，参数为 `slam_toolbox` 默认配置叠加 `config/slam_mapping.yaml`；`visualize:=true` 启动 RViz。
- `save_map.launch.py`：要求 `map_name`（不带 `.yaml/.pgm` 后缀的基础名），把 `/map` 保存到 `maps_dir`（默认 `config/maps`，相对路径按当前工作目录解析为绝对路径）生成 `.yaml` 与 `.pgm`。

### stm32_communication.launch.py

- 启动 `k1muse_communication/stm32_communication`（参数 `serial_device` 必需，`cmd_vel_timeout_ms=200`，`reconnect_period_ms=1000`）与 `chassis_odometry`（读取 `config/odometry.yaml`）。
- `use_ekf:=false`（默认）：底盘里程计直接发布 `/odom` 与 `odom -> base_link` TF。
- `use_ekf:=true`：原始里程计重映射到 `/odom/raw`，启动 `imu_ros2_device/ybimu_driver`、`base_link -> imu_link` 静态 TF 与 `robot_localization/ekf_node`，融合输出 `/odom` 与 TF；需提供 `imu_xyz`、`imu_rpy`（水平安装，roll=pitch=0）及 `imu_config`、`odometry_config`、`ekf_config`。

## startup_prepare 一次性准备

`startup_prepare` 由 `k1muse_web/launch/robot.launch.py` 自动启动，不提交业务任务，只执行启动准备并在成功时输出 `ROBOT READY: ...` 行：

1. 等待 `/k1muse/web/request`、`/k1muse/task/control` 等必需服务，调用 Manager `inspect` 检查仓库/取送/补货配置与准备状态；
2. 读取地图列表并选图：`set_mode MANUAL` → 调用 `/k1muse/chassis/reset_odometry` 清零 MCU 里程并等待 `/odom` 收到零位 → `set_mode NAVIGATION` 加载指定地图；
3. 按启动模式设置初始位姿：原点空载启动使用保存的 `建图起点`；货架放置测试使用 `restock_test_pose`（该层左观察位）并输出 `ROBOT READY: restock placement test at shelf`；
4. 检查硬件空闲与夹爪状态（空载时可按配置做一次空夹闭合/保持默认位姿，需要 HOME 时执行受限 HOME），检查推理/语音就绪状态与业务准入状态；
5. 调用 `/k1muse/web/navigation/control` 的 `set_navigation_compute` 准备导航计算，最后输出 `ROBOT READY: voice=...; survey=...; fetch=...; ...`。

失败时打印原因并退出，不自动重放已发动作。命令行参数：`--fetch-config`（必需）、`--enable-voice`、`--prepare-survey`、`--start-at-origin-empty` 与 `--start-at-restock-shelf-loaded`（二选一）。启动前要求机器人在保存原点/朝向、夹爪空、运动空间清空；过程可能执行 ARM HOME/LIFT HOME 并重置底盘里程。

## 构建与测试

- Python 包（`setup.py`）需要 `launch`、`launch_ros`、`rclpy`、`k1muse_manager`、`k1muse_interfaces`、`realsense2_camera`、`ldlidar_stl_ros2`、`slam_toolbox`、Nav2 及 `robot_localization` 等依赖。
- `colcon build --packages-select k1muse_bringup`；测试包括 `test_ai_launch.py`、`test_startup_prepare.py`、`test_navigation_launch.py`、`test_odometry_modes.py` 等。
- 启动前确认相对配置路径 `config/...` 以仓库根为工作目录，或向 launch 传入绝对路径。
