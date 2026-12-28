# extra_ros2：robo_k1 缺失的第三方 ROS 2 包源码

`robo_k1/2.上位机/源码文件/ros2_ws/src` 只含 7 个 `k1muse_*` 包。`k1muse_web`、`k1muse_bringup` 等运行还需要下列第三方包；这些包在板端 apt 源没有可用版本（或版本与项目不一致），因此随工具附带固定源码。

**不要把这些目录复制进 `ros2_ws/src`**：`k1` 会通过 `build-k1.ini` 的 `extra_source` 把它们单独同步到 `workspace/src_extra`，并以 `--base-paths src src_extra` 一起构建；主 `src` 的 rsync 带 `--delete-delay`，混入会被删除。

| 目录 | ROS 包名 | 版本 | 许可证 | 上游与 K1 适配 |
| --- | --- | --- | --- | --- |
| `foxglove_bridge_vendor/` | `foxglove_bridge` | 0.8.2 | MIT（`LICENSE`） | 上游 ros-foxglove-bridge 0.8.2；vendor websocketpp 0.8.2 / standalone Asio 1.28.0；构建改动见 `K1_VENDOR.md` 与 `../../board/patches/foxglove-0.8.2-k1-build.patch`（固定头文件路径、非 Git 版本号回退、RapidJSON 常量赋值修复）。已裁剪 vendor 的 docs/examples/tests，保留许可证与 `SOURCES.json`。 |
| `rosx_introspection/` | `rosx_introspection` | 1.0.2 | MIT（`LICENSE`） | 上游 1.0.2；使用随源码 vendor 的 RapidJSON 1.1.0（`include/`），并应用 `document.h` 的赋值删除修复；已裁剪 vendor 文档/测试。 |
| `imu_ros2_device/` | `imu_ros2_device` | 0.0.1 | 包声明 MIT；归档未附独立 LICENSE 正文（见 `UPSTREAM.md`） | 团队早期 USB IMU 驱动归档；保留 `package.xml` 的 MIT 声明与维护者，去除内部归档路径。发布 `/imu/data` 原始角速度。 |
| `ldlidar_stl_ros2/` | `ldlidar_stl_ros2` | 3.0.0 | MIT（`LICENSE`） | 上游 LDROBOT 驱动；已应用两处本地修复：`log_module.h` 显式 `#include <pthread.h>`，串口波特率默认 230400（仍可由参数覆盖）。补丁副本在 `../../board/patches/ldlidar_stl_ros2-cross-build.patch`。 |
| `realsense2_camera/` | `realsense2_camera` | 4.58.4 | Apache-2.0（`LICENSE`、`NOTICE.md`） | 与 librealsense 2.58.2 对齐的 RealSense ROS 2 wrapper 源码；不含 92 MB 的 `realsense2_description`。依赖 librealsense 2.58.2（由板端脚本构建到 `/usr/local`）与 `realsense2_camera_msgs`。 |
| `realsense2_camera_msgs/` | `realsense2_camera_msgs` | 4.58.4 | Apache-2.0（`LICENSE`、`NOTICE.md`） | RealSense 消息/服务/Action 定义，随 `realsense2_camera` 一起构建。 |

## 构建与依赖

- 交叉编译：由 `k1` 的 `extra_source` 自动同步构建；板端原生编译可用 `board/build_on_board.sh`。
- 系统依赖：`libwebsocketpp-dev`、`libasio-dev`、`rapidjson-dev`、`nlohmann-json3-dev`、`libssl-dev`、`zlib1g-dev`、`ros-humble-cv-bridge`、`ros-humble-image-transport`、`ros-humble-rosbag2-cpp` 等由 `board/01_install_board_deps.sh` 安装。
- 不修改 apt 安装的 `ros-humble-realsense2-camera`/`ros-humble-librealsense2`/`ros-humble-robot-localization`（脚本有意避开，避免与源码构建的 2.58.2/3.5.4 抢占）。
- `foxglove_bridge` 的包名来自其 `package.xml`（`<name>foxglove_bridge</name>`），目录名保留上游 `foxglove_bridge_vendor` 便于追溯；`colcon` 以包名建索引。
- 已应用补丁的源码不要重复 patch；如替换上游必须重新核对本目录的 `K1_VENDOR.md`/`UPSTREAM.md` 与对应补丁。
