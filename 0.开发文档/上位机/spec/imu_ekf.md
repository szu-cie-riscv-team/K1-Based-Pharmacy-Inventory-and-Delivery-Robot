# USB IMU 与可选 EKF 融合

## 概述

系统支持通过 USB 连接外部 IMU，并可选地由 `robot_localization` 的 EKF 将轮式里程计与 IMU 角速度融合。该能力默认关闭（`use_ekf=false`）。当前没有整机精度或负载收益的验证结论，文档只规定驱动、数据流、配置与边界。设计说明见[导航模块](../design/modules/navigation.md)，原始里程计与串口 STATUS 语义见[底层通信](communication.md)。

## 1. 实现结构与数据流

| 文件/函数 | 职责与后续步骤 |
| --- | --- |
| 上游 `imu_ros2_device` 包 `usb_protocol.py`：`RawImuParser.feed` | 对有界原始 USB 数据拆帧、校验并转换单位，仅返回本次读取中的最新角速度 |
| 同包 `ybimu_driver.py`：`YbImuNode`、`_poll`、`_vector_parameter` | 独占 IMU 串口，20 ms 周期非阻塞读取，处理偏置与方差，仅在收到新帧时发布 |
| 同文件 `destroy_node`、`main` | 关闭设备；串口或参数错误时报错退出，不包含后台线程、重连或自动校准 |
| `k1muse_bringup/launch/stm32_communication.launch.py`：`_launch_nodes` | 启动时按模式启动 raw 或 EKF 分支；安装参数有限，首版仅支持水平安装与传感器 +Z 向上，不支持运行时热切换 |
| `bringup/config/imu.yaml`、`odometry.yaml`、`ekf.yaml` | 传感器与轮速方差、固定偏置、融合选轴以及官方 EKF 参数 |
| `robot_localization/ekf_node` | 使用上游 EKF 处理速度与角速度，不自写滤波器；最终 `/odom` 与 TF 的唯一所有者 |

数据流分为两种模式：

- `raw`：`chassis_odometry` 发布 `/odom` 与 `odom → base_link`。
- `fusion`：同一节点把里程计发布到 `/odom/raw`（pose frame 为 `wheel_odom`，twist frame 为 `base_link`，不发布 TF），独立 USB IMU 发布 `/imu/data`；两者进入 EKF，由 EKF 发布 `/odom` 与 `odom → base_link`。

`wheel_odom` 只是 raw 分支的 pose 标签，不存在单独的 `wheel_odom → odom` 或 `wheel_odom → base_link` 变换边；EKF 不消费轮式原始 pose。`map → odom` 仍由 SLAM 或 AMCL 唯一拥有，`/initialpose` 不转发给 EKF。

## 2. IMU 输入与配置

- 串口默认 `port=/dev/myimu`，参数为 115200/8N1、`timeout=0`、独占打开。20 ms 定时器每次最多读取 4096 B，没有后台接收线程。
- 只有完整的新帧才会产生消息；同一批读取到多帧时取最后一条。测量值未变化但收到新帧仍会发布；断流时不伪造零值，也不刷新缓存时间戳。
- 时间戳取 K1 当次解析时间，不证明 USB 或设备延迟为零。
- 发布的 `angular_velocity` 三轴值扣除 `gyro_bias`，单位 rad/s；使用 `SensorDataQoS`、`KeepLast(5)`，`frame_id=imu_link`。
- 三轴 `angular_velocity_variance` 默认每轴 `0.0004 (rad/s)²`，非对角元素为 0。未提供 `orientation` 与 `linear_acceleration` 时，对应 `covariance[0]` 为 -1。
- 驱动不提供虚假姿态、I2C、磁力计、设备参数写入或串口自动探测。
- 参数仅在启动时读取：`gyro_bias=[0,0,0] rad/s`，三轴方差必须为正有限数。这些值都是主机侧初值，不能把单次静止均值直接作为生产偏置。
- 串口打开或读取异常会使该驱动退出；这不等于整个 launch 退出，也不等于 EKF 停止预测。
- 实物使用的最低条件包括：水平安装、传感器 +Z 向上、旋转正负号核对、记录实际安装 XYZ/yaw 以及偏置和动态方差。launch 强制 `roll=pitch=0`，不能用全零测试 TF 代替实物安装标定。

## 3. 官方 EKF 与运行边界

EKF 固定来源为 `robot_localization` 3.5.4（commit `8696ee5a9e4f959fcaae37835dcf2ed12ead581b`）。当前只启动 `ekf_node`，不启动 UKF 或 GPS；板端实际版本以部署包清单为准，安装与类型支持确认不等于新实物的融合验收。

`ekf.yaml` 的关键配置为：

- `frequency=20Hz`、`sensor_timeout=0.2s`、`two_d_mode=true`、`publish_tf=true`；
- `odom` 与 `world` 均为 `odom`，`base_link_frame=base_link`；
- `odom0=/odom/raw` 取 `vx/vy/vyaw`，`imu0=/imu/data` 只取 `vyaw`，两路队列长度均为 5。

该配置保留全向横移能力。轮式坐标从 WCS 到 body 的转换仍使用同一 STATUS 航向，不能替换为 EKF 航向。轮式 twist 方差 `[0.0004, 0.0004, 0.01]` 按 `vx/vy/omega` 对应；pose 协方差当前全零、未标定，但本融合不消费轮式 pose，也不应把轮式 pose 再次融合为重复来源。

运行边界如下：

- EKF 从自身局部原点起步，不使用累计 MCU 位姿初始化；重启或切换模式前须结束运动以及原估计/定位链，不承诺轨迹拼接。
- 输入停止后 EKF 仍可继续预测输出；轮式输入仍存在时可以进行单源校正。最终 `/odom` 带有新时间戳并不证明两个硬件都在线。
- 现有速度命令看门狗不覆盖“测量断流但命令仍持续”的全部情形；本模块未增加自动降级、恢复或伪零速度健康框架。

## 4. 验证状态与已知边界

- 现有测试包括 `test_usb_protocol.py`、`test_imu_driver.py` 与 `test_odometry_modes.py`，覆盖协议与新帧行为、真实 launch 分支以及少量可控融合场景。当前文档更新未重新执行这些测试。
- 既有 7 项主机用例需要先启动底盘；早期观察到的端异常原因尚未确定。K1 上两个 PTY 分支通过，真实 IMU 实测约 24.88 Hz，该结果不代表整机融合精度。
- 完整测试条件与边界分析见[导航与网页状态分析](../design/reviews/导航与网页状态分析.md)。
- 当前没有证据要求更换融合算法、增加线程或默认启用。偏置、方向、方差、真实误差与 CPU 开销仍待同一路线对照。
- 只取角速度不能提供绝对航向约束，无法自动消除长期漂移、平移打滑或轮径误差；“增加 EKF”也不能作为 Nav2 末段问题的通用解法。
