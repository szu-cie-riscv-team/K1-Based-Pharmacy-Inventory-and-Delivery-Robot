# k1muse_communication

`k1muse_communication` 是上位机与 STM32 控制板的唯一串口所有者，负责帧编解码、ARM/LIFT Action 服务端、底盘速度桥接、硬件状态解析与原始里程计发布。上层业务不得直接打开串口；所有运动请求都通过 ROS Action、服务或 `/cmd_vel` 进入本包。

## 节点与可执行程序

| 可执行程序 | 说明 |
| --- | --- |
| `stm32_communication` | 串口读写线程、状态发布、ARM/LIFT Action、`/cmd_vel` 超时保护 |
| `chassis_odometry` | 将 `ChassisStatus` 转为 `/odom` 与 TF（或 `/odom/raw` 供 EKF） |

库目标：`k1muse_communication_protocol`（协议编解码）、`k1muse_communication_node`（通信节点）、`k1muse_communication_odometry`（里程计转换）。

## 串口协议

帧格式（小端）：

```text
A5 5A | source | target | command | sequence | length | payload[length] | CRC8
```

- `source`：上位机 `0x02`，MCU `0x10`。
- `target`：底盘 `0x01`、机械臂 `0x02`、升降 `0x03`。
- `CRC8`：ATM 多项式 `0x07`，覆盖 `source` 到 `payload` 末尾。
- 串口参数：115200 8N1（`stm32_communication` 打开设备后按原样读取/写入，支持 20 ms 写超时与非阻塞重连）。

### 命令与上报编号

| 目标 | 命令 | 编号 | 载荷 |
| --- | --- | --- | --- |
| 底盘 | STOP / MOV / ODOM | `0x00/0x01/0x02` | MOV 为 `vx,vy,omega`（float32）；ODOM 为 12 B 零位复位 |
| 底盘 | STATUS | `0x80` | 32 B 状态与原始里程 |
| 升降 | STOP / HOME / MOVE_Z | `0x00/0x01/0x02` | MOVE_Z 为 float32 目标高度 |
| 升降 | STATUS / RESULT | `0x80/0x81` | STATUS 12 B；RESULT 6 B（请求序号、命令、源、结果、拒绝/故障原因） |
| 机械臂 | STOP / HOME / MOVE_POSE / GRIPPER / GRIP | `0x00/0x01/0x03/0x04/0x07` | 对应动作参数；MOVE_POSE 为 16 B TCP+姿态 |
| 机械臂 | 组合动作 | `0x0B`–`0x19` | 顶/正抓放与托盘存放、CARRY；抓放为 16 B（XYZ+升降行程），托盘存放/CARRY 为 4 B |
| 机械臂 | STATUS / RESULT | `0x80/0x81` | STATUS 48/50 B，RESULT 60 B；扩展固件含 `diag_code` |
| 机械臂 | 执行进度 / SERVO | `0x83/0x84` | 16/17 B 执行进度与事件，SERVO 64 B 六路舵机遥测 |

结果码：`1=accepted`、`2=rejected`、`3=completed`、`4=aborted`、`5=failed`、`6=superseded`。

## ROS 接口（`stm32_communication`）

参数：

| 参数 | 默认 | 含义 |
| --- | --- | --- |
| `serial_device` | 无（必需） | STM32 串口设备路径 |
| `cmd_vel_timeout_ms` | 200 | `/cmd_vel` 失联后自动下发底盘 STOP 的超时 |
| `reconnect_period_ms` | 1000 | 串口断开后的重连周期 |

发布：

| 话题 | 类型 | 说明 |
| --- | --- | --- |
| `/k1muse/chassis/status` | `ChassisStatus` | 底盘状态、速度、里程与堵转标志 |
| `/k1muse/lift/status` | `LiftStatus` | 升降回零/忙/故障与当前/目标高度 |
| `/k1muse/arm/status` | `ArmStatus` | 机械臂状态、姿态、夹持、扩展诊断 |
| `/k1muse/arm/servo_status` | `ArmServoStatus` | 六路舵机温度/电压/电流/反馈质量 |

订阅与服务：

| 接口 | 类型 | 说明 |
| --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/Twist` | 底盘速度；由当前速度发布者（`web_operator`）发送，超时自动 STOP |
| `/k1muse/lift/command` | Action `LiftCommand` | 升降 HOME / MOVE_Z，结果与真实终态对应 |
| `/k1muse/arm/command` | Action `ArmCommand` | 机械臂单步与组合动作服务端 |
| `/k1muse/arm/stop` | `std_srvs/Trigger` | 发送 ARM STOP 并等待 RESULT 配对 |
| `/k1muse/chassis/reset_odometry` | `std_srvs/Trigger` | 在底盘静止且无执行器请求时清零 MCU 里程 |

行为边界：

- 接受 Action 不表示硬件动作完成；终态由匹配的 RESULT/STATUS 反馈决定。
- 组合动作通过请求序号与执行进度事件配对，释放、夹持与姿态终态按配对结果判定。
- Action 取消请求被拒绝，停运动必须走 ARM STOP/相应 STOP 路径；串口断开时未决请求不自动重放。
- 启动与退出时会对底盘发送 STOP；`/cmd_vel` 定时器每 50 ms 检查超时。

## 底盘里程计（`chassis_odometry`）

- 订阅 `/k1muse/chassis/status`，发布 `/odom`（`nav_msgs/Odometry`）及可选 `odom -> base_link` TF。
- 参数：`publish_tf`（默认 true）、`odom_frame_id`（默认 `odom`）、`twist_variance`（`[vx, vy, omega]` 方差，默认 `[0.0004, 0.0004, 0.01]`）。
- 丢弃非有限速度/状态；`tick_ms` 回退时重新建立里程计序列。
- 配合 EKF 时由 launch 将 `/odom` 重映射为 `/odom/raw`，由 `robot_localization` 融合 IMU 后输出 `/odom` 与 TF。

## 构建与测试

- 依赖：`rclcpp`、`rclcpp_action`、`std_msgs`、`std_srvs`、`geometry_msgs`、`nav_msgs`、`tf2`、`tf2_geometry_msgs`、`tf2_ros`、`k1muse_interfaces`。
- `colcon build --packages-select k1muse_communication`。
- 测试：`test_protocol`（CRC/帧编解码/动作载荷）、`test_fake_stm32`（伪 STM32 串口联调）、`test_chassis_odometry`（里程计转换与序列处理）。
