# STM32 ROS 适配与原始里程计

## 概述

本模块把 STM32 下位机的串口协议适配为 ROS 2 话题、服务与 Action，并提供基于底盘 STATUS 的原始里程计与 TF。它只负责协议编解码、命令发送、超时与传输失败处理以及真实结果关联，不承担业务状态机、运动来源仲裁或到位算法。设计说明见[通信模块](../design/modules/communication.md)。

当前命令集合包含取药正抓、独立存放与平台外放动作；接口生成物需要与上层 Manager 及所有直接低层调用者配套构建，不能混用新旧版本。

## 1. 实现结构与调用

源码位于 `ros2_ws/src/k1muse_communication/`，产品头文件位于 `include/k1muse_communication/`。

| 文件/函数 | 职责与后续步骤 |
| --- | --- |
| `src/stm32_communication_main.cpp` → `make_stm32_communication_node` | 创建普通节点并使用既有 executor；构造时读取参数并启动唯一的 `reader_thread` |
| `stm32_communication_node.cpp`：`open_serial` / `reader_loop` → `dispatch_frame` | 非阻塞文件描述符、100 ms `poll`、256 B 读取 → `StreamParser` → 分发 STATUS 与 RESULT |
| `write_frame`、`handle_command` / `check_command_timeout` | 整帧 20 ms 写期限；Twist 转换为 MOV/STOP；50 ms 定时器检查 200 ms 速度失效 |
| `handle_arm` / `lift_goal` → `handle_*_accepted` | 校验有限数值、支持命令与单 pending 准入，分配 SEQ，记录关联并写入一帧 |
| `publish_*_status` → `handle_*_result` | 发布小型 Topic 与 Action feedback；按 source、cmd、seq、TARGET 匹配真实终态 |
| `abort_*_transport` / `handle_transport_failure` | 清除本地待请求，以零值结果中止 ROS Action；作废速度；不重放命令 |
| `protocol.cpp` / `protocol.hpp` | CRC、流式拆帧、命令与精确长度解码；不包含业务逻辑或硬件到位计算 |
| `chassis_odometry.cpp`：`has_finite_motion` / `make_chassis_odometry` / `is_tick_regression` | 纯位姿与速度转换，识别 tick 回退 |
| `chassis_odometry_node.cpp`：`handle_status` | 由单帧状态生成 odom 与 TF 并设置启动协方差，不重新积分或周期预测 |

## 2. 接口与参数

| 名称 | 类型与 QoS | 行为 |
| --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/msg/Twist`，Reliable/Volatile/KeepLast(1) | 只转换平面 x、y、yaw；不负责速度来源仲裁 |
| `/k1muse/chassis/status` | `ChassisStatus`，Reliable/Volatile/KeepLast(10) | 原始 MCU 字段加 K1 接收时间；非有限值也原样上报，由 odom 丢弃无效运动 |
| `/k1muse/arm/status`、`/k1muse/lift/status` | `ArmStatus` / `LiftStatus`，Reliable/Volatile/KeepLast(1) | 字段与串口 STATUS 对应；表示最新反馈，不作为动作终态 |
| `/k1muse/arm/command` | `ArmCommand` Action | 支持 HOME(1)、MOVE_POSE(3)、GRIPPER(4)、GRIP(7)、顶抓 11～13、存放 14～15、外放 16～18；当前拒绝 cancel |
| `/k1muse/arm/stop` | `std_srvs/srv/Trigger` | 仅用于人工恢复；只有匹配 HOST/STOP/SEQ 的真实成功终态才回复 `success`；在途时拒绝新的 ARM Goal，语义见[人工恢复](operator_recovery.md) |
| `/k1muse/lift/command` | `LiftCommand` Action | 支持 HOME(1)、MOVE_Z(2)；当前拒绝 cancel |
| `/k1muse/chassis/reset_odometry` | `std_srvs/srv/Trigger` | 把现有 ODOM 清零；成功仅表示串口写出，调用方还须等待新的零位 odom |
| `/odom`、`odom → base_link` | `nav_msgs/msg/Odometry`，Reliable/KeepLast(10)，动态 TF | 默认发布 raw；启用 EKF 时改为 `/odom/raw`、`frame_id=wheel_odom` 且不发布 TF |

通信参数如下：

- `serial_device` 默认空，必须提供；`cmd_vel_timeout_ms=200`；`reconnect_period_ms=1000`。当前不校验两个时长是否为正数，现场使用正值；没有运行中参数更新回调。
- 串口固定 115200/8N1，不把波特率作为额外的现场配置项。设备为空时只报告错误并重复等待连接，不等价于节点健康。
- `chassis_odometry` 在启动时读取 `publish_tf=true`、`odom_frame_id=odom`、`twist_variance=[0.0004, 0.0004, 0.01]`，三个方差必须为正有限数。它们是未标定的软件初值，单位依次为 `(m/s)²`、`(m/s)²`、`(rad/s)²`。
- 通信状态与 odom 的 `header.frame_id` 不同：通信状态该字段为空，odom 明确填写 frame 与 child frame。

## 3. 命令与 Action 行为

### 3.1 速度与命令超时

- 零 Twist 精确等于零时发送 STOP；非零时映射为 LCS、`atan2(vy,vx)`、`hypot(vx,vy)` 与 omega。忽略非平面分量并给出警告；遇到非有限值或无法编码为有限 f32 时发送 STOP 并作废本地速度。
- 不沿用旧桥接实现的 1.4 m/s 准入矩形与 20 Hz 发送器；实际每收到一条 Twist 写入一帧，由 MCU 负责自身限幅。
- 发送成功的非零命令会启动失效计时；50 ms 检查定时器到期时只发送一次 STOP。STOP 写失败后无法保证实物停止，所依赖的 MCU 看门狗当前为 500 ms。
- reader 断连时清除速度与 pending，重新打开串口前重置软件 `StreamParser`；下次连接等待新的输入，不恢复旧目标。
- 析构只尽力发送 CHASSIS STOP、关闭文件描述符并 join 线程，不发送 ARM/LIFT STOP 或 HOME。reader 重连的休眠只发生在该线程，不阻塞 ROS executor。

### 3.2 ARM 与 LIFT Action

- ARM 与 LIFT 各有一个 pending。只有命令受支持、Goal 中所有浮点数为有限值、串口已打开且对应槽位空闲时才受理。GRIPPER 与 ARM 共用槽位；两个模块可以各有一条在途命令，整机互斥与停稳由 Manager 负责。
- `handle_*_goal` 只保存原 Goal UUID 与连接代次的预检信息，不占用活动槽；`accepted` 回调复核身份、连接代次、可用性与槽位空闲后，绑定 handle、SEQ 与 command，设置 active，并在写帧后再次检查同一连接代次。
- 受理回执失败不占用槽位；旧的 accepted 不会跨重连发送动作；仍不补发、不建立命令队列。
- 匹配原 TARGET、HOST source、`request_cmd` 与 `request_seq` 后，`result=3` 才判定成功；`result=2/4/5/6` 均中止并透传真实原因；`result=1` 继续等待。不能以 `status.is_busy=false`、夹爪角度或 LIFT 误差代替 RESULT。通信层不重复实现 IK 或到位算法。
- ARM 结果包含 `result`、`reason`、`fault_source`、`diag_code`；LIFT 结果包含 `result`、`reject_reason`、`fault_reason`。ARM RESULT 后段的 `requested`、`accepted`、`current` 当前未透传。
- 人工恢复例外：匹配的成功 ARM STOP 可以结束原 ARM Action 的未决等待，但不能把原动作写成成功；完整语义见[人工恢复](operator_recovery.md)。
- 不设置低层 Action 执行结果定时器：执行超时由 MCU 负责。若只有 RESULT 丢失而 STATUS 持续到达，槽位可能持续占用，不能因空闲状态伪造成功。
- 传输失败时 Action 中止结果的所有字段为零，只表示传输失败或执行结果未知，不能当作 MCU 明确拒绝、夹爪空或设备停止。上层继续保留实际或未知持物状态及姿态禁止。

### 3.3 里程计清零

`reset_odometry` 要求当前不存在活动速度、ARM 或 LIFT pending，500 ms 内有新鲜的 CHASSIS 速度且速度有限，平移速度小于 0.02 m/s 且 `|omega| < 0.05 rad/s`，然后发送方向、x、y 全零的请求。

该服务不知道 Nav2 是否运行，也不知道实物是否位于原点，因此只由专用 prepare 在原点且导航未启动时使用；普通重连或重启导航不会自动清零。

### 3.4 取药正抓与独立存放适配

原帧与 STATUS/RESULT 协议保持兼容。沿原 `ArmCommand` 及每模块一个 pending 的结构，保留 MOVE_POSE、GRIPPER、GRIP，并新增 `PLACE_LEFT=14`、`PLACE_RIGHT=15`；旧 0x0B～0x0D 命令保留调试用途。独立存放只发送 `expected_lift_z_m` 一个 f32（4 字节），不发送 XYZ。旧的 `TOP_PICK_HOLD`、`TOP_PICK_PLACE_LEFT`、`TOP_PICK_PLACE_RIGHT` 仅保留调试用途，其 16 字节载荷不变。

Result 增加与本次执行进度帧匹配的 `holding`、`exec_step` 与 `exec_valid`（详情是否有效）；Feedback 复用原 `ArmStatus` 并附带本请求的执行进度帧详情（`exec_state`、`events`、`events_valid`、`exec_valid`、`holding`、`exec_step`、`exec_step_count`、`exec_progress`）。业务通过原 Action 获取详情，不额外订阅串口或新建执行节点。

`protocol.hpp/.cpp` 新增 `make_arm_execution(sequence, command, x, y, z, expected_lift_z)` 与 `decode_arm_execution`（`ArmExecution` 结构，执行进度帧 16 字节精确解码）。`dispatch_frame` 识别 0x83，按 pending 的 HOST source、cmd、seq 关联；只保留当前请求的一份详情，并在终态附入结果。没有匹配详情时 `exec_valid` 为 `false`，不能沿用上一单执行进度帧；不为等待执行进度帧增加完成门槛，完整成功命令的运输结果由其命令语义确定，失败且缺少详情时保留未知。即使先收到终态执行进度帧，仍等待真实 RESULT 结束 Action；周期 RUNNING 或 `holding=confirmed` 不得提前成功；Manager 暂停或取消不跳过本请求的真实终态交付。迟到的旧详情不覆盖后续命令事实。

发送、重连、预受理边界、串口写锁、pending 与结果丢失处理均保持不变；不增加命令队列或自动重发。独立存放由固件完成全路径预检和 10 步执行，上位机不复制动作表或到位门槛。仍不接入无调用方的 MOVE_JOINTS/J1、独立 MOTION Topic 或电压信息。

现有 ARM/LIFT 的 ROS cancel 仍被拒绝；业务取消会等待已发送整链真实结束后再决定是否发送下一盒。新固件的 STOP 支持不会自动改变该接口，不能把取消 ACK 当作停止。重新生成 `ArmCommand` 后须共同构建 communication、Manager 及所有直接低层调用者，不混用旧生成物。

### 3.5 平台外放（平台交付）

沿原 `ArmCommand` 增加 `TOP_PLACE_FROM_HOLD=16`、`TOP_PLACE_FROM_LEFT=17`、`TOP_PLACE_FROM_RIGHT=18`。串口命令 0x10/0x11/0x12 的载荷均为 `x/y/z/expected_lift_z` 四个 f32，共 16 字节，复用 `make_arm_execution`。XYZ 为 arm_base 下最终释放 TCP，不叠加抓取偏置、安装平移或升降行程；roll/pitch 不编码，使用固件固定的顶放姿态。source、目标、seq、CRC 与单 pending 规则保持不变。

在原支持命令校验、accepted 分派与执行进度帧关联命令集合中加入这三项；只校验现有输入与传输边界，不增加独立执行器、全路径 IK 或到位判据。沿原匹配 HOST/cmd/seq 的执行进度帧及真实 RESULT；组合动作的 8/17 步不成为上位机成功门槛，执行进度帧缺失也不额外等待。失败和断连仍按实际或未知持物处理，禁止自动重放。取消接口不变，完整业务见[平台交付](delivery.md)。

重新生成 `ArmCommand` 后须共同更新全部真实消费者；命令与适配已随交付版本部署，并由实机交付流程验证。

Manager 对外放命令单独结算，不能把原 0x0B～0x0F 取药判断区间扩大到 0x12 后仍调用 `complete_fetch_item`。匹配的成功整链 RESULT 形成交付事实；原硬件空闲交接只决定何时允许下一动作，之后丢失空闲反馈不会撤回已结算交付数。通信层仍只透传真实结果，不在串口层维护交付数或额外等待空闲后才交付 Action 结果。

## 4. 里程计与 EKF 边界

- raw pose 为 `(WCS_x, WCS_y, yaw)`，Z、roll、pitch 恒为 0；twist 必须按同帧 θ 旋转：

  `vx_base = cosθ·WCS_vx + sinθ·WCS_vy`，`vy_base = -sinθ·WCS_vx + cosθ·WCS_vy`。

- 时间保留通信 `header.stamp`，不把 `tick_ms` 当作 ROS 秒。tick 减小（包括 uint32 回绕）时只告警并开启新序列，不补偏移拼接旧轨迹。
- 不含 pose 或速度非有限值的帧不产生 odom；没有新状态时不预测或定时重发；pose 协方差当前全零、未标定。
- `use_ekf` 由 bringup 在启动时决定，默认 `false`。为 `true` 时 raw 输出改到 `wheel_odom`，最终 `/odom` 与 TF 由 `robot_localization` 唯一发布，融合 body 速度和独立 USB IMU 的 omega，不把 MCU pose 作为 EKF 初始化。
- 选轴与 Nav2 接入见[导航契约](navigation.md)，完整驱动与融合行为见[USB IMU 与可选 EKF](imu_ekf.md)。

## 5. 验证状态与已知边界

- 既有 `test_protocol`、`test_fake_stm32`、`test_chassis_odometry` 与 `test_odometry_modes.py` 用于覆盖受影响接口；本文档更新基于代码审读，未重新执行这些测试。
- 历史 17 项主机回归、K1 PTY 测试、真实架空反馈以及取送相关确认各有验证条件，完整记录见[底层通信与硬件分析](../design/reviews/底层通信与硬件分析.md)。
- 预受理阶段占槽、跨重连残片问题的本地修复已通过主机 PTY 回归；受理回执丢失或迟到与断连交错的专项故障注入、板端验证仍待完成。
- 执行结果缺失或固件遥测阻塞属于明确未决边界，`POWER` 尚未接入属于能力缺口。当前不为此增加协议版本握手、通用事务表、命令队列或看门狗框架。
