# 下位机软件架构

## 1. 分层与依赖

```mermaid
flowchart TB
  subgraph Host["外部控制端"]
    K1["K1 上位机 / USART2 (HOST, 0x02)"]
    BT["PC 调试台或串口助手 / USART3 (BT, 0x01)"]
  end
  subgraph Driver["Driver 层"]
    U2["drv_uart uart2<br/>DMA 空闲接收 + 环形缓冲"]
    U3["drv_uart uart3<br/>DMA 空闲接收 + 环形缓冲"]
    HM["drv_brush_motor<br/>HRTIM1 + GPIO + TIM1-5"]
    HS["drv_lift_home_sensor<br/>PD14 / PD8 / PB13"]
    PV["drv_power_voltage<br/>ADC3_IN1"]
  end
  subgraph Task["Task 层"]
    CMD["CommandTask<br/>10 ms"]
    CH["ChassisTask<br/>10 ms"]
    AR["ArmTask<br/>10 ms"]
    LI["LiftTask<br/>10 ms"]
    PW["PowerTask<br/>10 ms"]
    TEL["TelemetryTask<br/>事件驱动"]
    OLED["OledTask<br/>100 ms"]
  end
  subgraph Module["Module 层"]
    PROTO["mdl_control_protocol"]
    ARB["mdl_control_arbitration"]
    CHM["mdl_chassis"]
    LIM["mdl_lift"]
    ARM["SO101ARM/<br/>mdl_so101_arm + so101_algorithm"]
    PWR["mdl_power"]
  end
  subgraph Device["Device 层"]
    MOT["dev_brush_motor"]
    STS["dev_sts_servo"]
    SENS["dev_lift_home_sensor"]
    ADP["dev_power_voltage"]
    DISP["ssd1306"]
  end
  K1 --> U2 --> CMD
  BT --> U3 --> CMD
  CMD --> PROTO
  CMD -->|ChassisCmdQueue| CH
  CMD -->|ArmCmdQueue| AR
  CMD -->|LiftCmdQueue| LI
  CH --> CHM --> MOT --> HM
  LI --> LIM --> MOT
  LI --> SENS
  HM --> HS
  HS --> SENS
  AR --> ARM --> STS --> U2
  STS --> U3
  PW --> PWR --> ADP --> PV
  PV --> ADP
  CH & AR & LI & PW --> TEL --> U2 & U3
  OLED --> DISP
  OLED -.只读快照.-> CH & AR & LI & PW
```

- **依赖方向**：Task 调用 Module 与 Device 抽象；Module 通过函数指针或设备结构调用 Device/Driver；Driver 只依赖 HAL 与寄存器，不反向引用任务。
- **共享状态**：跨任务只传递轻量消息（模块队列、遥测队列）与带临界区保护的运行快照；机械臂组合动作执行期间通过 `arm_task_platform_locked()` 与 `s_platform_ready` 对底盘、升降做互锁，不共享执行器目标。
- **算法**：`Application/Algorithm/pid.c`（位置/速度 PID）与 `alg_crc8.c`（CRC-8/ATM）被模块与协议复用。

## 2. 命令接收与分发

```mermaid
sequenceDiagram
  participant SRC as USART2/USART3
  participant DRV as drv_uart (DMA+ring)
  participant CMD as CommandTask
  participant Q as 模块队列
  participant T as Chassis/Arm/Lift Task
  SRC->>DRV: 字节流 (DMA ReceiveToIdle)
  loop 每 10 ms
    CMD->>DRV: available()/read()
    CMD->>CMD: 逐字节 StreamParser 拆帧 + 校验 CRC8
    CMD->>CMD: 校验 SRC 与物理串口一致
    CMD->>Q: 组装 chassis/arm/lift msg 投递
  end
  Q->>T: osMessageQueueGet（排空处理）
  T->>T: 仲裁/状态机/控制
  T->>TEL: telemetry_submit_result/status
```

- USART2 只接受声明 `SRC=HOST(0x02)` 的帧，USART3 只接受 `SRC=BT(0x01)`；来源不符、帧头/CRC 错误、长度错误的帧直接丢弃，不上报 `RESULT`。
- 命令按 `TARGET` 分发；`ARM` 组合命令（0x0B～0x19）由 `command_dispatch_arm()` 统一复制 16 B（抓取/释放 TCP+升降行程）或 4 B（仅升降行程）载荷后投入 `ArmCmdQueue`。
- 三个模块任务每次循环排空各自队列，因此旧命令不会在队列中延迟生效；同一模块的多个待处理命令按入队顺序处理，最终由模块状态机与仲裁决定是否覆盖/拒绝。

## 3. 遥测上报路径

```mermaid
flowchart LR
  R["RESULT/事件<br/>telemetry_submit_result()"] --> Q["TelemetryTxQueue<br/>12 × 72 B FIFO"]
  S["周期状态<br/>telemetry_submit_status()"] --> SLOT["7 个最新值槽位<br/>Chassis/ARM Status/ARM Motion/ARM Demo/ARM Servo/Lift/Power"]
  Q --> TEL["TelemetryTask"]
  SLOT -->|round-robin| TEL
  TEL -->|编码 A5 5A ... CRC8| TX["UART2 与 UART3 同步广播"]
```

- **RESULT 与 DEMO 终态**走优先 FIFO；`STATUS`/`MOTION`/`DEMO 运行态`/`SERVO` 各占独立最新值槽位，旧值被新值覆盖，轮询发送。
- 两路串口共享同一帧内容与 `SEQ`；`telemetry_send_to_sources()` 等待两路 TX DMA 就绪后再发送下一帧，UART 忙时不会丢弃 telemetry 帧。
- 各任务状态提交周期：底盘 50 ms（相位 0 ms）、ARM 50 ms（20 ms）、LIFT 50 ms（40 ms）、POWER 50 ms（10 ms）；ARM MOTION 与 DEMO 100 ms，ARM SERVO 2 Hz。
- 上位机应以 `RESULT`/`DEMO` 终态判断命令完成，以 `STATUS` 作为最新快照；详见 [通信协议](../spec/protocol.md)。

## 4. 组合动作执行路径

```mermaid
flowchart TD
  A["ARM 组合命令 0x0B–0x19"] --> B["ArmTask: 前置检查<br/>状态/持物/来源/窗口/升降底盘/反馈"]
  B -->|失败| R["REJECTED + reason"]
  B --> C["整链预检<br/>在模型副本上逐段规划（无硬件回调）"]
  C -->|失败| R
  C --> D["ACCEPTED；锁定平台（arm_task_platform_locked）"]
  D --> E["逐步：取路线动作 → 设定模型目标/等待 GRIP/等待时间"]
  E --> F{"段完成且平台仍满足?"}
  F -->|否/故障/超时/STOP| G["FAILED/ABORTED；DEMO 终态"]
  F -->|是，非末步| E
  F -->|是，末步且 Carry 停稳| H["COMPLETED；DEMO 终态；释放平台锁定"]
  E -.100 ms.-> DEMO["DEMO 进度快照 0x83"]
  D & G & H --> RES["ARM RESULT 0x81（含终态 tick 与详情）"]
```

- 组合路线来自 `mdl_arm_carry_config.h` 的 `s_arm_routes[]` 与 `s_actions[]`；动作类型包括 `MOVE_POSE`、`MOVE_LINEAR`、`MOVE_J1`、`GRIPPER`、`GRIP`、等待（`0xFF`）与相对请求 TCP 的平移段。
- 预检与执行前检查由 `task_arm_demo_start()`、`task_arm_demo_preflight()` 完成；受理后 ArmTask 独占平台并持续检查底盘/升降新鲜状态，条件失效时中止。
- 终态 `DEMO` 先于匹配 `RESULT` 进入 FIFO，用于把终态持物/进度与 `RESULT` 配对；运行中的周期 `DEMO` 只用于展示进度，完成状态以终态 `DEMO` 为准。
- 详细路线、步数、窗口与持物语义见 [通信协议](../spec/protocol.md) 与 [Carry 联调说明](../spec/arm_carry.md)。

## 5. 启动与复位路径

- `main()` 在 HAL 初始化前记录并清除复位标志；`task_arm_set_reset_flags()` 决定是否自动 HOME。
- ArmTask 的 `INIT → ENABLE_TORQUE → HOME/IDLE → EXECUTE/WAIT_TARGET/REACHED` 状态机完成舵机读取、目标提交、使能与回零；LiftTask 的启动寻零等待 `arm_task_platform_locked()` 放行后才开始。
- 复位原因不满足自动 HOME 条件时，ArmTask 进入 IDLE 并保持 `home_required=1`，仅允许 STOP/HOME/CLEAR_FAULT/DISABLE_TORQUE；`HOME` 可从故障或扭矩关闭状态发起恢复流程。
- 完整判据与异常路径见 [系统说明](system.md#4-复位home-与安全互锁) 与 [通信协议](../spec/protocol.md#83-home)。

## 6. 代码入口索引

| 功能 | 入口文件 | 关键函数 |
| --- | --- | --- |
| 复位标志与调度初始化 | `Core/Src/main.c`、`Core/Src/app_freertos.c` | `main`、`MX_FREERTOS_Init`、`arm_task_set_reset_flags` |
| 命令接收分发 | `Application/Task/task_command.c` | `StartCommandTask`、`command_dispatch_frame` |
| 协议编解码 | `Application/Module/mdl_control_protocol.c/.h` | `control_protocol_input_byte`、`control_protocol_encode_frame` |
| 遥测调度 | `Application/Task/task_telemetry.c` | `telemetry_submit_result`、`telemetry_submit_status`、`StartTelemetryTask` |
| 底盘 | `Application/Task/task_chassis.c`、`Application/Module/mdl_chassis.c` | `StartChassisTask`、`chassis_update`、`chassis_IK`、`chassis_FK_and_odometry` |
| 升降 | `Application/Task/task_lift.c`、`Application/Module/mdl_lift.c` | `StartLiftTask`、`lift_update`、`lift_start_home`、`lift_process_reference_event` |
| 机械臂与组合动作 | `Application/Task/task_arm.c`、`Application/Module/SO101ARM/` | `StartArmTask`、`task_arm_demo_start`、`so101_arm_set_linear_pose`、`so101_pose_ik` |
| 电源与 OLED | `task_power.c`、`task_oled.c`、`mdl_power.c` | `StartPowerTask`、`power_update`、`StartOledTask` |
