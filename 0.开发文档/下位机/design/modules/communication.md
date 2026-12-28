# 命令解析、仲裁与遥测

## 概述

本模块是下位机与外部控制端之间的唯一通信适配层：CommandTask 从两路串口接收并解析二进制帧，按目标模块投递给 Chassis/Arm/Lift 任务；各任务在受理命令时通过统一仲裁结构决定控制来源归属；TelemetryTask 将 `RESULT` 与周期 `STATUS` 编码广播到两路串口。协议字段、命令编号和状态布局见 [通信协议](../../spec/protocol.md)。

## 1. 目标与范围

- 两条独立输入：USART2（K1 上位机，`SRC=HOST//0x02`）与 USART3（HC-05 蓝牙，`SRC=BT//0x01`），均 115200 8N1、DMA 空闲接收。
- 两条独立输出：所有 `STATUS`、`RESULT`、`DEMO`、`MOTION`、`SERVO` 帧同内容广播到 USART2 与 USART3（共享帧序号）。
- 通信层只做帧解析、物理来源校验、命令分发与结果/状态调度；不判断 IK、到位、夹持或业务成功。
- 不建立命令队列跨模块协调：每个模块独立队列（深度 8），由任务排空；机械臂组合动作的独占性由 ArmTask 状态机实现。

## 2. 实现结构

| 文件 | 职责 |
| --- | --- |
| `Application/Driver/drv_uart.c/.h` | USART1/2/3 DMA 空闲接收至 128 B DMA 缓冲，搬入 256 B 环形 FIFO；DMA 发送 256 B 缓冲与忙标志；错误回调与重试 |
| `Application/Task/task_command.c` | 初始化两路协议解析器；10 ms 轮询 `uart3→BT`、`uart2→HOST`，逐字节喂入 `StreamParser`；按 `TARGET` 校验长度并组装消息投递到队列 |
| `Application/Module/mdl_control_protocol.c/.h` | CRC-8/ATM、帧头/长度/CRC 校验、命令枚举与载荷结构、`control_protocol_encode_frame()` |
| `Application/Module/mdl_control_arbitration.c/.h` | 通用控制来源所有权与超时判断（当前所有者或空闲才可受理；接受时刷新时间；释放/超时） |
| `Application/Task/task_telemetry.c` | 12×72 B RESULT FIFO + 7 个最新值 STATUS 槽位；优先发送 RESULT，轮询状态槽；两路 UART 广播 |
| `Application/Task/task_chassis.c`、`task_lift.c`、`task_arm.c` | 各任务在受理命令前调用 `control_arbitration_*()`；产生 RESULT/STATUS/DEMO/MOTION/SERVO 上传 |

关键函数：

| 函数 | 职责 |
| --- | --- |
| `StartCommandTask` | 初始化两路解析器与 UART，周期轮询接收 |
| `command_poll_uart` / `control_protocol_input_byte` | 从环形 FIFO 读取字节并逐字节拆帧，回调分发 |
| `command_dispatch_frame` | 校验帧 `SRC` 与物理串口一致；更新对应串口最后有效帧时间；分发到目标模块 |
| `command_dispatch_chassis/arm/lift` | 按命令与精确 payload 长度组装模块消息；长度不符则丢弃 |
| `control_arbitration_can_accept/accept/release/is_timeout` | 模块级所有权判断与超时（无符号 tick 差值兼容回绕） |
| `telemetry_submit_result` | 写入 RESULT FIFO（最多等待 5 ms）；队列满返回失败 |
| `telemetry_submit_status` | 更新对应 `(target, cmd)` 最新值槽位并置 pending（关中断保护） |
| `telemetry_take_pending_status` | 轮询 7 个槽位，取一个 pending 值并清标志 |
| `telemetry_send_to_sources` | 按 destination 路由到 USART2/USART3；发送忙时 1 ms 等待 |

## 3. 接收与分发语义

- **来源校验**：帧声明的 `SRC` 必须等于物理串口（USART2→`HOST`，USART3→`BT`），否则丢弃；帧头、CRC、长度错误或 payload 超 64 B 均丢弃且不返回 RESULT。
- **长度严格匹配**：各命令按协议规定的 packed payload 长度检查；长度不符不投递（LIFT 未知命令/长度错误直接忽略，ARM 未知命令返回 `REJECTED/UNKNOWN_CMD`）。
- **广播与 ACK 边界**：蓝牙发出的命令与 K1 发出的命令走同一模块状态机；`K1` 上位机侧依赖 `RESULT.request_source` 区分归属，不把另一控制端的结果当作自己的回执。
- **STOP 优先级**：STOP 命令无需仲裁即可受理；但串口队列仍按任务周期处理（≤10 ms 任务延迟 + 排空顺序）。

## 4. 控制来源仲裁

- 结构体保存 `active_source` 与 `last_control_tick`；新命令仅在空闲或同来源时被接受，接受时刷新时间。
- 底盘：`MOV` 需仲裁；`STOP` 立即停车并释放；`ODOM` 任意来源、不影响所有权。500 ms 未收到当前来源 `MOV` 自动停车并置 TIMEOUT。
- 升降：`HOME`/`MOVE_Z` 需仲裁；`STOP` 释放；`CLEAR_FAULT` 不清除所有权（但清故障流程会释放）；10 s 控制超时进入故障；回零超时、堵转进入故障。
- 机械臂：运动类命令（MOVE/GRIPPER/GRIP/组合）需仲裁；同来源新目标取代旧目标并上报 `SUPERSEDED`；STOP/DISABLE_TORQUE 任意来源并释放；CLEAR_FAULT 保持所有权；HOME 是显式恢复请求，可替换旧请求并取得所有权。
- 仲裁实现只保证“单一来源驱动”和超时保护，不实现业务优先级（K1 与蓝牙同时操作时由现场规则避免）。

## 5. 遥测调度

- **RESULT FIFO 优先**：组合动作终态（含 `DEMO` 终态）、命令结果入队 FIFO，最多 12 帧；TelemetryTask 每轮先以 1 ms 超时取 FIFO；队列满时提交返回失败。
- **STATUS 最新值**：7 个槽位分别为 `CHASSIS STATUS`、`ARM STATUS`、`ARM MOTION`、`ARM DEMO`、`ARM SERVO`、`LIFT STATUS`、`POWER STATUS`；各槽位只保留最新值，允许覆盖未发送的旧快照。
- **周期与相位**：底盘 50 ms（0 ms 相位）、ARM STATUS 50 ms（20 ms）、LIFT 50 ms（40 ms）、POWER 50 ms（10 ms）；ARM MOTION/DEMO 100 ms、SERVO 2 Hz；各任务周期始终为 10 ms，不被遥测阻塞。
- **广播**：每帧带共享递增 `telemetry_seq` 发往两路串口；发送函数等待两路 TX DMA 就绪后再处理下一帧，串口故障可能阻塞后续上报。
- **帧编码**：`control_protocol_encode_frame(CTRL_SRC_MCU, target, cmd, seq, payload, len, ...)` 统一加 `A5 5A`、SRC=0x10、长度与 CRC。

## 6. UART 驱动与恢复

- RX 使用 `HAL_UARTEx_ReceiveToIdle_DMA`，128 B DMA 缓冲转入 256 B 环形 FIFO；满时丢弃最旧字节。正常 DMA 不会被任务轮询重启。
- TX 使用单 256 B 缓冲 + `tx_busy` 标志；发送完成/错误回调清除忙标志；仅错误回调在 `g_tx_state==READY` 时释放忙标志，避免覆盖仍在进行的 DMA。
- `uart2_driver.init`/`uart3_driver.init` 在 CommandTask 启动时调用；USART1 由 ArmTask 舵机组初始化。
- 任务侧 `available()` 轮询中，若 DMA 启动/回调重启失败且 HAL 处于 READY，会重试启动；接收错误不终止独立 TX 传输。

## 7. 边界与验证状态

- 已离线验证（`Tools/arm_debug/tests` 与 `check_protocol_sync.py`）：帧编码/解码、CRC8、载荷长度、15 条组合命令编号与字段、DEMO 步数与终态配对逻辑。
- 历史实机记录见 [通信协议](../../spec/protocol.md) 与 [外部放置三组](../../spec/external_place_demo.md#验证状态)；协议中记录的部分现场验证只覆盖列出命令、固件和场景，不代表所有异常路径已验收。
- 未在本次交付重新测试：两路串口同时高负载、长时断连重连、DMA 错误恢复与队列满边界。源码实现与状态上报语义以头文件/任务代码为准。
