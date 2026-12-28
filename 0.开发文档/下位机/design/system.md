# 下位机系统说明

## 1. 目标与范围

K1Muse 下位机以 STM32G474VCT6 为核心，负责机器人运动与作业执行器的实时控制：

- 接收 K1 上位机（USART2）或 HC-05 蓝牙（USART3）的二进制命令，解析并分发给底盘、升降、机械臂任务；
- 维持底盘、升降与机械臂的闭环运动、限位、到位判据与安全互锁；
- 执行固件内置的组合动作路线（抓取、放置、平台存取、Carry），对上位机只暴露整链受理/进度/终态；
- 每 50 ms 周期上报各模块状态、以 2 Hz 上报舵机健康信息，并在 OLED 上提供本地只读状态页；
- 仅上报 3S 电池电压状态（不自动限制执行器）。

下位机不负责导航、视觉、物品识别、路径规划或业务状态机；这些由 K1 上位机完成。协议与帧布局见 [通信协议](../spec/protocol.md)，上位机适配见 `0.开发文档/上位机/spec/communication.md`。

## 2. 硬件与运行环境

| 项目 | 配置 |
| --- | --- |
| MCU | STM32G474VCT6，Cortex-M4F，LQFP100 |
| 时钟 | HSE 12 MHz，PLL M=/1、N=×24、R=/2 → SYSCLK 144 MHz；HCLK/PCLK1/PCLK2 不分频 |
| RTOS | FreeRTOS（CMSIS-RTOS2 封装），tick 1000 Hz，抢占式，堆 16 KiB，栈溢出检查等级 2 |
| 存储/外设 | Flash 256 KiB、SRAM 128 KiB（按工程器件配置/链接地址）；HRTIM1、TIM1–5、USART1–3、I2C1、ADC3、DMA |
| 执行器 | 4 路底盘有刷电机 + 1 路升降有刷电机（MP6612 驱动、HRTIM1 PWM、GPIO 方向/nSLEEP、TIM1–5 编码器） |
| 机械臂 | SO-101 五自由度 + 夹爪，6 路 STS 舵机经 USART1（1 Mbps）总线控制 |
| 传感器 | 升降 bottom/middle/top 三位置开关（核心板 U2-23/21/19 → PD14/PD8/PB13）；3S 电池分压（核心板 U14 → R9/R10 → U13 缓冲 → PB1/ADC3_IN1） |
| 人机接口 | SSD1306 128×64 OLED（I2C1，地址 0x3C）；用户按键 PB0、用户 LED PD15 |
| 调试 | SWD（PA13/PA14）；USART2 115200 8N1（K1）；USART3 115200 8N1（HC-05，5 V 供电） |

引脚、板级端子与线束记录见 [`3.下位机/接线与引脚.md`](../../../3.下位机/接线与引脚.md)：第 2–3 节为引脚与电源，第 4 节按原理图列出 K1↔核心板 U11、核心板↔驱动板 H1–H5、驱动板 6-pin 电机口（升降 CN1 脚序镜像）、电源分配板、HC-05、舵机适配板、OLED/SWD/电池采样端子；除升降传感器与 LD06 外，线束颜色与支路分配仍待现场补记。

## 3. 软件分层与任务划分

源码位于 `Application/`，为四层加算法库：

| 层 | 路径 | 职责 |
| --- | --- | --- |
| Task | `Application/Task/` | FreeRTOS 任务入口、消息队列消费、状态机与周期调度；各任务独占对应执行模块 |
| Module | `Application/Module/` | 业务与运动模型：协议编解码、控制仲裁、底盘运动学、升降状态机/PID、SO-101 模型与轨迹、电源状态 |
| Device | `Application/Device/` | 设备抽象与函数指针驱动接口：有刷电机、STS 舵机、升降传感器、电源采样、OLED |
| Driver | `Application/Driver/` | HAL/寄存器实现：HRTIM+方向+编码器、UART DMA 环缓、GPIO 传感器、ADC |
| Algorithm | `Application/Algorithm/` | PID 控制器、CRC-8/ATM |

任务配置（`Core/Src/app_freertos.c` 与各 `task_*.c`）：

| 任务 | 优先级 | 栈（字） | 周期 | 主要职责 |
| --- | --- | ---: | --- | --- |
| CommandTask | High | 512 | 10 ms | 轮询 USART2/USART3 的 DMA 接收缓存，逐字节拆帧、校验并投递到模块队列 |
| ChassisTask | AboveNormal | 512 | 10 ms | 排空底盘队列、看门狗/锁定检查、IK/FK 与里程计、轮速 PID、状态上报 |
| ArmTask | AboveNormal | 512 | 10 ms | 机械臂状态机（初始化/使能/回零/执行/保持）、组合动作、GRIP、模型更新、舵机遥测 |
| LiftTask | AboveNormal | 512 | 10 ms | 升降队列、回零/移动、参考传感器校准、互锁、故障/超时、状态上报 |
| TelemetryTask | Normal | 256 | 事件驱动（1 ms 轮询） | 从 RESULT FIFO 与各模块最新 STATUS 槽位编码并广播到 USART2/3 |
| PowerTask | Normal | 256 | 10 ms | ADC 电压更新、状态去抖、状态上报 |
| OledTask | Low | 128 | 100 ms | 4 页 OLED 刷新与按键翻页 |

队列（`MX_FREERTOS_Init`）：

| 队列 | 深度 × 项大小 | 生产者 → 消费者 |
| --- | --- | --- |
| `ChassisCmdQueue` | 8 × 20 B | CommandTask → ChassisTask |
| `ArmCmdQueue` | 8 × 32 B | CommandTask → ArmTask |
| `LiftCmdQueue` | 8 × 12 B | CommandTask → LiftTask |
| `TelemetryTxQueue` | 12 × 72 B | 各模块 RESULT/事件 → TelemetryTask |

各模块另有只读快照（`s_arm_runtime_state`、`s_chassis_runtime_state`、`s_lift_task`、`g_power_state`，关键交接使用临界区）供 OLED 与跨模块互锁检查读取。

## 4. 复位、HOME 与安全互锁

这是下位机设计中最关键的安全策略，源码集中在 `Core/Src/main.c`、`Application/Task/task_arm.c`、`task_lift.c`、`task_chassis.c`：

- **复位标志决定启动行为**：`main()` 在 HAL 初始化前读取并清除 `RCC->CSR`，由 `arm_task_set_reset_flags()` 记录是否进入自动 HOME。BOR/PIN/SFT 复位且无 IWDG/WWDG/LPWR/OBL 时，ARM 自动回零并在到位后放行 LIFT 启动寻零；其他复位在反馈正常时保持当前位置并设置 `home_required`，报告 `ARM_DIAG_HOME_REQUIRED`（11），拦截除 STOP/HOME/CLEAR_FAULT/DISABLE_TORQUE 外的命令。
- **使能流程**：复位后不信任舵机目标寄存器，先读取六路反馈、将当前位置提交为保持目标、等待写入队列排空并验证新反馈与目标一致，再使能扭矩；任何反馈超时、总线故障或参数错误进入故障状态。
- **共享空间互锁**：`arm_task_platform_locked()` 汇总“平台未就绪 / 组合动作执行中 / ARM 未完成 HOME / ARM 忙或故障 / 状态超过 100 ms 未刷新”。锁定后底盘任务停止并释放控制权，升降任务中止运动并上报 ABORTED/FAILED；LIFT STOP 还会取消尚未执行的启动寻零。反向地，ARM 组合动作要求 LIFT 已回零、静止无故障且底盘 IDLE 无堵转，执行中若平台条件失效则中止组合动作。
- **控制失效保护**：底盘 500 ms 未收到当前控制源 `MOV` 自动停车并进入 TIMEOUT 状态；ARM/LIFT 10 s 控制超时（慢轨迹按计划时长有界延长）自动保持/停止并上报失败；升降 HOME、移动与 ARM HOME 均有超时；堵转与传感器未初始化进入故障。
- **执行中独占**：组合动作激活时，其他 ARM 命令（STOP/HOME/DISABLE_TORQUE 除外）以 BUSY 拒绝；LIFT 的 HOME/MOVE_Z 返回 BUSY 而不覆盖动作；STOP 可中止组合动作（释放前保留已确认夹持）。
- **STOP 语义**：ARM/LIFT 的 STOP 停止当前运动并释放控制来源，对当前在途请求产生 ABORTED，STOP 自身返回 COMPLETED；不会自动回零、张爪或重放。

## 5. 持物与姿态语义

下位机维护两类跨命令事实，供组合动作前置条件与上位机判断：

- **`holding`**：`0` 未知、`1` 空夹、`2` 已确认持物、`3` 已释放（DEMO 终态）。仅 `GRIP` 接触检测成功可确认持物；张爪到位后为空夹；发张爪开始/持物中/复位/失能/故障/组合动作执行中等边界会转为未知。夹爪位置固定后，物品滑出不会被检测到；`holding=3`（已释放）只表示张爪完成，落稳状态需现场确认。
- **`posture`**：`0` 未知、`1` Carry、`2` 其他（如 HOME）。仅当 HOME 完成、无故障、夹爪反馈新鲜且空闲时根据五关节是否处于 Carry 参考位判定；组合动作要求起点在 Carry 或 HOME 停止状态，成功后回到 Carry。

持物语义与上位机配合：K1 发送无参数 `GRIP` 并在收到匹配 `COMPLETED` 后才搬运；组合请求结束后持物/进度由终态 `DEMO` 记录，`STATUS.is_busy=false` 与夹爪角度不足以判断持物状态。详见 [Carry 联调说明](../spec/arm_carry.md) 与 [通信协议](../spec/protocol.md)。

## 6. 配置与参数来源

| 类别 | 位置 |
| --- | --- |
| 通信帧/命令/状态结构 | `Application/Module/mdl_control_protocol.h` 与 `mdl_control_protocol.c` |
| 底盘几何与限速 | `Application/Module/mdl_chassis_config.h`；电机 PID/编码器常数在 `task_chassis.c` |
| 升降行程、传感器标定、PID/超时 | `Application/Module/mdl_lift_config.h`；位置环 PID 在 `task_lift.c` 的 `s_lift` 初始化 |
| 机械臂关节限位、舵机零位、速度/加速度、抓取与保护阈值 | `Application/Module/SO101ARM/mdl_so101_arm_config.h`、`mdl_so101_arm.h/.c`、`so101_algorithm.c`；舵机配置表在 `task_arm.c` |
| 组合动作点位与路线 | `Tools/arm_debug/profiles.json` → `mdl_arm_carry_config.h`（活动表，`--carry` 生成）；`mdl_arm_demo_config.h` 为冻结旧表 |
| 电池阈值与 ADC 换算 | `Application/Module/mdl_power_config.h` |
| OLED 引脚/周期/页面 | `Application/Task/task_oled.c`、`Core/Src/i2c.c` |
| 外设初始化 | `EmbodiedAI_Robot.ioc` 与 `Core/Src/*.c`（CubeMX 生成） |

点位与部分阈值为实机标定值或试测值（如升降上限 0.495 m、正抓窗口 0.425～0.435 m），修改前须按 [升降标定参考](../spec/lift_calibration.md) 与 [PC 调试台使用说明](../spec/arm_debug_workbench.md) 复核。

## 7. 验证状态与边界

- 已离线验证：`Tools/arm_debug` 105 项单元测试通过；`export_demo_profile.py --check` 通过；`check_protocol_sync.py`（含 `--require-front`）与 `robo_k1` 上位机接口一致。
- 历史实机验证：各协议扩展、三组顶放/平台取物、部分正抓/正放与 GRIP 行为在原文段记录了日期、固件和场景；这不是全部命令与异常分支的完整验收。
- 待验证项：升降上限为试测值；机械臂部分保护阈值（温度/电压/负载/电流）与夹爪检测参数需按当前实物复核；搬运中物品滑出不会反映到 GRIP 反馈；电池状态只用于遥测；本交付版本未重新编译、烧录或实机测试。
- 详细行为、字段与历史证据见 [通信协议](../spec/protocol.md)、[Carry 联调说明](../spec/arm_carry.md)、[升降标定参考](../spec/lift_calibration.md) 与 [外部放置三组](../spec/external_place_demo.md)。
