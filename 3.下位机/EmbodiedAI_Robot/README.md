# EmbodiedAI_Robot 下位机固件

面向 K1Muse 药房机器人的 STM32G474VCT6 固件工程（MDK-ARM AC6 + FreeRTOS）。固件负责四轮全向底盘、升降机构、SO-101 五自由度机械臂与夹爪的实时控制，处理来自 K1 上位机（USART2）或蓝牙调试端（USART3）的二进制帧命令，并在 50 ms 周期上报底盘、机械臂、升降、电源与舵机状态。

固件源码来源、交付整理内容与验证状态见上级目录 [下位机交付说明](../README.md)；引脚与接线见 [接线与引脚](../接线与引脚.md)；设计、协议与标定文档见 [下位机开发文档](../../0.开发文档/下位机/README.md)。

## 1. 上电与复位安全约束

**通电、烧录、按 RESET 或触发软件复位前，确认空夹、回程和升降路径净空、急停可用。**

- **自动回零**：复位标志含 BORRSTF、PINRSTF 或 SFTRSTF，且不含 IWDGRSTF、WWDGRSTF、LPWRRSTF、OBLRSTF 时，ARM 自动 HOME（夹爪目标 0 rad），到位后 LIFT 自动寻零；STM32 不等 K1，也不检查起始姿态。J-Link 烧录后的软件复位会触发这一路径。串口重连本身不触发回零。
- **`HOME_REQUIRED`**：看门狗、低功耗、选项字节复位或原因不明时，若六路舵机反馈正常，固件保持当前位置并报告 `diag_code=11`（`HOME_REQUIRED`）；底盘移动、升降运动及普通机械臂命令被拦截。确认空载和净空后，通过 Web 下位机恢复、K1 启动准备或 PC `home` 执行一次 HOME。若 LIFT 寻零被 STOP 或互锁中断，须单独检查并执行 `lift home`。
- **共享空间互锁**：首次 ARM HOME 到位前 LIFT 不启动寻零；ARM 不在 HOME/Carry 停稳、忙或故障时，底盘与升降被锁定；LIFT 运动中 ARM/底盘锁定。反馈恢复后不重放旧动作。
- **Carry**：组合动作正常结束保持 Carry 姿态；若上位机另发 HOME 则按命令回零。`DISABLE_TORQUE` 后持物状态未知，重连或重启不能从夹爪角度还原夹持结果。
- **调试工具**：PC 的 Ctrl+C、`cancel`、超时与退出都不会自动发送 STOP；结果未确认前禁止继续运动。

完整复位判据、互锁与持物语义见 [通信协议](../../0.开发文档/下位机/spec/protocol.md)、[Carry 联调说明](../../0.开发文档/下位机/spec/arm_carry.md) 与 [下位机系统设计](../../0.开发文档/下位机/design/system.md)。

## 2. 工程结构

| 路径 | 内容 |
| --- | --- |
| `Application/Task/` | FreeRTOS 任务：`task_command`（命令解析分发）、`task_chassis`、`task_lift`、`task_arm`、`task_telemetry`、`task_power`、`task_oled` |
| `Application/Module/` | 业务模型：`mdl_control_protocol`、`mdl_control_arbitration`、`mdl_chassis`、`mdl_lift`、`mdl_power`、`SO101ARM/`（FK/IK、轨迹、舵机管理与配置）、`mdl_arm_demo_config.h`（冻结旧表）、`mdl_arm_carry_config.h`（活动动作表） |
| `Application/Device/` | 设备抽象：有刷电机、STS 舵机、升降传感器、电源采样、SSD1306 OLED |
| `Application/Driver/` | 寄存器/HAL 驱动：`drv_brush_motor`（HRTIM + MP6612 + 编码器）、`drv_uart`（DMA 空闲接收 + 环形缓冲）、`drv_lift_home_sensor`、`drv_power_voltage` |
| `Application/Algorithm/` | PID 控制与 CRC-8/ATM |
| `Core/`、`Drivers/`、`Middlewares/` | CubeMX 生成的初始化、HAL、FreeRTOS/CMSIS；配置源为 `EmbodiedAI_Robot.ioc` |
| `MDK-ARM/` | Keil MDK-ARM（Arm Compiler 6）工程文件 |
| `Tools/arm_debug/` | PC 机械臂/升降调试台、动作表导出器、串口帧生成/解析、离线测试与模拟 MCU |
| `Tools/check_protocol_sync.py` | 核对固件头文件、PC 工具与 `robo_k1` 上位机接口/默认点位的一致性 |
| `Tools/FreeRTOS_AC6_Port/`、`Tools/fix_freertos_ac6_port.ps1` | CubeMX 重新生成后恢复 AC6 兼容 FreeRTOS 端口的备份与脚本 |
| `Tools/lift_calibration/` | 升降标定辅助目录（本地输出不入库） |

任务周期、栈大小与优先级：命令/底盘/机械臂/升降任务 10 ms 周期；命令任务 `High`，底盘/机械臂/升降 `AboveNormal`，遥测与电源 `Normal`，OLED `Low`、100 ms；所有任务使用 1000 Hz tick。状态上报周期 50 ms，首次提交相位分别 0/20/40/10 ms（底盘/机械臂/升降/电源），机械臂 MOTION 与 DEMO 100 ms、SERVO 2 Hz。

## 3. PC 调试与标定工具

使用 `Tools/arm_debug/` 可通过 HC-05 蓝牙（USART3）或 USB-TTL（USART2）调试机械臂、升降与组合动作，并生成/校验串口帧与固件动作表。完整命令、步间调参、路线与故障排查见 [PC 调试台使用说明](../../0.开发文档/下位机/spec/arm_debug_workbench.md)。

```powershell
python Tools/arm_debug/arm_debug.py ports
python Tools/arm_debug/arm_debug.py --port COM7   # COM7 按实际蓝牙传出端口替换
```

- 首次安装依赖：在固件工程根目录创建虚拟环境并按 `Tools/arm_debug/requirements.txt` 安装；也可直接双击 `Tools/arm_debug/start_debug.bat`。
- 无设备时可执行 `python -B Tools/arm_debug/arm_debug.py list`、`preview top-pick`、`preview front-pick` 查看路线，不发送运动帧。
- 组合命令帧与回包解码：`python -B Tools/arm_debug/serial_frames.py generate|decode`，说明见 [串口助手测试](../../0.开发文档/下位机/spec/serial_test.md)。

### 动作表与点位

组合动作点位唯一配置源为 `Tools/arm_debug/profiles.json`（schema 3：`carry` 为 PC 公共 Carry 试验参数，`firmware` 为冻结旧表点位与路线）。

- 当前活动表：`Application/Module/mdl_arm_carry_config.h`，由 `python -B Tools/arm_debug/export_demo_profile.py --carry` 生成；`--check` 只读校验活动表与配置一致。当前正抓/正放请求窗口为 X 425～435 mm、Y ±15 mm、Z 35～45 mm，默认参考 TCP `[0.430, 0, 0.040]` m。
- 冻结旧表：`Application/Module/mdl_arm_demo_config.h`，保留旧 `[0.358, 0, 0.092]` m 参考点，仅作历史兼容与旧帧对照。
- JSON 变更和新源码不会自动更新板上动作；修改动作表或源码后须重新用 MDK-ARM 构建并烧录。PC 试验配置不得未经确认直接导出为固件表。

## 4. 构建与烧录

- 开发环境：Windows + MDK-ARM（Arm Compiler 6）与 STM32CubeMX；工程文件 `MDK-ARM/EmbodiedAI_Robot.uvprojx`。
- 外设配置以 `EmbodiedAI_Robot.ioc` 为准；不要直接修改 CubeMX 生成且位于管理区内的 `Core/`、`Drivers/`、`Middlewares/` 内容。
- CubeMX 重新生成代码后若 FreeRTOS 端口回到 `RVDS/ARM_CM4F`（AC5 语法），在固件根目录按 `Tools/powershell_command.txt` 执行 `Tools/fix_freertos_ac6_port.ps1` 恢复 AC6 端口，再重新编译。
- 构建产物（`.hex`/`.axf`/`.map`、`MDK-ARM/EmbodiedAI_Robot/`、`MDK-ARM/out/` 等）由 `.gitignore` 排除，不入库。烧录与在线调试经 SWD（PA13/PA14）或 CMSIS-DAP/J-Link；烧录后可能触发自动回零，见第 1 节。
- 蓝牙模块 HC-05 必须 5 V 供电，串口 115200 8N1；Windows 配对后的传出 COM 口因机器而异，用 `arm_debug.py ports` 查看。

## 5. 离线检查与验证状态

在 `Tools/arm_debug` 目录执行：

```powershell
python -B -m unittest discover -s tests
python -B export_demo_profile.py --check
python -B ../check_protocol_sync.py
python -B ../check_protocol_sync.py --mcu-only
```

- `unittest` 使用模拟目标覆盖命令编码、CRC、路线、GRIP/互锁与 DEMO 终态；`export_demo_profile.py --check` 只读核对活动表；`check_protocol_sync.py` 同时核对 PC 工具与 `robo_k1` 上位机的 15 条组合命令、载荷/CRCs/默认点位。
- 本交付目录内已运行通过上述离线检查（105 项单测 + 动作表校验 + 上下位机接口同步）。本次整理**未执行** MDK-ARM 重新编译、烧录或实机运动验证；代码是否可直接编译与实机行为以原工程环境和历史验证记录为准。
- 历史协议与动作的验证结论、适用固件与局限见 [通信协议](../../0.开发文档/下位机/spec/protocol.md) 与 [外部放置三组](../../0.开发文档/下位机/spec/external_place_demo.md#验证状态)。

## 6. 文档入口

- 交付总览：[../README.md](../README.md) · 接线与引脚：[../接线与引脚.md](../接线与引脚.md)
- 开发文档总览：[../../0.开发文档/下位机/README.md](../../0.开发文档/下位机/README.md)
- 协议与命令：[通信协议](../../0.开发文档/下位机/spec/protocol.md) · [Carry 联调说明](../../0.开发文档/下位机/spec/arm_carry.md)
- 标定与测试：[升降标定参考](../../0.开发文档/下位机/spec/lift_calibration.md) · [PC 调试台](../../0.开发文档/下位机/spec/arm_debug_workbench.md) · [串口助手测试](../../0.开发文档/下位机/spec/serial_test.md) · [外部放置与验证](../../0.开发文档/下位机/spec/external_place_demo.md)
- 设计与规格：[系统设计](../../0.开发文档/下位机/design/system.md) · [系统架构](../../0.开发文档/下位机/design/architecture.md) · [模块文档](../../0.开发文档/下位机/design/modules/README.md) · [Spec 索引](../../0.开发文档/下位机/spec/README.md)
