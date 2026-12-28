# 下位机交付说明

[仓库首页](../README.md) · [赛事佐证材料导航](../赛事佐证材料导航.md) · [实机演示时间轴](../6.演示视频/README.md)

本目录包含 K1Muse 药房机器人下位机的完整交付材料：STM32G474VCT6 固件源码、PC 调试与标定工具、接线与引脚说明。配套的设计、协议与标定文档位于 [下位机开发文档](../0.开发文档/下位机/README.md)。

## 1. 目录结构

| 路径 | 内容 |
| --- | --- |
| [EmbodiedAI_Robot/README.md](EmbodiedAI_Robot/README.md) | 固件工程说明：上电/复位与安全约束、构建烧录、PC 调试入口 |
| [EmbodiedAI_Robot/Application/](EmbodiedAI_Robot/Application/) | 应用层代码：[Task/](EmbodiedAI_Robot/Application/Task/) 实时任务、[Module/](EmbodiedAI_Robot/Application/Module/) 业务模型、[Device/](EmbodiedAI_Robot/Application/Device/) 设备抽象、[Driver/](EmbodiedAI_Robot/Application/Driver/) 寄存器/HAL 驱动、[Algorithm/](EmbodiedAI_Robot/Application/Algorithm/) PID 与 CRC8 |
| [EmbodiedAI_Robot/Core/](EmbodiedAI_Robot/Core/)、[Drivers/](EmbodiedAI_Robot/Drivers/)、[Middlewares/](EmbodiedAI_Robot/Middlewares/) | CubeMX 生成的板级初始化、HAL 与 FreeRTOS/CMSIS（以 `EmbodiedAI_Robot.ioc` 为配置源） |
| [EmbodiedAI_Robot/MDK-ARM/](EmbodiedAI_Robot/MDK-ARM/) | MDK-ARM（Arm Compiler 6）工程与启动/分散加载文件 |
| [EmbodiedAI_Robot/Tools/](EmbodiedAI_Robot/Tools/) | PC 调试台 [arm_debug/](EmbodiedAI_Robot/Tools/arm_debug/README.md)（含动作表导出与串口帧工具）、协议同步检查 [check_protocol_sync.py](EmbodiedAI_Robot/Tools/check_protocol_sync.py)、FreeRTOS AC6 端口修复脚本、升降标定辅助 |
| [接线与引脚.md](接线与引脚.md) | STM32 引脚、电机驱动、编码器、升降三传感器、舵机总线、电源采样、OLED、串口与调试接口 |
| [下位机设计与规格](../0.开发文档/下位机/README.md) | 设计文档、通信协议、标定参考、动作与验证记录 |

## 2. 固件源码来源与版本

当前源码取自团队 `EmbodiedAI_Robot` 仓库 `feature/arm-debug-handoff` 分支的工作树：

- 基线提交：`540d822`（`fix(arm): 按复位来源启动回零并加强底盘和升降互锁`），位于 `0dcdabf`（公共 Carry 动作链、夹持与舵机反馈、重启回零保护）之后，包含 `0x0B`～`0x19` 全部组合命令、`HOME_REQUIRED` 复位来源策略、ARM/LIFT/底盘互锁与 `0x84` 舵机遥测。
- 交付前保留工作树中的一项最终修正：`Application/Task/task_arm.c` 的主机 `GRIPPER` 命令在机械臂处于空夹确认且非组合动作时保持 `holding=EMPTY`，不再无条件置为未知；其余情况（组合动作中、非主机来源或非空夹）仍置为未知。
- 交付整理时完成：移除 `.git`、`.vscode`（含本地盘符路径）、开发协作说明 `AGENTS.md`/`CLAUDE.md`；原 `Documents/` 下的协议与标定文档移入 `0.开发文档/下位机/` 并按文档结构整理；`Tools/check_protocol_sync.py` 与 `Tools/arm_debug/` 中的内部仓库/本地路径引用改为当前交付目录；`Tools/arm_debug/profiles.json` 的参考说明与 `so101_workspace_config.json` 的 URDF 路径已脱敏。
- 当前固件活动动作表为 `Application/Module/mdl_arm_carry_config.h`（由 `export_demo_profile.py --carry` 生成），`mdl_arm_demo_config.h` 为冻结兼容表。

## 3. 构建与烧录

开发环境为 Windows 加 MDK-ARM（Arm Compiler 6）与 STM32CubeMX。外设配置以 `EmbodiedAI_Robot/EmbodiedAI_Robot.ioc` 为准，`Core/`、[Drivers/](EmbodiedAI_Robot/Drivers/)、[Middlewares/](EmbodiedAI_Robot/Middlewares/) 中的 CubeMX 管理区由生成工具维护。CubeMX 重新生成代码后若 FreeRTOS 端口被恢复为 AC5 语法，按 `EmbodiedAI_Robot/Tools/powershell_command.txt` 运行 `Tools/fix_freertos_ac6_port.ps1` 修复后重新编译。

- 工程文件：[EmbodiedAI_Robot.uvprojx](EmbodiedAI_Robot/MDK-ARM/EmbodiedAI_Robot.uvprojx)。
- 构建产物（`.hex`/`.axf`/`.map`）不入库；烧录前确认机械臂、升降路径净空且急停可用。
- **上电/复位自动回零**：BOR、PIN、SFT（含 J-Link 烧录后的软件复位）且无看门狗/低功耗/选项字节等异常标志时，固件读取六路舵机反馈并使能后自动 ARM HOME，到位后自动 LIFT 回零；其他复位在反馈正常、无其他优先诊断且仍需回零时报告 `HOME_REQUIRED`（`diag_code=11`），等待显式 HOME。舵机故障、总线超时等优先报告对应诊断。串口重连本身不触发回零。详见 [通信协议 §8.3 与 §9](../0.开发文档/下位机/spec/protocol.md) 与 [Carry 联调说明](../0.开发文档/下位机/spec/arm_carry.md)。

## 4. PC 调试与标定工具

`EmbodiedAI_Robot/Tools/arm_debug/` 可脱离 K1 直接通过 HC-05 蓝牙（USART3）或 USB-TTL（USART2）调试机械臂、升降与组合动作，并生成/校验串口帧与固件动作表。

完整命令、安全前提、步间调参、路线与固件命令对照见 [PC 调试台使用说明](../0.开发文档/下位机/spec/arm_debug_workbench.md)。常用离线检查：

```powershell
cd 3.下位机/EmbodiedAI_Robot/Tools/arm_debug
python -B -m unittest discover -s tests
python -B export_demo_profile.py --check
python -B ../check_protocol_sync.py            # 同时核对 robo_k1 上位机接口
python -B ../check_protocol_sync.py --mcu-only # 只核对 MCU 与 PC 工具
```

- `profiles.json` 是动作点位唯一配置源；`--check` 只读校验活动表 `mdl_arm_carry_config.h`，`--carry` 才重写该表。修改 `profiles.json`、源码或动作表后须重新构建并烧录，PC 的 `reload` 不更新板上动作表。
- 机械臂与升降的实机调试逐个确认载物、姿态、净空与急停；PC 的取消、超时与退出不会自动发送 STOP，结果确认后再继续运动。

## 5. 接线、硬件与安全边界

- 引脚、电机驱动、编码器、升降传感器与供电采样见 [接线与引脚.md](接线与引脚.md)；板级原理图、PCB 与实物照片位于 `../1.机械结构/硬件/`（下位机核心板、电机驱动板、电源分配板）。
- 3S 电池电压用于遥测与 OLED 显示，不参与执行器使能；底盘速度失效由 500 ms 看门狗停车，ARM/LIFT 控制失效由 10 s 超时与互锁处理。
- 补齐内容：K1 左十九/右十六/左二十 ↔ 核心板 U11、核心板 U5–U9 ↔ 驱动板 H1–H5、驱动板 6-pin 电机口 U3/U6/U8/U10 与升降 CN1（脚序镜像）、驱动板 U4/DC1/SW1/H7/H6、电源分配板 U1/U2/U10–U13/U8/U9、HC-05 接 H1、舵机接 U10 与 Bus Servo Adapter (A)、OLED 接 H2，详见 [接线与引脚.md](接线与引脚.md) 第 4 节；新制线束的统一建议色标见该文档 4.9 节（历史线束颜色仅升降传感器有实测记录）。
- 仍无书面记录、需现场核对并补记的项目：除升降三传感器外的线束颜色；12 V/USB-C 5 V 支路分别接往哪些负载及实测电压/电流/线径；舵机链物理插接顺序；升降传感器公共 VCC 取 3.3 V 还是 5 V；原理图无保险丝/限流器件（驱动板输入仅有 D2 SMBJ16CA TVS）。

## 6. 验证状态

- 已在交付目录执行：`Tools/arm_debug` 离线单元测试 105 项全部通过；`export_demo_profile.py --check` 通过（活动动作表与 `profiles.json` 一致）；`check_protocol_sync.py`（含 `--require-front`）通过，已核对固件与 `robo_k1` 上位机的 15 条组合命令、字段布局与默认点位一致。
- 未在本环境执行：MDK-ARM 重新编译、烧录与实机上电/运动测试；硬件行为以源码、头文件与历史验证记录为准，本次整理不替代实机验收。历史验证结论及各自适用的固件/点位条件见 [外部放置验证状态](../0.开发文档/下位机/spec/external_place_demo.md#验证状态) 与 [通信协议](../0.开发文档/下位机/spec/protocol.md)。
