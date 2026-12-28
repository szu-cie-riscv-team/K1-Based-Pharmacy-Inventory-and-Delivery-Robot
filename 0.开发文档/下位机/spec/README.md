# Spec：协议、标定与操作契约

## 概述

本目录维护下位机对外协议与工程操作契约：通信协议字节/字段/状态、组合动作与 Carry 的持物语义、升降坐标与标定值、PC 调试台与串口助手操作步骤，以及动作扩展和验证记录。设计原理、任务划分与算法取舍见 [设计文档](../design/README.md)；源码实现以 `3.下位机/EmbodiedAI_Robot/` 为准。

## 文档索引

| 文档 | 内容 | 适用场景 |
| --- | --- | --- |
| [上下位机通信协议](protocol.md) | 帧格式、CRC、SRC/TARGET/命令、CHASSIS/LIFT/ARM/POWER 的载荷与结果、DEMO/MOTION/SERVO 帧、活动动作表步数与正抓窗口 | 实现/修改上位机适配、生成串口帧或核对行为 |
| [SO101 公共 Carry 联调说明](arm_carry.md) | 复位回零与 HOME 要求、持物/姿态语义、0x80/0x83/0x84 新增字段、正抓/正放接口与工作窗口 | 联调启动恢复、组合动作与夹持状态 |
| [升降标定参考](lift_calibration.md) | `h/z/z_B` 坐标定义、8 个传感器边沿标定值、使用规则与试测范围 | 修改升降目标、零点或标定边沿 |
| [PC 调试台使用说明](arm_debug_workbench.md) | 连接与安全前提、命令表、步间调参、公共 Carry、路线对照、故障排查与离线检查 | 实机调试、标定机械臂/升降、校验动作表 |
| [串口助手测试](serial_test.md) | USB-TTL/蓝牙接线、读取升降行程、生成/解码 HEX、逐命令回包判据 | 不依赖 K1/ROS 的单帧协议验证 |
| [外部放置与验证状态](external_place_demo.md) | 顶放/平台取物/正放组合命令、点位、正式帧与历史实机验证记录 | 查证命令验证范围与适用条件 |

## 参考文件

| 文件 | 内容 |
| --- | --- |
| [robot_geometry_config.json](../reference/robot_geometry_config.json) | 坐标系定义、`arm_base` 安装偏移、升降行程范围与工作空间配置引用 |
| [so101_workspace_config.json](../reference/so101_workspace_config.json) | SO-101 接口策略、粗略护栏、历史采样工作空间与推荐夹取窗口（参考，不作验收区） |
| [STM32G474XB.PDF](../reference/STM32G474XB.PDF) | STM32G474 数据手册（ST） |
| [接线与引脚](../../../3.下位机/接线与引脚.md) | STM32 引脚、电机/编码器/传感器/舵机/电源/OLED/串口接线与未确认项 |

## 使用与维护约定

- 协议常量以 `Application/Module/mdl_control_protocol.h` 为准；控制行为以 `Application/Task/` 与 `Application/Module/` 源码为准。`protocol.md` 中带日期的章节保留当时扩展与验证背景；活动动作表（`mdl_arm_carry_config.h`）的步数和窗口以文末“当前活动动作表与步数”为准。
- 动作点位唯一配置源为 `3.下位机/EmbodiedAI_Robot/Tools/arm_debug/profiles.json`；`export_demo_profile.py --check` 校验活动表，`--carry` 重新生成；不要在文档或上位机中复制独立动作表。
- 修改协议、动作表或点位后同步更新相应文档，并运行 `Tools/arm_debug` 离线测试与 `Tools/check_protocol_sync.py`；不把 PC 试验配置未经确认直接导出到固件，也不要把历史验证结论外推到未测条件。
- 文档不引入个人路径、凭据或私密现场数据；命令/标定示例中的坐标、动作点位与 COM 口号为工程示例，使用前按当前实物复核。
