# K1Muse 下位机开发文档

本文档面向竞赛评审与工程评审，说明 K1Muse 药房机器人下位机（STM32G474VCT6）的系统职责、软件架构、控制原理、通信契约与验证边界。文档目录自成体系，不依赖外部记录；源码路径相对固件根目录 `3.下位机/EmbodiedAI_Robot/`，仓库级路径相对 `robo_k1/`。

## 1. 系统简介

下位机运行于 STM32G474VCT6（LQFP100，Cortex-M4F，144 MHz，12 MHz 外部晶振）与 FreeRTOS，负责：

- **底盘**：X 型四轮全向底盘运动学、轮速闭环、编码器里程计与电池电压状态上报；
- **升降**：同步带升降机构的传感器回零、行程闭环、参考边沿在线校准与堵转/超时保护；
- **机械臂**：SO-101 五自由度机械臂与夹爪的 FK/IK、五次多项式轨迹、STS 总线舵机控制、接触式自主夹取（`GRIP`）与公共 Carry 姿态；
- **组合动作**：0x0B～0x19 的整链组合命令（顶抓/顶放、独立存放、平台取物、正抓/正放、`CARRY`），由固件在执行前完成整链预检、执行中逐步推进并在终态回传持物/进度；
- **遥测与交互**：通过 USART2（K1 上位机）与 USART3（HC-05 蓝牙调试端）广播状态与结果帧，SSD1306 OLED 本地显示运行信息。

上位机（K1，ROS 2）负责导航、感知、任务编排与业务状态机；STM32 负责执行器实时控制、限位、到位判据与组合轨迹。两者通过二进制帧协议（`A5 5A ... CRC8`）交互，上位机适配见 `0.开发文档/上位机/spec/communication.md`。

## 2. 文档目录结构

```text
0.开发文档/下位机/
├── README.md                     本文件：总览、文档索引与路径约定
├── design/                       设计文档：系统、架构、任务与模块原理
│   ├── README.md                 设计文档索引与组织约定
│   ├── system.md                 系统说明：硬件环境、任务划分、复位与互锁、持物语义
│   ├── architecture.md           系统架构图：命令、遥测、组合动作执行与分层依赖
│   └── modules/
│       ├── README.md             模块设计索引
│       ├── communication.md      命令解析、来源仲裁、队列与遥测调度
│       ├── chassis.md            全向底盘运动学、轮速控制、里程计与看门狗
│       ├── lift.md               升降坐标、回零/校准状态机、PID、故障与互锁
│       ├── arm.md                SO-101 模型/IK、轨迹、STS 舵机、GRIP 与组合动作
│       └── power_oled.md         电池电压采样/状态机与 OLED 本地显示
├── spec/                         协议、标定与操作契约（含历史验证记录）
│   ├── README.md                 规格与参考文档索引
│   ├── protocol.md               上下位机通信协议（字段、命令、结果、DEMO 状态）
│   ├── arm_carry.md              公共 Carry、复位回零、持物与新增遥测帧约定
│   ├── lift_calibration.md       升降坐标定义、标定边沿值与使用规则
│   ├── arm_debug_workbench.md    PC 调试台命令、标定、路线与故障排查
│   ├── serial_test.md            串口助手发帧与回包判据
│   └── external_place_demo.md    顶放/平台取物/正放三组动作与历史验证状态
└── reference/
    ├── robot_geometry_config.json  底盘/arm_base/升降坐标与安装偏移
    ├── so101_workspace_config.json SO-101 工作空间与接口策略（参考）
    └── STM32G474XB.PDF             STM32G474 数据手册（意法半导体）
```

另有与文档并列的交付资料：

- 固件源码与工具：`3.下位机/EmbodiedAI_Robot/`（说明见其 `README.md`）
- 接线与引脚：`3.下位机/接线与引脚.md`
- 机械几何参考与硬件原理图：`1.机械结构/机械/`、`1.机械结构/硬件/`

## 3. Design 与 Spec 的关系

| 类别 | 回答的问题 | 主要内容 |
| --- | --- | --- |
| Design（`design/`） | 为什么这样分层，任务和模块如何协作，算法与控制取舍是什么 | 硬件/RTOS 划分、任务周期与资源、复位与互锁策略、底盘/升降/机械臂/电源原理、模块与函数职责 |
| Spec（`spec/`） | 协议的字节与语义契约、标定基准、工具操作与验证边界是什么 | 帧格式与命令/结果/状态字段、组合动作路线与持物语义、升降坐标与标定值、PC 调试台和串口测试步骤、历史验证记录 |

协议常量与字段布局的最终依据是固件头文件 `Application/Module/mdl_control_protocol.h`；控制行为以 `Application/Task/` 与 `Application/Module/` 源码为准；文档与源码不一致时先核对源码，并在交付中更新文档。

## 4. 阅读路径

| 阅读目标 | 建议顺序 |
| --- | --- |
| 快速了解下位机整体方案 | [系统说明](design/system.md) → [系统架构图](design/architecture.md) → [接线与引脚](../../3.下位机/接线与引脚.md) |
| 评审通信与遥测 | [通信协议](spec/protocol.md) → [命令与遥测模块](design/modules/communication.md) → [Carry 联调说明](spec/arm_carry.md) |
| 评审底盘与升降 | [底盘模块](design/modules/chassis.md) → [升降模块](design/modules/lift.md) → [升降标定参考](spec/lift_calibration.md) |
| 评审机械臂、抓取与组合动作 | [机械臂模块](design/modules/arm.md) → [通信协议](spec/protocol.md) → [动作与验证](spec/external_place_demo.md) |
| 现场调试与标定 | [PC 调试台使用说明](spec/arm_debug_workbench.md) → [串口助手测试](spec/serial_test.md) → [Carry 联调说明](spec/arm_carry.md) |
| 修改固件前核对契约 | 对应模块设计 → [通信协议](spec/protocol.md) → `3.下位机/EmbodiedAI_Robot/Application/` 源码与配置头文件 |

## 5. 关键模块导读

| 模块 | 设计文档 | 规格/参考 | 主要内容 |
| --- | --- | --- | --- |
| 命令与遥测 | [communication.md](design/modules/communication.md) | [protocol.md](spec/protocol.md) | 双串口解析、物理来源校验、控制仲裁、模块队列、RESULT/STATUS 调度与 UART DMA 恢复 |
| 底盘 | [chassis.md](design/modules/chassis.md) | [protocol.md](spec/protocol.md) | 四轮全向 IK/FK、中点法里程计、轮速 PID、堵转、500 ms 看门狗与平台互锁 |
| 升降 | [lift.md](design/modules/lift.md) | [lift_calibration.md](spec/lift_calibration.md) | 行程坐标、三传感器回零与在线校准、位置 PID、故障/超时、启动寻零门控 |
| 机械臂 | [arm.md](design/modules/arm.md) | [arm_carry.md](spec/arm_carry.md)、[protocol.md](spec/protocol.md) | SO-101 FK/IK、轨迹预检与五次插补、STS 总线、GRIP 接触检测、组合动作状态机与 Carry |
| 电源与 OLED | [power_oled.md](design/modules/power_oled.md) | [protocol.md](spec/protocol.md) | ADC 采样/换算/门限去抖、状态遥测；4 页 OLED 与按键翻页 |
| PC 调试与标定 | [arm_debug_workbench.md](spec/arm_debug_workbench.md)（操作参考） | [serial_test.md](spec/serial_test.md) | 蓝牙/USB-TTL 调试台、路线/点位、动作表导出、串口帧工具与离线测试 |

## 6. 验证状态与边界

- **离线验证**：交付目录内 `Tools/arm_debug` 的 105 项单元测试全部通过；`export_demo_profile.py --check` 通过；`check_protocol_sync.py`（含 `--require-front`）通过，核对固件与 `robo_k1` 上位机的 15 条组合命令与默认点位一致。见 [下位机交付说明](../../3.下位机/README.md#6-验证状态) 与 [调试台离线检查](spec/arm_debug_workbench.md#离线检查)。
- **历史实机记录**：协议扩展、三组顶放/平台取物、正抓/正放的部分实机验证记录分布在对应文段中，均注明了日期、固件与场景；这些结论不外推为所有标定、载荷或异常分支均通过。当前交付未重新烧录或实机复测。
- **已知边界**：正抓/正放仅适用于固件请求窗口（X 425～435 mm、Y ±15 mm、Z 35～45 mm）；GRIP 固定后无法检测物品滑出；电源状态不自动禁止动作；升降上限 0.495 m 为试测值；机械臂夹爪 PID/保护阈值与部分平台点位仍需按实物复核。
- **未在本环境验证**：MDK-ARM 重新构建、STM32 烧录、上电自动回零、互锁与组合动作的实机复测。

## 7. 文档约定

- 源码路径使用行内代码；固件内路径相对 `3.下位机/EmbodiedAI_Robot/`，仓库内跨目录链接使用相对 Markdown 路径。
- 文档不包含个人用户名路径、板端凭据、现场内网地址或私密测试数据；历史验证中的坐标、点动值与串口号示例为工程标定/示例值，保留原始条件与适用边界。
- 修改协议常量、行为或动作表时，同步更新协议/模块文档，并运行 `Tools/check_protocol_sync.py` 与 `Tools/arm_debug` 离线测试；不要只改文档不改实现或反之。
