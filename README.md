# K1Muse 药房盘点与取送机器人

K1Muse 是一台面向药房场景的自主移动机器人：上位机运行于进迭时空 K1（MUSE Pi Pro，Bianbu 2.3.5 / Linux 6.6.63 / ROS 2 Humble），通过串口与 STM32G474VCT6 下位机通信，控制四轮全向底盘、同步带升降台和 SO-101 五自由度机械臂与夹爪；感知使用 RealSense D435i 相机、LD06 激光雷达与可选 USB IMU；交互入口包括网页操作台、语音（KWS + VAD + SenseVoice ASR + 规则/云端/本地 LLM 意图）与网页仓库管理。

主要功能：整仓/指定药品盘点、多药取送（每趟最多 3 盒，支持多轮）、平台交付、平台回收补货、OCR 文字核验、网页配置与管理、人工恢复与原点复位。详细能力与边界见 [上位机开发文档](0.开发文档/上位机/README.md) 与 [下位机开发文档](0.开发文档/下位机/README.md)。

## 目录导航

| 目录 | 内容 | 入口 |
| --- | --- | --- |
| [部署指南](部署指南.md) | 从零复刻的完整分步操作：物料与接线、下位机固件、板端脚本、WSL 交叉编译、运行验收、标定与 YOLO 重训 | [部署指南](部署指南.md) |
| `0.开发文档/` | 系统设计（Design）与实现契约（Spec）：上位机 17 篇模块设计 + 23 篇 Spec + 15 篇专题分析；下位机 5 篇模块设计 + 协议/标定/调试台规范 | [上位机](0.开发文档/上位机/README.md) · [下位机](0.开发文档/下位机/README.md) |
| `1.机械结构/` | 机械几何参数汇总与原始资料、三块自研板原理图/PCB/Gerber、部件实物照片 | [README](1.机械结构/README.md) |
| `2.上位机/` | K1 板端软件：7 个 ROS 2 包源码、TypeScript + Vite 网页前端、脱敏运行配置与地图、4 类药盒视觉模型；板端设备树、udev/systemd、运行配置等系统资料 | [README](2.上位机/README.md) |
| `3.下位机/` | STM32G474 固件源码（MDK-ARM AC6 + FreeRTOS）、PC 调试台与离线测试、接线与引脚文档 | [README](3.下位机/README.md) |
| `4.开发工具/` | 板端依赖/系统配置/sysroot 导出、WSL 交叉编译与 `k1 build`、缺失第三方 ROS 包 `extra_ros2/`；YOLO 检测模型训练与 XSlim INT8 量化工具 | [README](4.开发工具/README.md) |
| `5.测试数据/` | 性能实测与优化对比表：附录 B 基线表、20 轮复测、OCR/ASR+LLM 明细、YOLO Fast 对比与全链路收益表 | [README](5.测试数据/README.md) |
| `6.演示视频/` | 演示视频目录 | — |
| `LICENSE` | 仓库根许可证（MIT）；子目录另有许可证/第三方声明的从其规定 | [LICENSE](LICENSE) |

## 快速阅读路径

| 目标 | 建议顺序 |
| --- | --- |
| 评审整机方案 | [上位机系统说明](0.开发文档/上位机/design/system.md) → [上位机架构图](0.开发文档/上位机/design/architecture.md) → [下位机系统说明](0.开发文档/下位机/design/system.md) → [下位机架构图](0.开发文档/下位机/design/architecture.md) |
| 评审业务与实现契约 | [上位机文档导读](0.开发文档/上位机/README.md) → [Spec 索引](0.开发文档/上位机/spec/README.md)；下位机见 [协议](0.开发文档/下位机/spec/protocol.md) 与 [模块文档](0.开发文档/下位机/design/modules/README.md) |
| 上位机二次开发 | [上位机源码说明](2.上位机/源码文件/README.md) → 对应 Spec → 包内 README（`2.上位机/源码文件/ros2_ws/src/k1muse_*/README.md`） |
| 固件二次开发与调试 | [固件工程说明](3.下位机/EmbodiedAI_Robot/README.md) → [机械臂/升降设计](0.开发文档/下位机/design/modules/arm.md) → [PC 调试台使用说明](0.开发文档/下位机/spec/arm_debug_workbench.md) |
| 硬件与接线 | [机械结构说明](1.机械结构/README.md) → [下位机接线与引脚](3.下位机/接线与引脚.md) → [上位机板端接线与引脚](2.上位机/板端配置/接线与引脚.md) |
| 从零复刻与部署 | [部署指南](部署指南.md) → [交叉编译工具说明](4.开发工具/交叉编译/README.md) → [验证与已知限制](4.开发工具/交叉编译/docs/验证与已知限制.md) |

## 从零复刻路线

完整的分步命令、脚本参数、常见问题与验收清单见 [部署指南](部署指南.md)；下面是要点速览。

1. **机械与电子**：按 `1.机械结构/硬件/` 的三份原理图/PCB/Gerber 打样三块板并焊接；按两份《接线与引脚.md》完成板间、传感器、舵机与电源接线；机械本体几何、坐标系与安装位见 [机械几何参数汇总](1.机械结构/机械/机器人几何参数汇总.md)。机械 BOM、CAD 与实测尺寸的缺口见 [1.机械结构/README.md](1.机械结构/README.md)。
2. **下位机固件**：用 Keil MDK-ARM（Arm Compiler 6）打开 `3.下位机/EmbodiedAI_Robot/MDK-ARM/EmbodiedAI_Robot.uvprojx`，外设配置以 `EmbodiedAI_Robot.ioc` 为准；编译后经 SWD 烧录。烧录、复位前必须确认空夹、回程与升降路径净空、急停可用——固件在 BOR/PIN/SFT 复位下会自动 ARM HOME 并向 LIFT 寻零，具体判据见 [固件 README](3.下位机/EmbodiedAI_Robot/README.md) 第 1 节。
3. **K1 板端系统与依赖**：在 MUSE Pi Pro（Bianbu 2.3.5 / 6.6.63 / ROS 2 Humble）上准备本仓库，依次执行 `4.开发工具/交叉编译/board/01_install_board_deps.sh`（apt 依赖、ORT/EP/AI SDK/sherpa/librealsense/robot_localization/llama.cpp、前端、官方模型）、`02_configure_board.sh`（DTB、udev、systemd、蓝牙 SPP、运行配置与 `start_robot.sh`）、`03_export_sysroot.sh`（导出交叉编译 sysroot）。各脚本支持 `--check`/`--dry-run`，首次执行前请阅读 [交叉编译 README](4.开发工具/交叉编译/README.md) 与其中的已知限制。
4. **WSL 交叉编译**：在 Ubuntu 22.04 WSL 中执行 `4.开发工具/交叉编译/wsl/setup_cross_env.sh --sysroot-tar <导出归档>` 准备工具链、sysroot 与 `k1 build`；运行 `~/k1-cross/bin/build_k1.sh`（等价 `k1 build`）同步源码与 `extra_ros2` 缺失第三方包，产出 `k1_install.zip`；将 ZIP 拷到板端解压到 `$HOME`（得到 `~/k1_install`），或解压到暂存目录后把其中的 `k1_install/` 替换安装前缀。也可用 `board/build_on_board.sh` 在板端原生编译。
5. **运行**：板端运行 `~/start_robot.sh`（由 `02_configure_board.sh` 按实际路径生成；默认启用 OCR 与 `start_at_origin_empty:=true`，也可用 `--fetch-config` 指定 `fetch.yaml`/`fetch-restock.yaml`）。启动前机器人必须位于地图建图起点、保持保存的初始朝向、空夹爪且左右载物台为空。网页操作台默认端口 8080，Foxglove WebSocket 默认 8765。
6. **配置与模型**：运行配置位于 `2.上位机/源码文件/config/`（`fetch.yaml`、`fetch-restock.yaml`、`survey.yaml`、`yolo.yaml`、`ocr.yaml`、`voice_*.yaml`、`web.yaml`、`maps/` 等）。自训练 4 类药盒模型随仓库提供（`config/models/vision/med4/`）；OCR/KWS/VAD/ASR/LLM 模型按 `config/models/<目录>/README.md` 下载。云端意图需在 `config/cloud_api.yaml` 填写 `api_key`（默认留空）。`4.开发工具/交叉编译/board/01_install_board_deps.sh` 会按固定清单与 SHA-256 自动下载并校验这些模型。
7. **标定与验收**：建图/定位、ArUco 标记、抓取工作空间、升降标定与动作表分别见 [上位机 Spec](0.开发文档/上位机/spec/README.md) 与 [下位机 Spec](0.开发文档/下位机/spec/README.md)。检测模型重训与量化见 [YOLO 模型训练工具](4.开发工具/YOLO模型训练/README.md)。

## 验证状态与使用注意

- **实机运行**：上位机的盘点、多药取送、平台交付、规则/云端语音取药与盘点、OCR 旁路核验，以及补货的台面正抓与左托盘转存已在实机验证；具体范围与例外见 [上位机文档 §7](0.开发文档/上位机/README.md)，补货四层正放、跨批循环与满架退回等按 [补货规格](0.开发文档/上位机/spec/platform_restock.md) 执行。下位机历史实机验证见 [外部放置三组](0.开发文档/下位机/spec/external_place_demo.md)。
- **离线检查**：下位机 `Tools/arm_debug` 105 项单元测试、`export_demo_profile.py --check`、`check_protocol_sync.py`（含 `--require-front`，核对固件与上位机 15 条组合命令与默认点位）已通过；文档相对链接与脱敏扫描通过。上位机交叉编译脚本通过 `bash -n`/Python 语法检查，`prepare_sysroot.py` 通过合成归档测试，完整流程尚未在干净板端与 WSL 环境跑通。
- **待实机执行**：MDK-ARM 重新编译与烧录、上电自动回零与运动测试；`01/02/03`、`setup_cross_env.sh`、`k1 build` 的完整执行。首次运行建议放在可回滚的环境。
- **使用注意**：`k1muse_manager/vendor/so101-ik/` 未随仓库提供，仅 `test_grasp_plan` 使用，缺失时自动跳过，不影响运行；YOLO 训练数据不随仓库提供，随仓的 4 类检测模型可直接部署，重训需自备数据；板端导航使用 apt 版 Nav2/slam_toolbox；在新板端首次安装前核对 ORT 与板端已有版本的差异（见 [交叉编译 README](4.开发工具/交叉编译/README.md) 第 6 节）。

## 脱敏与安全说明

- 仓库不含个人用户名路径、内网地址、API key 或现场测试数据；`cloud_api.yaml` 中的 `api_key` 已清空。
- 板端设备树、udev、systemd 与启动脚本来自实机配置的脱敏副本；`02_configure_board.sh` 修改前自动备份并支持 `--restore`。
- 固件上电/复位回零与互锁具有安全影响，调试与烧录前请阅读 [固件安全约束](3.下位机/EmbodiedAI_Robot/README.md#1-上电与复位安全约束)；PC 调试台的取消、超时与退出不会自动发送 STOP。

## 许可证与第三方

- 仓库根采用 MIT 许可证，见 [LICENSE](LICENSE)。
- `4.开发工具/YOLO模型训练/` 采用 AGPL-3.0（见该目录 `LICENSE` 与 `THIRD_PARTY.md`）。
- `4.开发工具/交叉编译/extra_ros2/`、固件 `Drivers/`/`Middlewares/` 等保留上游许可证与声明；第三方依赖与模型来源见各目录的 `LICENSE`、`NOTICE`、`THIRD_PARTY.md` 或 `README.md`。
