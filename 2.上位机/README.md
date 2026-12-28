# 上位机交付说明

[仓库首页](../README.md) · [赛事佐证材料导航](../赛事佐证材料导航.md) · [实机演示时间轴](../6.演示视频/README.md)

本目录包含 K1Muse 药房机器人上位机的完整交付材料：可在 K1 板端编译运行的上位机源码、脱敏运行配置与模型资源，以及板端设备树、引脚接线和系统配置。配套的设计与规格文档位于 [上位机开发文档](../0.开发文档/上位机/README.md)。

## 目录结构

| 路径 | 内容 |
| --- | --- |
| [源码文件/README.md](源码文件/README.md) | ROS 2 功能包、网页前端源码、运行配置与自训练视觉模型 |
| [板端配置/README.md](板端配置/README.md) | MUSE Pi Pro 板端设备树、引脚接线、udev/systemd 配置、运行配置副本 |
| [上位机设计与规格](../0.开发文档/上位机/README.md) | 设计文档（系统、架构、模块、专题分析）与功能规格（Spec） |

## 源码文件

| 路径 | 内容 |
| --- | --- |
| [源码文件/ros2_ws/src/k1muse_interfaces](源码文件/ros2_ws/src/k1muse_interfaces/README.md) | 消息、Action、服务接口定义 |
| [源码文件/ros2_ws/src/k1muse_manager](源码文件/ros2_ws/src/k1muse_manager/README.md) | 任务编排、元动作、推理许可、语音意图、库存与药单 |
| [源码文件/ros2_ws/src/k1muse_perception](源码文件/ros2_ws/src/k1muse_perception/README.md) | YOLO/ByteTrack、深度融合与 TF、ArUco/CV、OCR |
| [源码文件/ros2_ws/src/k1muse_communication](源码文件/ros2_ws/src/k1muse_communication/README.md) | STM32 串口唯一所有者、ARM/LIFT Action、原始里程计 |
| [源码文件/ros2_ws/src/k1muse_voice](源码文件/ros2_ws/src/k1muse_voice/README.md) | ALSA 采音、KWS、VAD、SenseVoice ASR |
| [源码文件/ros2_ws/src/k1muse_bringup](源码文件/ros2_ws/src/k1muse_bringup/README.md) | 组合启动入口与一次性准备助手 |
| [源码文件/ros2_ws/src/k1muse_web](源码文件/ros2_ws/src/k1muse_web/README.md) | 网页静态服务、web_operator、地图/仓库/目录文件工具 |
| [源码文件/apps/k1muse_web](源码文件/apps/k1muse_web/README.md) | TypeScript + Vite 浏览器前端源码 |
| [源码文件/config/](源码文件/config/README.md) | 脱敏后的运行 YAML、地图与自训练视觉模型；第三方模型不随仓库分发，见 `config/models/*/README.md` |

主要功能：

- **盘点**：整仓/指定药品盘点，ArUco 边界与沿架一维位置去重，逐层数量保存与网页查询。
- **多药取送**：多药清单按每趟最多 3 盒分批，每药一层，支持同架换层与跨架导航，三载位（左/右托盘、手持）按趟分配并逐批交付。
- **平台交付**：LandingPlatform 导航、ArUco 动态对齐、底盘静止三点顶放、退距返航。
- **平台回收补货**：取药台逐盒识别抓取、按药名回架、连续空位选位与正放、满架退回；启用 OCR 时在抓取前通过 `RestockOcrConfirm` 确认或纠正药名（`ocr_confirmed` / `ocr_corrected`，失败回退 YOLO/覆写）。
- **文字核验**：盘点/取药按目标事件异步 OCR 反馈，终端与网页展示。
- **语音交互**：KWS 唤醒 + VAD + SenseVoice；规则、云端、本地 LLM 三种意图后端均支持补货，云端与本地提示词已更新。
- **网页操作台**：仓库建模、库存与药单管理、任务启动/查询/取消、OCR 结果与人工恢复。

详细的模块设计、接口契约、验证条件和边界见 [上位机文档](../0.开发文档/上位机/README.md)；各 ROS 包 README 位于 `源码文件/ros2_ws/src/k1muse_*/README.md`。

## 板端配置

| 路径 | 内容 |
| --- | --- |
| [板端配置/接线与引脚.md](板端配置/接线与引脚.md) | K1 串口/USB/引脚复用、STM32 引脚与电机/传感器接线、电平与标定基准 |
| [板端配置/设备树配置/](板端配置/设备树配置/README.md) | MUSE Pi Pro 当前 DTS/DTB、启动环境文件、历史备份与 UART/PCIe 改动说明 |
| [板端配置/系统配置/](板端配置/系统配置/README.md) | udev 设备别名、IRQ 绑核服务与脚本、蓝牙 SPP 配置、内核 cmdline、启动脚本 |
| [板端配置/运行配置/](板端配置/运行配置/README.md) | 板端运行 YAML 与地图文件说明（脱敏副本） |

[演示仓库的架层、ArUco 编号与药品标签对照](源码文件/config/README.md#演示货架与识别标签) · [部署后核对配置目录](../部署指南.md#部署后核对配置目录)

## 阅读与验收建议

1. 阅读 [上位机文档索引](../0.开发文档/上位机/README.md) 了解系统能力、文档结构与验证状态；
2. 阅读 [源码说明](源码文件/README.md) 与各包 README 核对源码结构与接口；
3. 阅读 [板端配置](板端配置/README.md) 与 [接线与引脚](板端配置/接线与引脚.md) 核对硬件连接和设备树配置；
4. 按 [源码说明](源码文件/README.md) 的启动命令从源码根目录运行；云端意图需自行填写 `config/cloud_api.yaml` 的 API 密钥；OCR/KWS/VAD/ASR/LLM 等第三方模型按 [模型获取说明](源码文件/config/models/README.md) 下载（已加入 `.gitignore`），自训练视觉模型已随源码提供。
