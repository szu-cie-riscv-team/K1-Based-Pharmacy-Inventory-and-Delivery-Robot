# K1Muse 上位机开发文档

本文档面向竞赛评审与工程评审，说明 K1Muse 药房机器人上位机系统的总体设计、模块职责、关键实现契约与验证边界。文档目录自成体系，不依赖外部文档或现场记录；文中源码路径与配置路径均相对上位机源码根目录（`2.上位机/源码文件/`）。

## 1. 系统简介

K1Muse 运行于进迭时空 K1（MUSE Pi Pro）、ROS 2 Humble 与 STM32 构成的机器人平台。上位机负责导航、感知、语音交互、任务编排以及仓库与网页管理；STM32 负责底盘、升降台和机械臂的底层控制。仓库三维场景由操作者电脑上的浏览器渲染，板端负责配置管理、业务编排与状态维护，不在板端渲染三维画面。

当前实现的主要能力如下。

- **盘点**：支持整仓盘点与指定药名盘点，按仓库配置逐架逐层扫描计数；使用 ArUco 标记提供货架、层与左右边界身份及观察位锚定；逐层保存数量并支持网页查询与人工改数。
- **多药取送**：单次任务接收多药清单，单趟 1～3 盒；每种药品选择一个库层，支持同架局部换层与跨架导航；按趟分配左、右、手三个载位，启用平台交付时按趟卸载并继续未完成项。云端与本地 LLM 意图共用同一多药清单，规则模式支持单药。
- **平台交付**：全部药项正常取药结束后前往 LandingPlatform，通过 ArUco 动态对齐升降与底盘；底盘与升降静止时按手中、右平台、左平台顺序顶放，完成卸载并按配置退距后返航，全程复用同一业务任务与资源许可。
- **平台回收补货**：从取药平台逐盒识别并取回药盒，每批最多三盒，左托盘、右托盘和夹爪各可载一盒；按药名放回同名货架库位，支持沿架向右续放、换层对齐、满架退回与按台面余量决定下一批或返航。启用 OCR 时，在抓取前用文字识别确认或纠正药名（结果未返回时在 `RestockOcrConfirm` 阶段等待），未确认、冲突、不可用或超时时回退到 YOLO 标签或配置覆写结果。
- **文字核验**：盘点与取药过程中按新目标 ID 或锁定事件异步提交截图，每目标识别一次，结果在终端与网页反馈；OCR 不作为盘点/取送的执行条件。补货复用同一 OCR worker，但药名确认会作为抓取前的一个受观察超时约束的阶段。
- **语音交互**：KWS 一次唤醒后接收一句语音，支持规则（rules）、云端（cloud）和本地（local）三种意图后端；云端与本地 LLM 支持多药取送和补货指令，规则模式支持单药取药、盘点及固定口令。本地与云端 LLM 提示词已同步更新补货规则。
- **网页仓库管理**：配置页维护多个货架、层、药名、ArUco 标记与识别范围；管理页基于已保存的仓库模型发起盘点、取药、补货，管理药单并查看 OCR 核验；Debug 页提供人工恢复与原点复位入口。
- **导航阶段启停**：Nav2 的定位组与导航组独立管理，导航段结束后暂停导航计算，下一导航段或返航前恢复。源码支持官方 isolated 容器与显式多进程两种运行方式；当前现场配置采用显式多进程。
- **可选能力**：支持 USB IMU 与 `robot_localization` EKF 融合（默认关闭）、可选 OCR（默认关闭，依赖 YOLO 启用）以及网页配置的独立保存与启动加载。

## 2. 文档目录结构

```text
上位机/
├── README.md                     本文件：总览、阅读指南与路径约定
├── design/                       设计文档：系统结构、模块原理、算法与取舍
│   ├── README.md                 设计文档索引与组织约定
│   ├── system.md                 系统说明：范围、职责、流程、数据与边界
│   ├── architecture.md           系统架构图：进程、设备、业务流与配置/ TF
│   ├── system/
│   │   └── lifecycle.md          阶段启停、核分配、IRQ 归属与资源交接
│   ├── modules/                  模块设计（17 篇）
│   ├── decisions/
│   │   └── README.md             重要设计决策的记录范围与格式
│   └── reviews/                  专题分析、验证与优化记录（15 篇）
└── spec/                         功能规格：实现契约、接口与验证边界（23 篇）
    └── README.md                 规格索引
```

## 3. Design 与 Spec 的关系

| 类别 | 回答的问题 | 主要内容 |
| --- | --- | --- |
| Design（`design/`） | 为什么这样设计，系统由哪些部分组成，如何取舍 | 系统与模块的目标和范围、分层与资源所有权、节点/进程结构、算法原理、阶段生命周期、方案代价与验证证据 |
| Spec（`spec/`） | 具体实现契约是什么，边界在哪里 | 功能与边界、实现结构与关键函数、消息/Action/服务接口、状态机、配置与坐标、超时与取消、失败语义、验证状态与已知差距 |

设计文档描述当前已采用的架构与实现原则，候选方案和未决探索放在专题分析或决策文档中，不混入现行架构图。规格文档给出可核对的接口与行为契约，是修改代码和评审实现一致性的直接依据。阅读时建议先读设计文档理解结构与取舍，再读对应规格核对接口与边界；源码与现场配置是实现的最终事实来源。

## 4. 阅读路径

| 阅读目标 | 建议顺序 |
| --- | --- |
| 快速了解整机方案 | [系统说明](design/system.md) → [系统架构图](design/architecture.md) → [生命周期与资源分配](design/system/lifecycle.md) |
| 评审取送与交付业务 | [多药取送](design/modules/fetch_mission.md)、[平台交付](design/modules/platform_delivery.md)、[任务编排与抓取](design/modules/task_grasp.md)，再读对应取药、交付与抓取规格 |
| 评审盘点与库存 | [盘点与数量](design/modules/survey_inventory.md)、[ArUco 标记](design/modules/aruco_marker.md)，再读盘点与数量规格 |
| 评审补货与 OCR | [平台回收与补货](design/modules/platform_restock.md)、[演示文字核验](design/modules/ocr_verification.md)，再读补货与 OCR 规格 |
| 评审架构与资源 | [系统架构图](design/architecture.md) → [生命周期与资源分配](design/system/lifecycle.md) → [系统架构审查与优化方向](design/reviews/系统架构审查与优化方向.md) |
| 评审感知、语音与网页 | [感知与跟踪](design/modules/perception.md)、[语音与推理资源](design/modules/voice_inference.md)、[仓库数据与网页管理](design/modules/warehouse.md) |
| 修改或实现具体功能 | 对应模块设计 → [规格索引](spec/README.md) → 规格正文 → 源码 |

## 5. 关键模块导读

| 模块 | 设计文档 | 规格文档 | 主要内容 |
| --- | --- | --- | --- |
| 统一启动与一次性准备 | [startup.md](design/modules/startup.md) | [startup.md](spec/startup.md) | 统一启动入口、节点组合、准备助手顺序、READY 交接、失败保留现场；含货架放置测试启动分支。 |
| 建图、定位与导航 | [navigation.md](design/modules/navigation.md) | [navigation.md](spec/navigation.md) | 可控新图原点、地图与点位绑定、定位上下文、Goal 与速度所有权、重定位、全向规划及 Nav2 阶段启停。 |
| 多药取送 | [fetch_mission.md](design/modules/fetch_mission.md) | [fetch.md](spec/fetch.md) | 单趟 1～3 盒的多药清单、每药一层、同架换层与跨架导航、逐趟槽位分配、逐药扣数与多轮交付。 |
| 平台交付 | [platform_delivery.md](design/modules/platform_delivery.md) | [delivery.md](spec/delivery.md) | LandingPlatform 导航、ArUco 动态升降与底盘对齐、静止三点顶放、交付结算与返航。 |
| 平台回收补货 | [platform_restock.md](design/modules/platform_restock.md) | [platform_restock.md](spec/platform_restock.md) | 三盒一批循环、台面识别与余量观察、托盘转存、货架选位与正放、满架退回及 OCR 药名确认。 |
| 任务编排与抓取 | [task_grasp.md](design/modules/task_grasp.md) | [grasp.md](spec/grasp.md) | 业务阶段与 `Active` 所有权、深度 XY 调位、最近 IK 选高、front/top 抓法、单执行器与异常收尾。 |
| Manager 业务编排 | [manager_workflows.md](design/modules/manager_workflows.md) | [manager_workflows.md](spec/manager_workflows.md) | Manager 文件职责拆分、共享对齐元动作、药单领取与交付结算、补货接入及元动作调用原则。 |
| 盘点与数量（盘点） | [survey_inventory.md](design/modules/survey_inventory.md) | [survey.md](spec/survey.md)、[inventory.md](spec/inventory.md) | 整仓/单药盘点、ArUco 空间边界、移动扫描一维位置计数、数量快照、网页读写与取药扣减。 |
| ArUco 边界标记 | [aruco_marker.md](design/modules/aruco_marker.md) | [aruco.md](spec/aruco.md) | 字典与整数 ID、角点与深度、货架/平台身份映射、打印配置与码面姿态实测条件。 |
| 感知与跟踪 | [perception.md](design/modules/perception.md) | [detection_tracking.md](spec/detection_tracking.md)、[depth_tf.md](spec/depth_tf.md) | YOLO/ByteTrack、同源深度配对、optical 到 arm_base 的 TF、ArUco 与 K1 RVV 优化。 |
| 文字核验 | [ocr_verification.md](design/modules/ocr_verification.md) | [ocr.md](spec/ocr.md) | 事件触发旁路、每目标一次截图、单 worker 顺序处理、关键词早退、终端与网页反馈；补货药名确认与回退。 |
| 语音与推理资源 | [voice_inference.md](design/modules/voice_inference.md) | [voice_input.md](spec/voice_input.md)、[voice_intent.md](spec/voice_intent.md)、[inference_runtime.md](spec/inference_runtime.md) | ALSA 采音、KWS/VAD/ASR、rules/cloud/local 意图、多药与补货指令、同进程许可与阶段停算。 |
| 药品知识目录 | [drug_catalog.md](design/modules/drug_catalog.md) | [drug_catalog.md](spec/drug_catalog.md) | 规范药名与别名的网页编辑、统一快照、模型输出归一化与校验、OCR 关键词。 |
| 仓库数据与网页管理 | [warehouse.md](design/modules/warehouse.md) | [warehouse.md](spec/warehouse.md)、[web.md](spec/web.md) | schema2 仓库模型、坐标锚定、手动同步与加载边界、配置/管理/Debug 页面与单操作槽。 |
| 网页配置独立保存 | [web_configuration.md](design/modules/web_configuration.md) | [web.md](spec/web.md) | 静态配置由文件助手维护、消费者启动直接读取、离线库存与文件机械预览。 |
| 人工恢复 | [operator_recovery.md](design/modules/operator_recovery.md) | [operator_recovery.md](spec/operator_recovery.md) | 网页两个恢复按钮、ARM STOP 真实停止、旧任务退休、推理待机恢复与原点复位。 |
| 底层通信与里程计 | [communication.md](design/modules/communication.md) | [communication.md](spec/communication.md) | 唯一串口、STM32 真实终态、ARM/LIFT Action 与 RESULT 关联、原始 odometry/TF 及重连适配。 |
| 可选 IMU 与 EKF | — | [imu_ekf.md](spec/imu_ekf.md) | USB IMU 原始帧、偏置与方差、速度选轴、`robot_localization` EKF 与唯一 odom/TF 发布者。 |
| 构建与打包 | — | [build_tooling.md](spec/build_tooling.md) | 目标同步、交叉构建、缓存与预算、依赖边界、ZIP 与 manifest。 |

## 6. 配置与路径约定

文档中的配置路径统一相对上位机源码根目录书写，不使用板端绝对路径。主要运行配置位于 `2.上位机/源码文件/config/` 目录（板端系统配置见 `2.上位机/板端配置/`）：

- 任务与人机配置：`config/fetch.yaml`（普通取送）、`config/fetch-restock.yaml`（启用补货）、`config/survey.yaml`、`config/web.yaml`、`config/camera_front.yaml`。
- 感知与 OCR：`config/yolo.yaml`、`config/ocr.yaml`、`config/depth.yaml`、`config/target_transform.yaml`、`config/cv.yaml`、`config/drug_catalog.yaml`。
- 语音与意图：`config/voice_input.yaml`、`config/voice_command.yaml`、`config/voice_intent.yaml`、`config/cloud_api.yaml`、`config/cloud_prompt.yaml`、`config/local_llm.yaml`、`config/local_prompt.yaml`。
- 地图与仓库：`config/maps/` 下保存地图、点位与仓库布局文件。

模型文件同样采用相对上位机源码根目录的路径：视觉模型 `config/models/vision/med4/k1_320.q.onnx`、OCR 模型 `config/models/ocr/...`、KWS 模型 `config/models/kws/...`、VAD 模型 `config/models/vad/silero/`、ASR 模型 `config/models/asr/sensevoice/...`、本地意图模型 `config/models/llm/Qwen3-0.6B-Q4_0.gguf`。其中仅 `vision/med4` 自训练模型随源码提供；其余模型来自官方模型库，按 `config/models/<目录>/README.md` 下载并已加入 `.gitignore`。

`config/cloud_api.yaml` 的 `api_key` 默认留空，需在部署时填写或通过网页“意图识别模式”配置保存；`config/voice_intent.yaml` 默认启动模式为 `rules`，可切换为 `cloud` 或 `local`。`config/fetch-restock.yaml` 在 `restock` 段启用补货；补货启用 OCR 核验时需同时启用 `enable_ocr` 并提供 `config/ocr.yaml`。

源码路径在文档中以行内代码给出，均相对上位机源码根目录（`2.上位机/源码文件/`），例如 `ros2_ws/src/k1muse_manager/`、`ros2_ws/src/k1muse_perception/`、`ros2_ws/src/k1muse_voice/`、`ros2_ws/src/k1muse_web/`、`ros2_ws/src/k1muse_bringup/`、`ros2_ws/src/k1muse_communication/`、`ros2_ws/src/k1muse_interfaces/`与 `apps/k1muse_web/`。本次交付的源码目录收录 7 个自研 ROS 2 包与前端源码；文档中提及的 Nav2、SLAM、RealSense、LD06、IMU 等上游依赖源码属于外部依赖，不随本目录重复收录。

## 7. 能力与验证状态

- **已完成实机验证**：盘点的 A/1 连续两次三盒盘点、数量保存、网页接口读取及返航；多药取送（单趟 1～3 盒）的整单链路；平台交付的实机流程；无语音取药闭环、云端 API 与规则语音模式下的取药和盘点链路；文字核验在取送单盒任务中的旁路文字核验。上述范围不代表所有模式、所有场景与全部异常分支均已完成整机验收。
- **决赛演示**　[视频 02:42–06:10](../../6.演示视频/README.md#实机演示) 另展示 A 架第二层三盒盘点、跨架取药与窗口交付、双托盘回收两盒及同层补货返航。该场景与上文 A/1 历史记录分开核对，数量见 [方案书](../K1Muse_决赛方案书_V1.3.pdf) 第 32 页和 [技术文档](../K1Muse_决赛技术文档_V1.3.pdf) 第 82–83 页。
- **补货与 OCR 确认**：补货台面正抓及左托盘转存已通过实车验证；货架前沿标定、单帧深度选位、四类标签映射与观察位静态加载已实现，四层正放、跨批循环、满架退回等按平台补货规格的验收项执行。补货 OCR 药名确认已接入源码，状态输出 `drug_source` 与 `ocr_confirmation`，未确认、冲突、不可用或超时均回退到 YOLO 标签或配置覆写，验证范围按补货与 OCR 规格执行。本地与云端 LLM 补货意图及提示词更新已接入源码，实际语音整机覆盖按语音规格执行。
- **部分验证与待验证**：网页配置独立保存已完成基础解耦，板端配置文件切换与读回通过，运行增量待验证；网页人工恢复源码已接入，独立实物验证待执行；Nav2 isolated 容器在板端存在加载失败记录，现场使用显式多进程，暂停/恢复与降载收益按导航规格验证；可选 EKF 默认关闭，融合精度与性能未标记通过；本地 LLM 的时延与核分配差距按生命周期、语音与推理规格记录。
- **控制与故障边界**：深度 XY 调位、左右共用纠偏、最近 IK 选高和目标重获服务于现行任务；逐项故障覆盖见专题分析文档，业务完成结论不外推为所有异常均已测试。`base_link` 到 `lift_stage_link` 的动态 TF 尚未实现，任务目标由已标定几何与升降反馈计算。

## 8. 文档约定

- 标题层级清晰，正文开头说明概述与范围，之后按目标、原理、流程、取舍与边界组织。
- 验证状态以独立小节或表格中性表述，区分“设计候选”“源码已接入”“主机验证通过”“实机验证通过”“待验证/已知差距”。
- 系统架构图使用实线表示当前源码的数据或控制关系，虚线表示可选、按需或一次性关系；图中阶段为概念步骤，不要求与代码中的枚举一一同名。
- 源码路径使用行内代码，配置路径相对上位机源码根目录（`2.上位机/源码文件/`）；文档不包含现场凭据、个人数据或板端绝对路径。
- 链接仅指向本交付目录内已存在的设计或规格文档。

## 9. 常用缩写

| 缩写 | 含义 |
| --- | --- |
| KWS | 关键词唤醒（Keyword Spotting） |
| VAD | 语音活动检测（Voice Activity Detection） |
| ASR | 语音识别（Automatic Speech Recognition） |
| LLM | 大语言模型（Large Language Model） |
| OCR | 光学字符识别（Optical Character Recognition） |
| TF | 坐标变换（Transform）及其发布树 |
| DDS | 数据分发服务（Data Distribution Service） |
| EP | 推理执行提供者（Execution Provider） |
| TCM | 紧耦合内存（Tightly Coupled Memory） |
| RVV | RISC-V 向量扩展（RISC-V Vector） |
| IK | 逆运动学（Inverse Kinematics） |
| TCP | 工具中心点（Tool Center Point） |
| IMU | 惯性测量单元（Inertial Measurement Unit） |
| EKF | 扩展卡尔曼滤波（Extended Kalman Filter） |
| PTY | 伪终端（Pseudo Terminal） |
| Nav2 | ROS 2 Navigation2 导航栈 |


## 10. 配套代码与板端材料

| 路径 | 内容 |
| --- | --- |
| `../../2.上位机/README.md` | 上位机交付总览与阅读顺序 |
| `../../2.上位机/源码文件/` | ROS 2 功能包、网页前端源码、运行配置与模型文件 |
| `../../2.上位机/板端配置/` | 设备树、引脚接线、udev/systemd 系统配置与运行配置副本 |
