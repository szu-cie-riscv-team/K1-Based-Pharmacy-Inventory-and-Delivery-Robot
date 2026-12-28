# 模块设计索引

本目录说明各模块或功能在系统中的作用、主要数据与控制流程、关键算法、资源开销、扩展边界及验证状态。模块设计面向“为什么这样实现、模块之间如何协作”；具体函数、接口、参数与状态机由[规格文档](../../spec/README.md)维护。

当前模块设计覆盖系统启动、导航、任务编排、盘点、取送、交付、补货、抓取、感知、OCR、语音、药品目录、仓库网页、配置保存、人工恢复与底层通信。文字核验的盘点/取药旁路文字核验、补货 OCR 药名确认、云端/本地 LLM 补货意图等当前能力均纳入对应模块或规格说明。

## 1. 模块索引

| 模块 | 设计文档 | 对应规格 | 主要内容 | 适用场景 |
| --- | --- | --- | --- | --- |
| 盘点/取送统一启动与一次性准备 | [startup.md](startup.md) | [startup.md](../../spec/startup.md) | 统一入口组合、一次性准备顺序、READY 交接与失败保留现场；含货架放置测试启动分支。 | 修改演示入口、准备流程或 READY 判据 |
| 建图、定位与统一导航 | [navigation.md](navigation.md) | [navigation.md](../../spec/navigation.md) | 可控新图原点、地图与点位绑定、定位上下文、Goal 与速度交接、全向规划及 Nav2 阶段启停。 | 修改地图、定位、导航控制或运行模式 |
| 多药取送（单趟 1～3 盒） | [fetch_mission.md](fetch_mission.md) | [fetch.md](../../spec/fetch.md) | 多药清单、每药一层、同架局部换层与跨架导航、逐趟槽位分配、逐药扣数与分趟交付。 | 修改取药流程或整理取送链路说明 |
| 平台交付平台定位与交付 | [platform_delivery.md](platform_delivery.md) | [delivery.md](../../spec/delivery.md) | LandingPlatform 导航、ArUco 动态升降与底盘对齐、静止三点顶放、任务接续、结算与返航。 | 实现自动交付或评估新增开销 |
| 平台回收与补货 | [platform_restock.md](platform_restock.md) | [platform_restock.md](../../spec/platform_restock.md) | 三盒一批循环回收、台面识别与余量观察、托盘转存、货架选位与正放、满架退回、OCR 药名确认。 | 标定与验收补货，或调整货架放置逻辑 |
| 任务编排与抓取 | [task_grasp.md](task_grasp.md) | [grasp.md](../../spec/grasp.md) | 业务阶段与 `Active` 所有权、深度 XY 调位、最近 IK 选高、front/top 抓法、单执行器与异常收尾。 | 修改取药、抓取或动作流程 |
| Manager 业务编排 | [manager_workflows.md](manager_workflows.md) | [manager_workflows.md](../../spec/manager_workflows.md) | Manager 文件职责拆分、共享对齐元动作、药单领取与交付结算、补货接入及元动作调用原则。 | 调整 Manager 职责、药单或新业务接入 |
| 盘点与数量管理 | [survey_inventory.md](survey_inventory.md) | [survey.md](../../spec/survey.md)、[inventory.md](../../spec/inventory.md) | 整仓/单药盘点、ArUco 空间边界、移动扫描一维位置计数、数量保存、网页读写与取药扣减。 | 修改盘点任务、计数或库存逻辑 |
| ArUco 货架边界标记 | [aruco_marker.md](aruco_marker.md) | [aruco.md](../../spec/aruco.md) | 字典与整数 ID、角点稳定匹配、深度对齐、货架/平台身份映射、打印与码面朝向实验。 | 评估标记识别、边界或观察位对齐 |
| 感知与目标跟踪 | [perception.md](perception.md) | [detection_tracking.md](../../spec/detection_tracking.md)、[depth_tf.md](../../spec/depth_tf.md) | YOLO/ByteTrack、同源深度配对、optical 到 arm_base 的 TF、ArUco 与 K1 RVV 优化。 | 评估算法、目标稳定性、深度与延迟 |
| 文字核验药盒文字核验 | [ocr_verification.md](ocr_verification.md) | [ocr.md](../../spec/ocr.md) | 新 ID/锁定事件触发旁路、每目标一次截图、单 worker 顺序处理、关键词早退与终端/网页反馈；补货药名确认与回退。 | 接入文字识别、调整 OCR 启停或补货确认 |
| 语音与推理资源 | [voice_inference.md](voice_inference.md) | [voice_input.md](../../spec/voice_input.md)、[voice_intent.md](../../spec/voice_intent.md)、[inference_runtime.md](../../spec/inference_runtime.md) | ALSA 采音、KWS/VAD/ASR、rules/cloud/local 意图、多药与补货指令、同进程许可与资源交接。 | 修改语音能力、意图后端或资源安排 |
| 药品知识目录与网页配置 | [drug_catalog.md](drug_catalog.md) | [drug_catalog.md](../../spec/drug_catalog.md) | 网页规范名/别名编辑、现场保存、Manager 统一快照、模型归一化与校验、OCR 关键词。 | 修改目录编辑或药名生效方式 |
| 网页配置独立保存与启动加载 | [web_configuration.md](web_configuration.md) | [web.md](../../spec/web.md) | 静态配置由文件助手维护、文件读写与运行 RPC 分离、消费者启动直接读取、离线库存与文件预览。 | 解除网页配置对运行节点的依赖 |
| 网页人工恢复 | [operator_recovery.md](operator_recovery.md) | [operator_recovery.md](../../spec/operator_recovery.md) | 两个恢复按钮复用现有通信、任务与资源所有者；ARM STOP 真实停止、旧任务退休、推理待机恢复与原点复位。源码已接入，独立实物验证待执行。 | 修改调试恢复流程或排查故障后恢复 |
| 底层通信与里程计 | [communication.md](communication.md) | [communication.md](../../spec/communication.md) | 唯一串口、STM32 真实终态、ARM/LIFT Action 与 RESULT 关联、原始 odometry/TF 及断连适配。 | 修改硬件接口、协议适配或里程计行为 |
| 仓库数据与网页管理 | [warehouse.md](warehouse.md) | [warehouse.md](../../spec/warehouse.md)、[web.md](../../spec/web.md) | schema2 仓库模型、主机建模、坐标锚定、手动同步与加载边界、配置/管理/Debug 页面及操作槽。 | 修改仓库数据、坐标或网页交互 |

可选 IMU/EKF 与构建打包没有独立模块设计，其契约分别见[IMU 与 EKF 规格](../../spec/imu_ekf.md)与[构建与打包规格](../../spec/build_tooling.md)。

## 2. 编写约定

- 每篇模块设计按“目标/边界 → 原理与流程 → 算法和取舍 → 状态与证据”组织，必要时用一张小图说明关系；开头给出当前结论与适用范围。
- 实现文件、关键函数清单和接口契约归对应规格，模块设计不复制其全文；模块划分以现有节点与职责为边界，不因文档拆分引入新节点、接口或抽象层。
- 开源选型记录来源、版本、采用部分、适配方式与代价；已测收益与预期收益分开表述。功能变化更新当前正文，重要替代原因链接到[决策记录](../decisions/README.md)，测试依据与已知差距链接到[专题分析](../reviews/README.md)。
- 可选能力写明启用条件与回退行为；候选方案不写成已采用架构，验证状态在专门小节中性表述。
- 链接仅指向本交付目录中已存在的设计或规格文档；源码路径使用行内代码，配置路径相对上位机源码根目录（`2.上位机/源码文件/`）。

## 3. 验证状态说明

各模块当前能力、实现状态与验证边界以其模块设计和对应规格的“验证状态与边界”小节为准；本索引仅给出能力范围与适用场景。源码已接入、主机验证通过、实机验证通过和待验证等状态按实际测试条件区分，单场景验证结论不外推为所有模式、所有异常分支均通过。
