# K1Muse 药房机器人系统说明

本页描述 K1Muse 药房机器人的现行架构与业务职责。系统运行于 K1（MUSE Pi Pro）、ROS 2 Humble 与 STM32 组成的平台：上位机完成导航、感知、语音交互、任务编排以及仓库与网页管理，下位机执行底盘、升降台和机械臂控制。系统支持整仓/指定药品盘点、按药名多盒取送、平台交付、取药平台回收补货、药单领取与可选的药盒文字识别；云端与本地 LLM 意图共用同一多药清单，规则模式支持单药。每种药品选择一个库层，支持同架局部换层与跨架导航。网页在操作者电脑的浏览器中渲染仓库三维场景，板端只处理配置与业务状态，不渲染三维画面。节点、进程与数据流见[系统架构图](architecture.md)；本页说明职责、流程、数据与取舍。

## 1. 业务范围与验证状态

| 内容 | 当前边界与验证状态 |
| --- | --- |
| 盘点 | 整仓盘点与指定药名盘点，按仓库配置逐层扫描计数并保存数量。ArUco 边界标记、端点深度对齐、数量保存与网页查询接口已实现；A/1 已连续两次完成三盒盘点、保存、网页接口读取与返航。见[盘点与数量设计](modules/survey_inventory.md)、[盘点规格](../spec/survey.md)与[数量规格](../spec/inventory.md)。 |
| 多药取送 | 一单包含多药清单，每趟 1～3 盒；每种药选择一个层，同架复用局部参考换层、跨架恢复原导航；按趟使用左/右/手槽位，启用平台交付后可多趟完成一单。云端与本地 LLM 意图共用多药清单，规则模式支持单药。已通过单盒与双药单整机取送链路验证。见[多药取送设计](modules/fetch_mission.md)与[取药规格](../spec/fetch.md)。 |
| 平台补货 | Manager 复用取药台正抓、托盘转存、货架正放与航段交接，按四类 YOLO 标签或显式覆写确定药名，并依据网页仓库架层安排正放。每批最多三盒，本批结束后按取药台观察结果决定下一批或返航；同药库位满时完成可放药品上架后，用平台交付固定落点退回剩余药盒。启用 OCR 时，在抓取前确认或纠正药名（结果未返回时进入 `RestockOcrConfirm` 阶段）。见[补货设计](modules/platform_restock.md)与[补货规格](../spec/platform_restock.md)。 |
| 平台交付 | 全部药项正常取药结束后前往当前地图的 LandingPlatform，使用 ArUco 动态对齐升降与底盘，在底盘与升降静止时按手中、右平台、左平台顺序顶放，完成后退距返航。接续取送时保持同一任务与业务占用，不新增节点或任务 Action。已通过实机验证。见[交付设计](modules/platform_delivery.md)与[交付规格](../spec/delivery.md)。 |
| 药单领取 | 操作台录入药单清单，患者通过语音提交药单号与四位手机尾号；规则、云端与本地模式共用同一板端领取分支，云端支持自然语序提取。领取后调用现有取送编排，只保存原清单、任务关联与实际交付数量。见[Manager 业务编排](modules/manager_workflows.md)与[编排规格](../spec/manager_workflows.md)。 |
| 语音交互 | KWS 一次唤醒后接收一句，支持 rules/cloud/local 三种模式。云端与本地 LLM 支持多药取送及补货指令，规则模式支持单药取药、盘点及固定口令；云端与本地 LLM 提示词已同步更新补货规则。药品目录用于规则匹配与模型输出归一化。各后端性能与实测范围按对应模块与规格记录。见[语音与推理资源](modules/voice_inference.md)。 |
| 文字核验（OCR） | 可选能力，默认关闭，启用时依赖 YOLO。盘点与取药按目标事件提交截图，每目标一次、单 worker 顺序处理，结果供终端与网页核验；不改变盘点/取送的执行条件。补货复用同一 worker，但选中目标后会在 `RestockOcrConfirm` 阶段等待文字结果以确认或纠正药名，失败或超时回退到 YOLO 标签或配置覆写。见[文字核验设计](modules/ocr_verification.md)与[OCR 规格](../spec/ocr.md)。 |
| 仓库与网页 | 配置页编辑多架、多层、药名、ArUco 及识别范围；管理页使用已保存的仓库模型发起盘点、取药、补货，并管理药单与查看 OCR 核验；Debug 页提供人工恢复及人工摆回起点后的原点复位。地图与仓库文件可由网页侧助手独立维护，运行操作仍调用原节点接口。见[仓库设计](modules/warehouse.md)、[网页配置设计](modules/web_configuration.md)与[网页规格](../spec/web.md)。 |
| 导航阶段启停 | Nav2 定位组与导航组独立管理；到架、同架局部业务与交付阶段按需暂停导航计算，跨架、去平台与返航前恢复。源码支持官方 isolated 容器与显式多进程，当前现场配置使用显式多进程。见[导航设计](modules/navigation.md)与[生命周期](system/lifecycle.md)。 |
| 控制与故障边界 | 深度 XY 调位、左右共用纠偏、最近 IK 选高和目标重获服务于现行任务；网页人工恢复沿真实 ARM STOP 结束旧动作后恢复待机，不伪造硬件停止，也不回滚成功取药或交付记录。逐项故障覆盖保留在专题分析中，业务完成结论不代表所有异常均已测试。见[任务编排与抓取](modules/task_grasp.md)、[人工恢复规格](../spec/operator_recovery.md)。 |

ArUco 整数 ID 与仓库身份映射为盘点及有码取药提供架层身份、左右边界与观察位锚定。取送可使用 `qr.no_qr: true` 跳过实体标记，仍按仓库几何选层和定位。取药按请求数量计划，库存数量用于展示和实际取药后的结算。见[标记设计](modules/aruco_marker.md)与[数量规格](../spec/inventory.md)。

## 2. 分层与资源所有权

阶段生命周期、CPU 核分配与 IRQ 归属统一维护在[生命周期与资源分配](system/lifecycle.md)。

| 所有者/包 | 负责内容 | 与上下游的边界 |
| --- | --- | --- |
| 浏览器前端 `apps/k1muse_web` | 地图与仓库编辑、Three.js 场景、ArUco 打印、命令下发与状态展示 | 通过既有 WebRequest 与 Topic 访问板端；不生成机械动作，也不直接控制 Nav2。 |
| `k1muse_web` | HTTP 静态服务、Foxglove Bridge、`web_operator`、地图与仓库文件工具 | `web_operator` 在组合模式下拥有最终 `/cmd_vel`；负责准备驱动、SLAM/Nav2、会话与操作槽，但不拥有 Nav2 业务 Goal。 |
| `k1muse_manager` | TaskManager 取药、抓取、交付、补货与语音意图适配；导航 Goal；推理许可 | 业务执行状态在 TaskManager；推理许可是其内部对象，不增加调度节点；意图节点只提交语义请求。 |
| `k1muse_perception` | YOLO、ByteTrack、二维 ArUco、深度与 TF 变换、可选 OCR | 发布观测，不决定底盘动作；tracker 不把预测框作为抓取深度依据。 |
| `k1muse_voice` | ALSA 采音、KWS/VAD/ASR 与意图协作 | 转写结果不是动作命令；模型忙时按阶段暂停输入，不无限缓存语音。 |
| `k1muse_communication` | STM32 唯一串口、ARM/LIFT Action、原始里程计 | 上层不绕过它发送串口；Action 受理、硬件真实终态和实际停稳分别处理。 |
| `k1muse_bringup` | 组合已有入口与参数、一次性取送准备助手 | 不另建常驻业务控制器；助手在空夹与原点前提下调用原 ARM Action 完成准备，交接后退出。 |
| `k1muse_interfaces` | 消息、Action 与 WebRequest 定义 | 接口按真实调用需要维护；旧 `GraspBox` 类型仍保留，不代表存在独立顶抓服务端。 |
| 上游栈与可选 IMU | Nav2、slam_toolbox、RealSense、LD06、`robot_localization` 及 USB IMU 适配 | 使用固定来源与必要本地补丁；未使用的 `k1muse_hardware_io` 未纳入交付，不需要补空包。 |

“唯一所有者”约束针对同一资源：TaskManager 是业务 Nav2 Goal 所有者，`web_operator` 是最终速度发布者，`communication` 是串口所有者。一次性准备与手动调试工具可以调用原 ARM/LIFT Action，但它们不构成第二套常驻任务执行器，运行前须与业务执行分开。

## 3. 运行组织与开销取舍

### 3.1 进程与线程

- TaskManager 是一个独立普通节点。取药、视觉、运动、导航、抓取计划、补货与库存等均为同一节点内的文件或函数，内部调用不引入 DDS 往返。
- `ai_inference` 是固定组合进程，按开关创建 `voice_input`、`voice_command`、`yolo_detector` 及可选 OCR。共享 `SingleThreadedExecutor`，但采音/ASR、意图后端、可选 OCR 及 SDK 仍有各自工作线程，因此不能把整个进程描述为仅有一个线程。
- YOLO 在图像回调中同步推理，ByteTrack 紧接后处理直接执行；tracker 耗时单列，不因当前 EP 使用 CPU0～3 四核配置就自动迁入该核集合。组合 AI 启用 OCR 时，YOLO 使用 CPU1～3、3 线程，OCR worker 固定到 CPU0。OCR 复用 YOLO 送入的同帧原图与 ROI，按 ID 一次登记并顺序处理，默认不创建；对盘点与取药，OCR 不进入原准备、启停或动作门控。补货启用 OCR 时，选中目标后进入 `RestockOcrConfirm` 等待既有 worker 结果（受 `limits.observation_timeout_sec` 约束），超时或不可用则回退到 YOLO 标签或覆写结果。
- CV 扫码、`depth_fusion`、`target_transform` 和相机各有独立入口。Nav2 在源码中支持同一 isolated 容器承载九个顶层节点，定位组与导航组仍独立管理；同架局部业务期间暂停导航组，换架或返航前恢复。默认值和阶段启停已接入源码；动态加载与降载收益仍需按目标验证，当前现场配置使用显式多进程。costmap 等内部节点不另计为这九个顶层节点。
- 模型准备串行推进，已有模型通常常驻；业务阶段关闭入口、等待在途工作结束后再交还许可。当前组合的 TCM 约束由同进程运行库及本地 LLM 适配处理，不把整组模型频繁卸载作为阶段切换手段。

### 3.2 计算与状态边界

TaskManager 的业务占用覆盖导航、升降、搜索、抓取、交付、补货与返航间隙；推理许可只管理模型计算阶段。KWS → 本句 ASR → 意图保持一次语音事务；完整业务执行期间暂停新语音；视觉结束后仍保持暂停，直到业务释放才恢复 KWS。有货架标记时 CV 可与 YOLO 同期运行。语音不保证在每个动作阶段都能插话取消，取消也不等于机械急停。

YOLO 关闭时撤掉 RGB 订阅；CV 按任务启停。当前取送的相机和 `depth_fusion` 在准备助手退出后仍运行，因此不能把“YOLO 已关闭”表述为“视觉链零负载”。深度同步保留有限缓存，用于匹配迟到的同源检测；Manager 只接收小型观测并保留有限元数据，不订阅原图。

网页展示按页面需求订阅，后台保留会话并停止非必要展示，失焦解除遥控。过期会话允许操作者显式连接接管，但不重发机器人任务。三维渲染在浏览器中进行，不代表板端绝对零开销：文件解析、坐标解算和状态转发仍由既有模块承担。

## 4. 主业务与控制链

### 4.1 启动准备

启动原理见[启动设计](modules/startup.md)，函数与参数见[启动规格](../spec/startup.md)。统一入口为 `ros2_ws/src/k1muse_web/launch/robot.launch.py`：显式选择有无语音以及保存模式/`local_llm`/`cloud_llm`，组合 web、相机、深度、TF 与 AI；按条件加入 CV。`robot_no_voice.launch.py` 为兼容包装。

一次性准备的 `startup_prepare` 先等待现有推理准备完成，经 web 原模式入口启动底盘与里程计；随后按当前固件状态处理待机姿态：扩展固件报告 `HOME_REQUIRED` 时经确认执行一次 ARM HOME，否则保持固件默认 ARM 位姿。准备过程清零下位机里程计，加载目标地图导航，并使用保存的“建图起点”恢复定位；保持待机默认姿态，按需闭合空夹，确认手、左平台、右平台全空并检查可受理状态。有效盘点/取送受理后，并行进入 `profile.ready` 与恢复导航。正常空载返航后 HOME 与 parked 完成再待机，交接归[启动规格](../spec/startup.md)。启动会实际复位里程计并可能闭合夹爪，不是只读启动探针；前提是实物位于保存起点与朝向、空载且准备区无阻挡。旧地图的保存起点不强行假定为零。

另有货架放置测试启动分支：通过 `start_at_restock_shelf_loaded` 启动时，准备助手跳过里程计清零、空载确认与取点，保留当前里程计，并使用 Manager 按补货架层左观察位给出的 `restock_test_pose` 设置初始位姿；助手不提交补货任务，测试脚本另行提交请求。

建图坐标、定位和导航交接见[导航设计](modules/navigation.md)与[导航规格](../spec/navigation.md)。控制器按规划路径末端判定到达，NavFn 可按配置为不可达的原目标选择附近替代点；该误差契约的现状见[导航与网页状态分析](reviews/导航与网页状态分析.md)。

### 4.2 取药与交付闭环

取送任务与 [平台交付](modules/platform_delivery.md) 接续交付在同一任务内完成，具体范围见[多药取送设计](modules/fetch_mission.md)。禁用 `delivery` 时仍按原装载模式返航。

1. 语音、网页或调试入口提交同一 `FetchDrug`，携带药名与数量清单，启用平台交付时整单 1～255 盒，关闭时整单最多 3 盒。每种药选择一个层，按合并后的请求数量计划。库存用于展示和逐盒结算。
2. 导航到层观察位，暂停导航计算；按层高和现场升降零位调整，并按配置使用左侧 ArUco 标记辅助定位。
3. 向右搜索并锁定目标，停车后获取同源深度；按 YAML 选择 front/top 抓法进行调位，目标表面点在 `arm_base` 基础上加 `[0.025, 0, 0]` m 一次。移动后重新观测。
4. front 抓法执行原 pick/exit 及非末盒独立存放；top 抓法执行对应固件组合动作。期间关闭不需要的视觉计算。整盒成功后更新当前药与全单数量、槽位药名及当前层库存各一次；同药下一盒保留进度，按本趟在车数量与全单进度分配槽位。
5. 本趟未满载时，当前药达到计划数量，或正常搜索到右端仍无目标时，切换到下一药：同架复用 odom 参考局部返回入口或升降到下一层，跨架恢复原导航；目标与预算重置而载物保留。满载或全部药项正常结束后，若平台交付启用且有载物，则直接前往 LandingPlatform，由标记观测决定升降与相机对码位置；冻结释放点后底盘与升降保持静止，按手中、右平台、左平台的顺序卸货，分别落中、右、左释放点。无载物或平台交付禁用时执行原返航。
6. 平台交付成功卸空后恢复所选 ready，按 YAML 配置向后退让。交付三盒后若还有未完成项，继续原任务的当前药或下一药，否则返航；结果报告取到数、交付数与最终状态。正常完成可接下一单，无需人工 `confirm_empty`。禁用平台交付的装载返航仍沿用人工卸货与确认流程。

失败或取消保留实际或未知持物，不自动进入交付，不在未收臂时返航，不回滚已成功的取药、交付或库存记录。取药与交付全程保持一份 `Active` 和业务占用，交付阶段不新增语音意图或模型调用。平台交付的阶段、标定与待验边界见其设计与规格文档。

### 4.3 平台补货与 OCR 药名确认

平台补货由 Manager 在现有业务框架内实现，不新增节点或独立任务执行器。其设计见[平台回收与补货设计](modules/platform_restock.md)，接口与状态见[补货规格](../spec/platform_restock.md)。

- **受理与准入**：通过 `/k1muse/task/control` 的 WebRequest 提交 `start_restock`。准入要求 Manager 空闲、交付平台与可用架层已标定、正抓配置已标定、YOLO 与 CV 已启用、三处载位为空，并从保存原点完成定位。补货启用时使用独立的 `config/fetch-restock.yaml`。
- **台面取盒**：每批最多三盒，左托盘、右托盘和夹爪各可载一盒。机器人导航至取药平台并完成 ArUco 对齐后，用 YOLO 标签映射（`restock.yolo_drug_map`）或显式单药覆写（`restock.drug_override`）选择台面目标；完成局部对中后执行 front 正抓，并转入左/右托盘或保持手持。每次取盒后观察台面余量。
- **OCR 药名确认**：当 `enable_ocr=true` 时，选中目标并完成横向对中后，Manager 以 `mode=restock` 登记一次 OCR 识别，携带目标 ID、停稳源时间下界 `after_stamp_ns` 与预期药名，关键词来自药品目录。若识别结果尚未返回，则进入 `RestockOcrConfirm` 阶段等待既有 OCR worker 返回结果，等待时间受 `limits.observation_timeout_sec` 约束；若登记时已确定不可用，则直接按回退药名继续正抓。诊断结果为 `matched` 且预期药名已标定时记 `ocr_confirmed`；文字唯一识别到另一种已标定药名时记 `ocr_corrected`，按 OCR 药名修正 YOLO 标签分类；未确认、疑似不符、文字冲突、OCR 不可用或超时时，保留 YOLO 标签映射或配置覆写结果作为回退。该等待不改变导航、动作和语音许可结构。
- **药名与状态输出**：`restock_status` 输出 `drug_source`（`yolo_map`、`override`、`ocr_confirmed` 或 `ocr_corrected`）与 `ocr_confirmation`（含 `enabled`、`diagnosis`、`target_id`、`expected_drug`、`confirmed_drug`、`source`）；网页按 `drug_source` 显示药名来源。`identification_source` 仍表示初始识别方式（标签映射或配置覆写）。
- **上架与结算**：本批结束（已载三盒或台面无更多目标）后，按载位药名依次前往同名架层，使用 ArUco 对齐、局部深度选位和固件正放组合动作上架，并用新深度确认落点。确认上架后按当前放置操作只结算一次，库存加一并记来源 `restock`。同层有剩余药盒时向右继续寻找空位；换层时重新对齐。同药全部配置架层都确认无空位时记 `full`，证据不足时记 `unconfirmed`；先完成可放药品上架，再用平台交付固定落点将剩余药盒退回取药平台并结束本单；夹爪持有待退药盒而托盘仍有可放药品时，先回取药平台仅卸下夹爪药盒，再上架其余可放药品，最后退回剩余药盒。
- **语音补货**：云端与本地 LLM 提示词均已更新，明确要求将取药台上的药放回货架或开始补货时输出 `{"restock":1}`，询问补货状态、否定或仅提及补货时输出 `{"unknown":0}`。本地 LLM 意图语法同时支持 `restock`；意图节点通过现有 `start_restock` 接口提交补货请求并反馈受理或拒绝状态。规则模式仍只负责既有取药、盘点与固定口令，不解析补货意图。

### 4.4 速度、终态与故障

Nav2 的 controller/behavior 输出 `/cmd_vel_nav`，`velocity_smoother` 输出 `/cmd_vel_nav_smoothed`；Manager 局部移动输出 `/k1muse/task/cmd_vel`。`web_operator` 按当前来源与占用转发最终 `/cmd_vel`，再由 `communication` 发送 STM32。该约定针对 web/取送组合；单独导航 launch 默认输出不同，不能并行启动另一个最终速度发布者。

执行器到位由 STM32 判断，上位机保留终态匹配与业务交接；重复执行器到位的复判已清理，新顶抓也不另加一套精度线。未决 Action 回执不视为拒绝，不自动重放；普通 ARM/LIFT Action 取消仍被拒绝，任务取消等待在途动作真实结束。

显式网页人工恢复已接入源码，独立实物验证待执行：Manager 沿 ARM STOP 真实终态结束旧动作，再清理软件状态；上位机恢复按操作者已人工卸空清除载物记录，库存不回滚。硬件超时、未知持物或姿态禁止不能仅通过清除业务状态伪造恢复，系统不另外建设安全或自动恢复框架。见[人工恢复设计](modules/operator_recovery.md)与[恢复规格](../spec/operator_recovery.md)。

仓库建模、三种坐标与配置交付见[仓库设计](modules/warehouse.md)、[仓库规格](../spec/warehouse.md)与[网页规格](../spec/web.md)。

## 5. 数据、坐标与配置

| 数据 | 主要维护与生效方式 |
| --- | --- |
| 地图与标点 | `map_id` 绑定保存地图与同图点位；新空图以首个成功入图的底盘位姿定义原点与初始 X 向，并保存“建图起点”；旧图不重定轴。 |
| 仓库 schema2 | 浏览器编辑，web 文件工具校验/手动同步并原子保存；Manager 启动时加载到内存目标表，运行中不热切换。 |
| 架/层目标 | 货架局部坐标 → 统一布局 → map；A 标记是机器人观察位与朝向，由相机偏置和距离解算锚定，不直接当作货架原点；其他架基于同一变换。补货从同一仓库版本读取架层药名、层高、码位与观察位。 |
| 感知观测 | 保留源图 header、ID 和类别；深度融合节点按时间匹配深度，目标坐标转换节点转换到 `arm_base`。optical 坐标的 Z 前/X 右与底盘 X 前/Y 左不能混用。 |
| 机械与运行配置 | `config/fetch.yaml` 为取送任务配置，`config/fetch-restock.yaml` 在 `restock` 段启用补货；安装模板默认禁用/未标定，不替代现场配置。机械 profile 支持有限 reload；仓库、启动几何与模式字段需要重启生效。 |
| 模型与语音 | 模型、SDK、标签与提示词分别配置；CLI 后端覆盖本次运行并优先于保存模式，不改写持久值，状态报告实际模式与回退。模型路径统一相对上位机源码根目录（`2.上位机/源码文件/`），如视觉 `config/models/vision/med4/k1_320.q.onnx`、OCR `config/models/ocr/...`、KWS `config/models/kws/...`、VAD `config/models/vad/silero/`、ASR `config/models/asr/sensevoice/...`、本地 LLM `config/models/llm/Qwen3-0.6B-Q4_0.gguf`。 |
| 药品知识目录 | 全局规范名与别名由网页编辑；Manager 启动读取一次，并沿原首次准备/重建流程把同一快照交给 voice，规则、本地与云端后端共用。目录不增加问答意图或库存门槛；OCR 关键词同时用于补货药名确认与旁路诊断。真实新增药名的语音链路待验证。见[药品目录设计](modules/drug_catalog.md)与[目录规格](../spec/drug_catalog.md)。 |
| 网页配置独立保存 | 网页已有静态配置由文件助手维护，消费者启动直接读取同一路径；文件编辑不要求语音、Manager 或 Nav2 运行，检查与业务操作仍调用原节点。地图关联文件及库存保留原路径；库存在线由 Manager 维护，离线 web 助手持同一文件锁读改，升级保留现场目录；不新增配置节点、启动复制或热更新。基础解耦已实测，离线库存与文件机械预览已接入源码、待构建部署。见[网页配置设计](modules/web_configuration.md)。 |
| 里程计与 TF | 导航 TF 树与升降平台刚体树分离。camera 与 `arm_base` 相对平台的安装关系由目标坐标转换节点/驱动发布；`base_link` 到 `lift_stage_link` 的动态 TF 尚未实现，Manager 使用层高/升降反馈及独立标定几何完成当前业务。原始模式由 `chassis_odometry` 发布 `/odom` 及 `odom→base_link`；可选 EKF 模式改为原始 `/odom/raw` 并关闭其 TF，由单个 `ekf_node` 融合 USB IMU 角速度后发布 `/odom` 和 TF，默认关闭，融合精度与性能未标记通过。 |

当前 TF 分为导航树与升降平台上的刚体树；不能把数学上的完整 TF 树描述为已发布，也不能重复应用安装 X 偏置。

## 6. 项目特点与优化方向

已采用的工程特点包括：用小状态机连接现有 Action 而非通用工作流；模块化保留为节点内函数；推理阶段许可与单业务占用分离；tracker 原地接入且只发布真实观测；低频、有限元数据的诊断支持实机迭代；仓库建模放在浏览器，板端只消费小配置。这些属于项目集成与适配，Nav2、ByteTrack 等成熟算法不作为项目原创。

系统层面的性能与优化方向由专题分析维护，包括 [Manager 关键路径与抓取分析](reviews/控制与抓取分析.md)、[感知与延迟分析](reviews/感知与延迟分析.md)与[系统架构审查与优化方向](reviews/系统架构审查与优化方向.md)；补货与网页业务见[补货设计](modules/platform_restock.md)与[仓库设计](modules/warehouse.md)。这些记录中的待验证项不进入当前架构。

现有模块规格维护已实现的接口与行为契约，操作方法按实际代码和现场配置维护；独立缺口按所属专题分析保留。CV、仓库、网页及业务消费者统一使用 ArUco 整数 ID 映射，已用于完成的盘点与交付流程。新增节点、线程、协议或改变调度结构仍须有具体调用方、瓶颈与收益依据；平台交付与补货保持为同节点内的业务阶段，不增加通用任务抽象。

## 7. 源码与配置检索入口

| 主题 | 仓库相对位置与关键入口 |
| --- | --- |
| 总启动与准备 | `ros2_ws/src/k1muse_web/launch/robot.launch.py`；`ros2_ws/src/k1muse_bringup/k1muse_bringup/startup_prepare.py` |
| 任务与运动 | `ros2_ws/src/k1muse_manager/src/task_manager_{node,fetch,batch,navigation,vision,motion,delivery,restock,restock_pick,restock_config,ocr}.cpp`；`ros2_ws/src/k1muse_manager/include/k1muse_manager/task_manager_node_impl.hpp` |
| 抓取与 IK | `ros2_ws/src/k1muse_manager/src/front_grasp_plan.cpp`、`top_grasp_plan.cpp`、`grasp_lift_ik.cpp`；`ros2_ws/src/k1muse_manager/vendor/so101-ik` |
| 推理与意图 | `ros2_ws/src/k1muse_manager/src/ai_inference_main.cpp`、`inference_control.cpp`、`voice_command_node.cpp`、`voice_{intent,cloud,local}.cpp`；`config/cloud_prompt.yaml`、`config/local_prompt.yaml`；`ros2_ws/src/k1muse_voice/` 中的采音与 KWS 代码 |
| 感知与 TF | `ros2_ws/src/k1muse_perception/src/` 中的 YOLO、ByteTrack、CV、`depth_fusion`、`depth_restock`、`target_transform`、`ocr_node` 等实现；配套配置位于 `config/` |
| 网页与仓库 | `apps/k1muse_web/src/`；`ros2_ws/src/k1muse_web/src/web_operator.cpp`；`ros2_ws/src/k1muse_web/scripts/{map_store,warehouse_store,drug_catalog_store}.py`；`ros2_ws/src/k1muse_manager/src/warehouse_config.cpp` |
| 底层与导航 | `ros2_ws/src/k1muse_communication/` 中的 `protocol.cpp`、`stm32_communication_node.cpp`、`chassis_odometry.cpp`；`ros2_ws/src/k1muse_bringup/launch/` 与配置；`third_party/patches/` |
| 运行配置与模型 | `config/` 下的任务、感知、语音、提示词、地图与模型；模型目录为 `config/models/` |

## 8. 验证状态与边界

- **实机验证完成范围**：盘点的 A/1 三盒盘点、保存、网页接口读取与返航；单趟 1～3 盒的单盒与双药单整机链路；平台交付的实机流程；无语音取药闭环、云端 API 与规则语音模式下的取药和盘点链路；文字核验在取送单盒任务中的旁路文字核验。云端 API 与规则模式的结果不外推为所有模式、场景均完成整机验收。
- **补货验证范围**：平台补货的台面正抓、左托盘转存、货架前沿标定与单帧深度选位已实现；台面正抓及左托盘转存已通过实车验证。四类标签映射与观察位静态加载通过，四层正放、跨批循环与满架退回按补货规格中的验收项执行。补货 OCR 药名确认已接入源码，其验证边界按补货与 OCR 规格执行；回退行为为保留 YOLO 标签或配置覆写。
- **语音验证范围**：云端与本地 LLM 均已支持取药、盘点与补货意图，云端/本地 LLM 提示词与本地 LLM 意图语法已更新；规则模式支持单药取药、盘点与固定口令。本地 LLM 多药取送与补货的真实语音整机验收范围按语音规格执行。
- **部分验证项**：网页配置独立保存的基础解耦已实测，板端配置文件切换与读回通过，运行增量待验证；网页人工恢复源码已接入，独立实物验证待执行；Nav2 isolated 容器在板端存在加载失败记录，现场使用显式多进程，阶段暂停/恢复与降载收益按导航规格验证；可选 EKF 默认关闭，融合精度与性能未标记通过；本地 LLM 的时延与核分配差距按生命周期与语音规格记录。
- **边界说明**：控制与故障覆盖按专题分析逐项记录，业务完成不代表全部异常分支已测试；`base_link` 到 `lift_stage_link` 的动态 TF 尚未实现，当前任务目标由标定几何和升降反馈计算；配置路径与源码路径均相对上位机源码根目录（`2.上位机/源码文件/`），文档不包含现场凭据或板端绝对路径。
