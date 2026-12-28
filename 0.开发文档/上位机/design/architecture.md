# 系统架构图与业务流

本页用架构图描述当前节点、接口与业务流程。系统职责、数据与配置说明见[系统说明](system.md)，阶段启停与核分配见[生命周期与资源分配](system/lifecycle.md)。图中实线表示当前源码的数据或控制关系，虚线配合标签表示可选、按需或一次性关系。

云端与本地源码使用同一多药清单，例如 `{"fetch":[["酒精",2],["感冒灵颗粒",1]]}`。启用平台交付时整单最多 255 盒、每趟最多三盒，关闭时整单最多三盒，规则模式支持单药，所有客户端使用同一个 `items` Goal，详见[多药取送设计](modules/fetch_mission.md)。

导航源码支持官方 isolated 容器和显式多进程两种方式；恢复时定位组与导航组并行 RESUME，并最终复用原 TF 条件，组内顺序与暂停顺序不变。当前现场配置使用显式多进程，并按阶段暂停/恢复导航组；容器插件加载问题见[导航与网页状态分析](reviews/导航与网页状态分析.md)，运行模式见[导航设计](modules/navigation.md)。盘点与数量、取送任务、平台交付及平台补货均在同一个 Manager 内执行，没有独立库存、交付或补货运行节点。文字核验的盘点/取药文字核验为独立旁路；补货在抓取前使用同一 OCR worker 进行药名确认。

## 1. 进程、设备与主机分工

```mermaid
flowchart LR
  subgraph PC["操作者电脑浏览器"]
    UI["网页 / 地图 / 仓库 Three.js"]
  end
  CLOUD["可选云端 API"]
  subgraph K1["K1 / ROS 2 Humble"]
    HTTP["静态 HTTP 进程"]
    BR["foxglove_bridge 进程"]
    WEB["web_operator 进程"]
    M["task_manager_node 进程<br/>盘点 / 取送 / 平台交付 / 补货 + InferenceControl"]
    subgraph AI["ai_inference 进程 / 共享 ROS executor"]
      VI["voice_input：采音 / KWS / VAD / ASR"]
      VC["voice_command：规则 / 云端 / libllama"]
      YO["yolo_detector + 内置 ByteTrack"]
      OCR["可选 ocr_node + worker"]
    end
    CAM["RealSense 相机进程"]
    DEP["depth_fusion 进程"]
    TF["target_transform 进程"]
    CV["可选 cv_perception 进程<br/>RGB 二维 ArUco 标记"]
    NAV["Nav2 组 / 定位与导航"]
    SLAM["建图时 slam_toolbox 进程<br/>与导航模式互斥"]
    LD["LD06 驱动进程"]
    COM["stm32_communication 进程"]
    OD["chassis_odometry 进程"]
  end
  MCU["STM32：底盘 / 升降 / ARM"]
  HTTP -->|静态资源| UI
  UI <-->|WebSocket| BR
  BR <-->|WebRequest / 状态 / 遥控| WEB
  WEB <-->|业务 / 数量短请求 / 控制交接| M
  VI -->|转写和许可交接| VC
  VC -->|FetchDrug / SurveyWarehouse / NavigateToTask / start_restock| M
  VC -.->|cloud 模式 HTTP| CLOUD
  M <-->|原模型阶段许可与启停 / OCR 除外| AI
  CAM --> YO
  YO -.->|同帧原图与 ROI / 可选| OCR
  M -.->|目标 ID 与预期药名 / 旁路事件及补货确认| OCR
  OCR -.->|文字结果：盘点/取送诊断，补货药名确认| M
  CAM --> DEP
  YO -->|2D 观测| DEP
  YO -->|实测 2D 跟踪| M
  DEP --> TF -->|arm_base 抓取目标 / 安装 TF| M
  CAM -.-> CV
  CV -.->|货架边界 / 平台 ID 及中心| M
  M -->|按阶段选 YOLO 或 marker 深度 / 标记请求| DEP
  DEP -->|独立标记 3D 点 / optical| M
  M -->|唯一业务 Nav2 Goal| NAV
  WEB -->|按 Manager 阶段请求 PAUSE/RESUME 导航组| NAV
  NAV -->|速度经 web 所有者| WEB
  M -->|局部速度经 web 所有者| WEB
  WEB -->|最终 cmd_vel| COM
  M -->|ARM / LIFT Action 及三种外放组合| COM
  COM <-->|唯一串口| MCU
  COM -->|STATUS| OD
  OD -->|原始 odom / TF| NAV
  LD -->|scan| NAV
  OD --> SLAM
  LD --> SLAM
```

`enable_voice=false` 时不创建 `voice_input`/`voice_command`。统一演示入口固定启用 YOLO，`enable_ocr` 默认 `false`，可选透传 `ocr_params`；启用 OCR 需同时启用 YOLO。盘点与取药中，OCR 是否启用、是否完成或是否读对均不作为业务执行条件；补货启用 OCR 时，选中目标后登记识别，结果未返回时在 `RestockOcrConfirm` 阶段等待确认或超时回退，不改变导航、动作和语音许可结构。CV 的包含条件为“取药需要实体码 OR 盘点启用 OR `delivery.enabled`（平台交付与补货平台）”，只启动一份，实际检测按阶段启停。平台交付查码/对齐只开启 ArUco 与 marker 深度，卸货时原视觉/语音链停算，已登记的截图 OCR 旁路可自然完成；补货药名确认则在抓取前等待 OCR 结果。阶段资源与核分配见[生命周期与资源分配](system/lifecycle.md)。图中未展开可选 USB IMU/EKF 的进程，里程计替代关系见第 6 节；SDK/DDS 内部线程不等于图中的节点或进程。

不可恢复采音故障的隔离分支已接入源码：错误仅停止 capture 线程，完整在途 ASR 正常收尾，原服务以 ACK 暂停或拒绝恢复；Manager 获知后停用语音并保留 YOLO/手动任务许可，不退出整个 AI 进程。节点与进程关系不变；该增量尚未完成编译或运行验证，契约见[语音输入规格](../spec/voice_input.md)。

## 2. 命令、速度与真实硬件完成

```mermaid
flowchart LR
  CLIENT["网页 / task_debug / voice_command"] -->|FetchDrug / SurveyWarehouse / NavigateToTask / start_restock| M["TaskManager<br/>单业务占用 / holding / 调试 / 补货"]
  M <-->|上下文 / business / motion / wait_stopped| W["web_operator<br/>最终速度所有者"]
  M -->|NavigateToPose / cancel| BT["bt_navigator"]
  BT --> CTRL["controller / behavior"]
  CTRL --> RAW["/cmd_vel_nav"]
  RAW --> SM["velocity_smoother"]
  SM -->|/cmd_vel_nav_smoothed| W
  M -->|/k1muse/task/cmd_vel| W
  TELE["浏览器遥控<br/>仅允许的手动模式"] -->|Bridge / WebTeleop| W
  W -->|唯一最终 /cmd_vel| C["stm32_communication"]
  M -->|ArmCommand / LiftCommand<br/>外放 0x10 / 0x11 / 0x12| C
  M -->|人工恢复 /k1muse/arm/stop Trigger| C
  WAKE["真实 KWS 命中 / 原 acquire 附 wake_detected"] -.-> PERMIT["InferenceControl 先回复 speech 许可"]
  PERMIT --> AUDIO["VAD / ASR 继续"]
  PERMIT -.->|Manager 进程内回调 / 异步| M
  C <-->|命令 SEQ / RESULT / STATUS| MCU["STM32"]
  C -->|真实 Action 结果 + ARM/LIFT 状态| M
  PREP["一次性 startup_prepare"] -.->|按需空夹闭合 / 必要时确认 HOME| C
```

准备助手在保存起点与空载前提下清零里程计，经 web 原模式入口恢复导航定位；扩展固件报告 `HOME_REQUIRED` 时先执行一次经确认的 ARM HOME，否则保持默认 ARM 位姿，随后按需闭合空夹，完成 `confirm_empty` 与 READY 交接后退出。货架放置测试启动分支保留当前里程计，并以补货架层左观察位设置初始位姿，不重置里程计或提交补货任务。最终速度路径针对 web/取送组合，不能并行启动直接发布 `/cmd_vel` 的独立导航入口。

ACK、超时或取消不等于硬件已停；普通 ARM/LIFT 取消仍等待真实结果。网页人工恢复沿 Manager → ARM STOP Trigger 等待真实停止，再恢复任务与推理待机，不清零 odom，也不回滚库存；该增量源码已接入，独立实物验证待执行，见[人工恢复规格](../spec/operator_recovery.md)。

取送接续平台交付仍是同一个 `FetchDrug`，不在取药与交付之间释放业务、重跑准备或清零里程计。独立调试的 task/control `start_delivery` 复用同一内部交付流程；接收短请求不等于卸货完成。正常结果同时报告全单及每药 `requested`/`planned`/`fetched`/`delivered`；三个槽位附药名，外放成功才增加该药交付数。

平台补货由 `start_restock` 短请求受理，复用同一 TaskManager、ARM/LIFT Action、速度门和串口，不占用额外操作槽。补货启用 OCR 时，Manager 在 `RestockOcrConfirm` 阶段通过既有 OCR 控制入口登记一次目标识别并等待结果，等待受 `limits.observation_timeout_sec` 约束，不新增 Action、线程或调度节点。

唤醒夹爪提示已接入源码，尚未完成编译与实机验证：Manager 在已准备、空载待机时（默认位姿亦可）使用原 GRIPPER 位置命令小幅张开再闭合，保持原唯一 ARM/串口路径。语音不等待该动作；已受理业务仅在硬件执行前等待自身提示收尾。启动只按需闭合空夹；任务受理后 ready 与导航恢复并行；正常空载返航 HOME 与 parked 并行后进入待机；模拟 ASR 不触发提示。图中 WAKE/PERMIT/AUDIO 是现有节点中的事件与阶段，没有新增运行节点，详见[推理规格](../spec/inference_runtime.md)。

## 3. 检测、跟踪、深度与配对

```mermaid
flowchart LR
  RGB["RGB8 + 源 header"] --> Y["YOLO 预处理 / 推理 / 后处理"]
  Y --> TRACK["同回调 ByteTrack<br/>默认开启"]
  TRACK --> D2["业务 Detection2DArray<br/>仅当帧实测支持的确认轨迹"]
  DEPTH["对齐深度 + CameraInfo"] --> SYNC["深度融合节点有限时间同步缓存"]
  D2 --> SYNC
  SYNC --> FUSE["depth_fusion<br/>YOLO 中央 ROI 中位数 / marker 中心均值"]
  FUSE --> D3["Detection3DArray / optical"]
  D3 --> XFORM["目标坐标转换节点源时间 TF 转换"]
  XFORM --> ARM["arm_targets / arm_base"]
  D2 --> PAIR["Manager 停车后配对<br/>源 stamp + ID + 类别"]
  ARM --> PAIR
  PAIR --> ALIGN["深度 XY 位移 / 停车复测"]
  ALIGN --> PLAN["完整计划 IK / 必要时升降重观测"]
  RGB -.-> QR["按需 ArUco CV<br/>货架边界 / 平台 ID 与中心"]
  QR -.-> PAIR
  QR -.-> QREQ["Manager 标记深度请求<br/>取药端点 / 盘点双侧 / 平台中心"]
  QREQ --> FUSE
  FUSE --> QPOINT["独立 QR 点 / optical"]
  QPOINT --> QALIGN["Manager 横向位移 / 停车复看"]
  QPOINT --> DALIGN["Manager 平台点转 arm_base<br/>升降及 XY 测量移动 / 新观测"]
  DALIGN --> FREEZE["冻结至多三个释放 TCP<br/>关闭视觉后依次外放"]
  D2 --> COUNT["Manager 盘点<br/>沿架投影 / 位置去重"]
  QALIGN -.->|入口参考平面和双侧空间边界| COUNT
  COUNT --> LAYER["停稳后逐层结算 / 数量快照"]
```

YOLO 入口使用 KeepLast(1) 避免应用层图像积压；深度融合节点缓存用于匹配迟到的同源检测，不能据此把所有队列都改为 1。取药最多保留 16 条相关 2D 元数据和一份最新 3D；预测框、旧 ID 点和停车前观测不用于抓取。独立标记点供取药/盘点端点横向校准和平台交付平台中心对齐，不进入药盒配对，不做 PnP。盘点仅保留当前层计数/源时刻元数据和短 odom 缓存，不消费逐盒 3D；数量在停稳边界写入。平台交付用已有刚体 TF 把同源标记点转换到 `arm_base`，测量一次、移动完成再复看；三组释放点只冻结一次，卸第二/三盒不重复按原图源龄拒绝。

补货台面选盒沿用 YOLO 与深度的同源配对，并按台面范围筛选目标；货架放置使用局部深度选位与放置后的深度确认。补货 OCR 确认复用同一 OCR worker：选中目标后按 Tracker ID 与源时间下界登记一次识别，等待文字结果或超时回退。

## 4. 取送任务与平台交付

```mermaid
stateDiagram-v2
  [*] --> Prepare: 合并清单，每药选一层及计划，每趟不超过 3 盒
  Prepare --> ToShelf: 业务占用；ready 与导航恢复均完成
  ToShelf --> Settle: Nav2 真实成功
  Settle --> Lift: next=Lift
  Lift --> Settle: 搜索高度完成
  Settle --> Scan: next=Scan
  Scan --> Scan: 需要货架码时左标记定位/停车复看
  Scan --> Detect: 起点定位完成
  Detect --> Align: 锁定候选并停稳
  Align --> Align: 深度调位/升降后新观测
  Align --> Grasp: 冻结 TCP 及本盒目的地
  Grasp --> Carry: front 成功后退回 carry
  Carry --> Place: front 非末盒独立放左或右
  Place --> ItemDone: 存放整链成功并结算
  Carry --> ItemDone: front 末盒手持并结算
  Grasp --> ItemDone: top 组合成功并结算
  ItemDone --> DeliveryGate: 本趟已满三盒
  ItemDone --> Detect: 未满载且当前药未达计划，复原高度原进度续搜
  ItemDone --> Collected: 未满载且当前药已达计划
  Detect --> EndObserve: 不足时右端深度定位
  EndObserve --> Align: 末端仍有候选
  EndObserve --> Collected: 无候选，保留实际装载布局
  Collected --> Withdraw: 配置了货架退让
  Collected --> NextTarget: 无需货架退让
  Withdraw --> NextTarget: 局部退让完成
  state NextTarget <<choice>>
  NextTarget --> TargetEntry: 同架下一药，复用 odom 货架参考
  TargetEntry --> Lift: 原局部控制回下一层入口
  NextTarget --> ToShelf: 跨架下一药，恢复导航
  NextTarget --> DeliveryGate: 全部药项正常结束
  state DeliveryGate <<choice>>
  DeliveryGate --> Deliver: 正常结束且有药且 delivery 启用
  DeliveryGate --> Return: delivery 禁用或未取到药
  Deliver --> Prepare: 卸完三盒且有未完成项，退离后继续原任务
  Deliver --> Return: 本趟交付卸完且无后续目标，ready 并按配置后退
  Return --> Finish: 真实返航完成
  Finish --> [*]: 正常空载 HOME 及 parked 完成；报告数量与载物
```

图是概念步骤，不要求新增同名 `Phase` 枚举或通用执行器。`grasp.mode=front` 时复用 pick/exit 及非末盒独立 `PLACE_LEFT`/`PLACE_RIGHT`；`top` 时复用固件组合动作。所有盒共用整单所有权，每药只扫一个选中层；按在车数量及全单进度分配左、右、手，趟内换药不重置。逐药/全单计数和当前层扣数一次，正常不足继续下一药；启用交付后每满三盒先送至窗口，清单结束时交付余盒。换药清旧锁、观测、边界和预算，同架局部回入口/换层，跨架恢复原导航。`EndObserve` 复用端点短函数，不启动盘点计数。失败或取消仍按原未决/姿态收尾，不沿正常箭头强制交付或返航。接口和验收范围见[取药规格](../spec/fetch.md)与[交付规格](../spec/delivery.md)。

### 4.1 平台交付内部交付链

```mermaid
flowchart TD
  D["已有实际载物 / 保持整单业务占用"] --> NAV["导航到 LandingPlatform"]
  NAV --> PARK["暂停导航组 / 升至固定观察高度"]
  PARK --> FIND["停稳 / 开 ArUco 及 marker 深度找码"]
  FIND --> ALIGN["停稳测量 / 按需升降及 XY 移动 / 新观测"]
  ALIGN --> FIX["冻结 hand/right/left 释放 TCP / 关闭视觉"]
  FIX --> NEXT{"还有已装载来源？"}
  NEXT -->|有，按手中→右→左| CMD["单条外放组合 / XYZ 及实测升降行程<br/>0x10 / 0x12 / 0x11"]
  CMD --> RESULT["真实成功 RESULT / 按槽位药名结算交付数 / 清来源"]
  RESULT --> IDLE["等待原新鲜空闲反馈交接"]
  IDLE --> NEXT
  NEXT -->|无| READY["恢复所选抓法 ready"]
  READY --> BACK["冻结当时车身后退目标 / 按 YAML 退距退出"]
  BACK --> MORE{"本趟卸完三盒且仍有未完成项？"}
  MORE -->|是| CONTINUE["保持业务占用 / Prepare 继续取药"]
  MORE -->|否| RET["恢复导航 / 返回原 return_point"]
  RET --> END["完整 FetchDrug 结束 / 释放业务许可"]
```

整次查码/对齐共用既有总预算；三条外放之间不移动底盘或升降，不重新识码。库存只在取送取离时扣减，外放不再次扣数；先跳过空来源，再按固定顺序执行。上述箭头表示正常路径，任一阶段失败或取消沿原收尾，保留已交付数与剩余实际/未知载物，不自动重发动作。最终场地参数和已确认的正常流程见[控制与抓取分析](reviews/控制与抓取分析.md)，不在架构图复制标定坐标。

### 4.2 平台补货与 OCR 药名确认

平台补货在同一个 Manager 内完成，复用取送的正抓、托盘存放与平台交付的平台对齐、顶放和退距；不新增节点、线程、Action 或通用任务抽象。

1. **受理与准入**：通过 `/k1muse/task/control` 的 WebRequest 提交 `start_restock`。准入要求 Manager 空闲，交付平台与可用补货架层已标定，正抓、相机和机械配置已标定，YOLO 与 CV 已启用，夹爪与左右托盘为空，并从保存原点完成定位。补货配置来自 `config/fetch-restock.yaml` 的 `restock` 段。
2. **台面取盒**：导航到取药平台，使用平台 ArUco 对齐升降与底盘，开启 YOLO 与深度观察台面。按 `restock.yolo_drug_map` 的标签映射或 `restock.drug_override` 的显式覆写选择台面范围内的有效目标；完成横向对中后执行正抓，前两盒转入左/右托盘，第三盒保持手持。每次取盒后观察台面余量。
3. **OCR 药名确认**：启用 OCR 时，选中目标后以 `mode=restock` 登记识别，携带目标 ID、停稳源时间下界 `after_stamp_ns`、预期药名与药品目录关键词。若结果尚未返回，Manager 进入 `RestockOcrConfirm` 等待既有 OCR worker 结果，等待受 `limits.observation_timeout_sec` 约束；若登记时已确定不可用，则直接按回退药名继续正抓。命中所标定预期药名记 `ocr_confirmed`；唯一识别到另一种已标定药名记 `ocr_corrected`，按 OCR 药名修正 YOLO 分类；未确认、疑似不符、文字冲突、OCR 不可用或超时则回退到 YOLO 标签映射或配置覆写。`restock_status` 输出 `drug_source` 与 `ocr_confirmation`，网页显示药名来源。
4. **货架放置**：本批满载三盒或台面观察无更多目标后，按载位药名依次前往同名架层。以架层左侧 ArUco 对齐，按局部深度在前排可放带内选择空位，使用固件正放组合动作上架，并在退回观察位后用新深度确认落点。确认上架后按当前放置操作只结算一次，库存加一并记来源 `restock`；同层还有药盒时向右续放，换层时重新对齐。
5. **满架与返航**：同药全部配置架层均确认无可用空位时标记 `full`，证据不足或覆盖不全时标记 `unconfirmed`。完成可放药品的上架后，使用平台交付的固定落点退回剩余药盒并结束本单；若夹爪持有待退药盒且托盘仍有可放药品，先回取药平台仅卸下夹爪药盒，再上架剩余可放药品，最后退回其余待退药盒。常规补货在每批结束后观察台面余量，决定返回平台进入下一批或直接返航；返航后报告取到、上架、退回数量与未上架药名。

失败或取消保留已确认的放置、库存结算与实际或未知载位，沿原失败出口收尾；未决 ARM/LIFT 动作由原回执完成，不自动重发动作。具体接口、状态字段与验收项见[补货规格](../spec/platform_restock.md)与[OCR 规格](../spec/ocr.md)。

## 5. 仓库与配置生效

```mermaid
flowchart LR
  EDIT["仓库配置 / 货架层药名标记编辑"] --> MODEL["布局与 A 观察点锚定<br/>Three.js 预览"]
  MODEL -->|手动同步| STORE["web_operator + warehouse_store.py"]
  MAP["地图 map_id / 同图标点"] --> STORE
  STORE -->|校验 revision / 原子保存| JSON["仓库 schema2 JSON"]
  JSON -->|Manager 重启读取| TABLE["内存取药目标表<br/>架/层/观察位/抓法"]
  JSON -->|同次加载 / 不依赖抓法| SCAN["内存扫描层表<br/>架/层/双侧观察位"]
  GEOM["fetch 几何和机械 profile"] --> TABLE
  GEOM -. 按需文件预览 / 无需 Manager .-> MODEL
  TABLE -->|按药名解析 / 受理时冻结| TASK["当前任务"]
  TASK --> STATE["inspect / admission / Action 结果"]
  STATE -->|小摘要| EDIT
  SCAN --> SURVEY["Manager 蛇形盘点函数"]
  SURVEY -->|成功层覆盖 / 失败保留旧数| QTY["Manager 数量函数"]
  TASK -->|每盒完整成功扣减| QTY
  EDIT <-->|空闲人工设数量| QTY
  VIEW["仓库管理 / 已保存只读 3D 与库存 / 盘点取药补货"] -->|原业务接口| TASK
  QTY -->|数量短请求| VIEW
  JSON -->|只读已保存布局| VIEW
  QTY -->|在线持文件锁 / 原子替换| INV["独立 inventory.json 快照"]
  EDIT -. Manager 离线 / 同一存储实现 .-> OFFLINE["web 一次库存助手 / 短期持同一文件锁"]
  OFFLINE <-->|读写同一文件| INV
  CFGUI["网页语音配置 / 药名别名编辑"] --> FILE["web 现有文件处理路径"]
  FILE --> CFG["统一现场配置文件 / 药品目录"]
  CFG -->|启动或原允许的重建时加载| VOICE["voice 本次运行配置"]
  CFG -->|Manager 启动加载目录快照| TASK
  SITE["现场维护 fetch / fetch-restock / survey YAML"] -->|Manager 启动时显式路径读取| TASK
```

配置与管理共用一个前端仓库对象和活动 3D 场景，切页不保存或取消任务；管理页不展示未保存草稿，遥控仅在建图与导航页。编辑草稿、已同步文件、Manager 已加载 revision 与当前可受理状态是不同事实；数据能解析不代表机械配置已标定。网页支持的静态配置先保存到现场文件，不依赖消费者节点在线，也不在启动前复制回各包；运行操作和状态查询仍走原节点接口。各配置消费者按显式 YAML 路径读取自己的参数。

药品目录由 Manager 加载并沿原准备流程交接给 voice，规则、本地与云端后端共用同一快照；OCR 关键词同时用于补货药名确认与旁路诊断。库存在线由 Manager 维护，离线网页助手短期持同一文件锁读写唯一 `inventory.json`，不用静态配置覆盖。补货启用时，Manager 在启动阶段读取 `config/fetch-restock.yaml` 的 `restock` 段并校验标签映射、覆写、放置几何与架层标定；仓库模型提供架层药名、层高、码位与观察位。图中相机偏置与布局运算规模很小，板端仍会复算目标，不传输 Three.js 场景供机器人执行。语音配置按保存模式、启动覆盖与实际模式区分，不借仓库同步热切换模型，详见[网页配置设计](modules/web_configuration.md)。

## 6. TF 与里程计发布者

```mermaid
flowchart TB
  subgraph NAVTF["导航 TF 树"]
    MAP["map"] -->|建图 SLAM 或定位 AMCL / 二选一| ODOM["odom"]
    ODOM -->|原始 chassis_odometry 或可选 EKF / 二选一| BASE["base_link"]
    BASE -->|雷达静态安装 TF| LASER["base_laser"]
    BASE -.->|启用 EKF 时静态安装| IMU["imu_link"]
  end
  subgraph RIGID["升降平台刚体 TF 树"]
    STAGE["lift_stage_link"] -->|目标坐标转换节点静态安装| ARM["arm_base"]
    STAGE -->|目标坐标转换节点静态安装| CAM["front_camera_link"]
    CAM -->|相机驱动 TF 路径 / 中间 link 省略| OPT["front_camera_color_optical_frame"]
  end
```

当前没有 `base_link` 到 `lift_stage_link` 的动态 TF，因此两棵树不画连线。现有抓取使用刚体相机到 `arm_base` 的路径，Manager 另用已标定底盘/相机几何和升降代数关系计算任务目标；不把未发布的动态 TF 画成已统一。

原始模式由 `chassis_odometry` 发布 `/odom` 及 `odom→base_link`。可选 EKF 模式改为原始 `/odom/raw` 并关闭其 TF，由单个 `ekf_node` 融合 USB IMU 角速度后发布 `/odom` 和 TF；默认关闭，融合精度与性能未标记为已通过。

## 7. 验证状态与边界

- **结构说明范围**：本页描述当前已采用的节点、接口与业务流；图中的阶段箭头表示正常路径，不代替各模块规格中的接口契约与验收条件。失败、取消和仍持物情况沿各自恢复边界收尾。
- **已通过实机验证的链路**：盘点的 A/1 连续两次三盒盘点与返航；取送的单盒与双药单取送；平台交付；文字核验在取送单盒任务中的旁路文字核验；平台补货的台面正抓与左托盘转存；显式多进程下 Nav2 阶段暂停/恢复及盘点 A/1 全流程。导航 isolated 容器存在板端加载失败记录，当前现场配置使用显式多进程。
- **按规格继续验证的能力**：补货货架正放、四类药盒与多层覆盖、多批循环和满架退回的完整实物验收；补货 OCR 药名确认的命中、纠偏与回退路径；网页人工恢复的独立实物验证；网页配置独立保存、离线库存和文件机械预览的运行增量；唤醒夹爪提示与不可恢复采音故障分支的编译/实机验证；本地 LLM 多药与补货语音的整机验收；可选 EKF 的融合精度与性能。
- **OCR 与补货边界**：盘点/取送的 OCR 不改变动作、计数、库存或任务终态；补货 OCR 确认仅在 `RestockOcrConfirm` 阶段影响药名选择，未确认、疑似不符、文字冲突、不可用或超时均回退到 YOLO 标签或配置覆写，不影响导航与动作许可结构。
- **TF 边界**：`base_link` 到 `lift_stage_link` 的动态 TF 尚未实现；导航 TF 树与升降平台刚体 TF 树分开维护，任务目标由标定几何和升降反馈计算。不能将完整数学 TF 树描述为已发布，也不能重复应用安装 X 偏置。
