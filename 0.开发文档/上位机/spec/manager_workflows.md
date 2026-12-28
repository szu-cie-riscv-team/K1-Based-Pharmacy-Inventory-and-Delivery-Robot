# Manager 任务编排、药单与补货工作流规范

## 概述

TaskManager 是 K1Muse 的单一任务编排者，负责接收盘点、取药、交付、补货和人工恢复请求，维护当前活动任务及硬件资源，协调 Nav2 导航、局部运动、YOLO/CV/OCR 推理、机械臂与升降动作、库存保存和药单状态。Manager 一次只受理一个活动业务任务，不建立任务队列；所有动作均通过既有 Action、服务或内部短请求推进。

## 1. 功能与范围

Manager 支持以下业务类型和入口：

| 业务 | 主要入口 | 说明 |
| --- | --- | --- |
| 导航 | `/k1muse/task/navigate` `NavigateToTask` | 普通命名点或地图位姿导航；也可由业务内部调用同一导航客户端 |
| 取药 | `/k1muse/task/fetch_drug` `FetchDrug`；网页、语音和调试工具的取药请求 | 多药清单，每趟不超过三盒，按药选择首个可执行层，按需交付并返航 |
| 交付 | 取药流程内的交付子流程，或 `start_delivery` | 到平台对齐、按实际载位卸货、撤离和返航 |
| 盘点 | `/k1muse/task/survey` `SurveyWarehouse` | 整仓或指定规范药名；逐架逐层扫描并保存数量 |
| 补货 | `start_restock`、`start_restock_placement`、网页与语音 | 从取药平台回收余盒并按药名上架，支持批次循环和满架退回 |
| 药单 | `prescription_record`、`prescription_claim`、`prescription_list` 等短请求 | 记录、匹配、领取和结算药单，领取成功后复用取药流程 |
| 人工恢复 | `recover_lower`、`recover_upper`；网页 `recover_origin` | 停止旧动作、恢复机械臂或推理调度；不属于普通业务取消 |
| 库存与配置 | `inventory_get`、`inventory_set`、`preview`、`inspect` 等 | 数量读写、执行预览、状态查询和调试 |

Manager 不负责模式切换、地图保存、网页会话和最终速度发布；这些职责由 `web_operator` 与网页前端承担。普通导航、取药、盘点、补货和交付共享同一导航与底盘命令入口，业务之间通过 `TaskKind` 和阶段枚举区分。

## 2. 实现结构

### 2.1 源码组织

| 位置 | 职责 |
| --- | --- |
| `ros2_ws/src/k1muse_manager/src/task_manager_node.cpp`、`task_manager_runtime.cpp`、`task_manager_control.cpp` | 节点初始化、任务入口、集中分派、阶段名称、截止时间、失败与恢复；`inspect`、`preview`、`confirm_empty` 等控制操作 |
| `src/task_manager_survey.cpp`、`task_manager_sweep.cpp`、`survey_counter.cpp` | 盘点准入、逐层扫描、端点对齐、覆盖判断和位置计数 |
| `src/task_manager_fetch.cpp`、`task_manager_batch.cpp`、`task_manager_grasp.cpp` | 取药计划、目标选择、逐盒抓取、换层、逐盒结算和交付触发 |
| `src/task_manager_delivery.cpp` | 交付定位、平台对齐、卸货、撤离和返航 |
| `src/task_manager_restock.cpp`、`task_manager_restock_config.cpp`、`task_manager_restock_pick.cpp`、`task_manager_slot_detection.cpp` | 补货配置、台面观察与选盒、货架选位、放置、上架确认和库存增量 |
| `src/task_manager_navigation.cpp`、`task_manager_motion.cpp` | Nav2 目标、停稳与速度门交接、局部运动、导航计算暂停/恢复 |
| `src/task_manager_arm_lift.cpp`、`task_manager_arm_adjust.cpp`、`task_manager_marker_alignment.cpp`、`task_manager_target_alignment.cpp` | 机械臂/升降动作、执行前坐标纠偏、共享 ArUco 对齐和目标接近对齐 |
| `src/task_manager_vision.cpp`、`task_manager_vision_control.cpp`、`task_manager_ocr.cpp` | 2D/3D 观测分派、YOLO/CV/深度启停、OCR 旁路登记和补货药名确认 |
| `src/task_manager_wake.cpp` | 空夹唤醒提示及其硬件交接 |
| `src/inventory_store.cpp`、`src/prescription_order.cpp` | 库存表、药单文件读写和结算 |
| `include/k1muse_manager/task_manager_node_impl.hpp` | `Active`、`TaskKind`、阶段枚举、各业务运行状态和共享辅助函数声明 |

Manager 将上述源码编入原有 `k1muse_manager_node` 库，不新增独立调度节点。业务之间共享 `Active`、`Pending`、截止时间、操作序号、导航门和速度门；每个业务拥有独立运行状态对象。

### 2.2 任务控制接口

`/k1muse/task/control` 为 `WebRequest` 服务。除原有导航、取药、盘点和交付接口外，提供以下控制操作：

| operation | arguments | 返回 |
| --- | --- | --- |
| `prescription_record` | `order_no`、`phone_tail`、`items` | 已录入药单的当前状态 |
| `prescription_claim` | `order_no`、`phone_tail` | 本次受理或已关联的任务 ID 与状态 |
| `prescription_list` | `{}` | 药单号、手机尾号、药品清单和状态 |
| `prescription_clear_delivered` | `{}` | 删除完整交付记录，返回删除数量和剩余记录 |
| `prescription_clear_all` | `{}` | 删除全部药单记录，返回删除数量和剩余记录 |
| `prescription_mark_picked` | `order_no` | 将指定药单标记为已取并返回状态 |
| `start_restock` | `{}` | 已受理的补货任务 ID；进度由 `inspect` 读取 |
| `start_restock_placement` | `{shelf_id, layer, left_drug, right_drug}` | 货架放置测试任务 ID；不启动平台取盒和返航 |
| `start_delivery` | 空或既有参数 | 启动独立交付任务 |
| `inventory_get`、`inventory_set` | 见[数量规范](inventory.md) | 当前数量投影或人工设值结果 |

`inspect` 返回当前任务、阶段、硬件摘要、OCR 摘要、药单摘要、库存状态和补货状态。`last_result` 保存最近一次完成任务的结果；完整盘点摘要和 OCR 记录只在显式查询中返回，WebState 心跳只携带小摘要。

## 3. 关键行为与接口

### 3.1 状态机与业务推进

`TaskKind` 区分 `Navigate`、`Fetch`、`Survey`、`Delivery`、`Restock`。`Active` 保存当前任务身份、阶段、操作序号、导航或机械臂待处理项、超时截止时间、取消标志、业务资源占用和实际结果。异步回包必须匹配当前 `Active`、操作序号和必要的 attempt；不匹配或过期的回包不推进当前任务。

| 流程 | 主阶段 | 推进与结算 |
| --- | --- | --- |
| 盘点 | 准备 → 到架/换层 → 找边界 → 横移计数 → 逐层保存 → 返航 | 本层确认完成后保存；局部失败按盘点规则记录未完成并保留旧数量 |
| 取药 | 准备 → 到架 → 找目标并对齐 → 抓取与收臂 → 下一盒/交付/返航 | 在每盒完整收回或存放真实成功后结算；启用了交付且有载物时进入交付 |
| 交付 | 到平台 → 找码并对齐 → 外放 → 撤离 → 返航 | 对应外放成功回执后记录交付数量和空载事实；返航失败保留已交付事实 |
| 补货 | 平台取盒与余量观察 → 本批入架上架 → 回平台进入下一批或返航 | 逐盒登记载位药名，确认放置后结算；退回和满架按补货规则结束 |
| 药单 | 待领取 → 领取中 → 已交付/未完成/待核对 | 领取后关联任务；任务结束后按真实逐药交付数量结算 |

ROS 服务返回 `accepted` 只表示请求进入流程；业务事实以实际 Action RESULT、硬件回执和停稳/空闲状态为准。取消请求只表示已记录取消意图，在真实动作收尾前不释放资源。业务取消、超时和错误保留实际或未知的载物状态及已结算事实；未决动作不重发，不伪造空载、成功或停止状态。

### 3.2 药单取药

医生或操作者在网页控制台录入唯一药单号、四位手机尾号和药品清单。药单号和手机尾号按数字字符串保存，保留前导零；整单总量不超过 255 盒，单趟最多三盒，药品名必须是当前药品目录中的规范名。

Manager 独立读写 `config_dir/prescriptions.json`，使用同目录临时文件和原子替换保存。录入、任务关联和任务结算都会触发保存；保存失败时返回受理失败或结果未保存，不把内存状态当作已持久化。

#### 3.2.1 药单状态与操作

| operation | 行为与校验 |
| --- | --- |
| `prescription_record` | 校验单号与手机尾号均为数字、尾号四位、清单总量 1～3、药品名在目录内；重复单号返回 `prescription_exists`；成功后立即保存 |
| `prescription_claim` | 按单号和手机尾号匹配；已关联任务返回原任务 ID 和状态；已手动标记返回已交付状态；首次领取要求已启用交付；Manager 忙时返回 `task_busy`；否则执行一次取药准入并创建任务 |
| `prescription_list` | 返回全部药单，按当前任务与结算事实派生状态 |
| `prescription_clear_delivered` | 删除所有已完整交付的记录（包括手动标记为已取的记录），其他状态保留 |
| `prescription_clear_all` | 存在活动关联药单任务时返回 `prescription_task_active`；否则删除全部记录 |
| `prescription_mark_picked` | 当前无活动任务关联该药单时标记为已取；活动任务关联时返回 `prescription_task_active`；已标记重复调用无副作用 |

药单状态包括：`unclaimed`（待领取）、`claiming`（领取中）、`delivered`（已交付）、`incomplete`（未完成）和 `needs_review`（待核对）。全部药品足量交付后即使返航失败，状态仍为 `delivered`；部分交付保留实际数据并显示 `incomplete`。进程重启后，已有任务 ID 但既无活动任务又无结算记录时显示 `needs_review`。药单领取只检查药单自身与取药准入，不修改库存；库存由取药逐盒扣减。

#### 3.2.2 语音领取

患者唤醒后可使用固定口令“领取药单 0123，手机尾号 0086”。`on_transcript()` 在所有后端分派之前解析该口令，号段和尾号均支持阿拉伯数字与逐位中文数字，保留前导零。有效口令只发一次 `prescription_claim` 请求，并立即交还本次推理许可，不等待取药任务完成。

固定口令解析失败时，云端模式将原句交给云端提示词按自然语序提取；规则和本地模式提示按固定句式重说。云端提取的药单号与手机尾号通过同一领取请求提交，Manager 拒绝后不再调用模型。语音后端与提示词的详细约定见[语音意图规范](voice_intent.md)。

### 3.3 平台回收补货

补货通过 `start_restock` 受理，使用当前加载仓库的货架尺寸、层高、药名、ArUco 标记和补货配置，从保存原点出发逐盒回收取药平台药盒并按药名上架。每批最多三盒；常规补货在确认空台或本次观察窗口无目标后结束，发生满架/无空位退回时结束整单并返航，台面余盒留给下一单。

补货选中待抓目标后，若启用 OCR 且请求进入等待，则进入 `RestockOcrConfirm` 阶段等待药名文字确认；命中预期药名记 `ocr_confirmed`，唯一识别到其他已标定药名记 `ocr_corrected`，确认或纠正后的药名用于载位、库位选择、放置和库存结算。OCR 不可用、未确认、文字冲突或等待超时回退到 YOLO 标签或配置覆写。该机制不改变抓取/放置动作终态和库存结算规则，详见[平台回收补货规范](platform_restock.md)和[OCR 规范](ocr.md)。

补货状态由 `inspect.restock` 返回，包括 `task_id`、`status`、`phase`、`batch`、`platform_remaining`、`identification_source`、`drug_source`、`ocr_confirmation`、`target`、已取/已上架/已退回数量、`return_status`、失败原因、待确认放置和库存保存状态。网页直接展示药名来源和盘面进度。

### 3.4 取药、交付与资源交接

取药受理按每药请求数量计划，每趟最多三盒，启用平台交付时整单最多 255 盒，关闭时整单限三盒，每种药冻结一个可执行层；目标选择、抓取、换层和交付细节见[取药规范](fetch.md)与[交付规范](delivery.md)。Manager 在进入导航、机械臂动作和抓取前按实际启用状态管理 YOLO、CV、深度和 OCR；业务阶段切换时先完成实际关闭或停稳交接，再推进下一步。

机械臂和升降动作经 `/k1muse/arm/command`、`/k1muse/lift/command` 等既有 Action 下发，速度只由 `web_operator` 发布最终 `/cmd_vel`。局部运动通过 `/k1muse/task/cmd_vel` 和既有速度门交接。任何局部段、导航段或机械臂动作都必须在真实终态和新鲜空闲反馈后继续；业务复位、失败和取消沿原回调归属收尾。

### 3.5 共享对齐与元动作

对齐、导航、视觉、抓取、放置和库存操作按元动作组织，业务文件只负责选择目标、安排顺序、处理分支和结算，不复制第二套运动或硬件控制逻辑。

| 元动作 | 调用与输入 | 交接边界 |
| --- | --- | --- |
| 导航与局部运动 | `begin_navigation`、`start_local`、`send_nav`、`cancel_nav`、`set_gate` | Nav2 真实终态、速度门和新鲜停稳反馈；不以导航受理作为到达 |
| 视觉与推理控制 | `depth_mode`、`toggle_yolo`、`stop_vision`、`observe_ocr` | 沿用推理许可；盘点与取药 OCR 不进入业务等待 |
| 标记与目标对齐 | `marker_alignment`、`target_alignment`、`align_or_plan` | 共享码心投影、横向修正和位移限幅；保留各业务的目标 ID、距离与调整次数 |
| 抓取与放置 | `plan_front_pick`、`advance_grasp`、`send_placement`、`restock_release_tcp` | 一条计划步骤只等待一个真实 ARM 回执；保持载位、断点和空夹语义 |
| 机械臂与升降 | `send_arm`、`send_lift`、`adjust_arm_position` | STM32 组合动作和整链预检；执行前坐标拒绝最多调位补发一次，成功后恢复原位 |
| 补货配置与选位 | `load_restock_config`、`restock_observe`、`slot_detection` | 启动时加载工位参数；不重算已选药名，不把未观测或不可达计为满架 |
| 盘点与库存 | `build_survey_layers`、`advance_survey`、`ShelfCounter`、`InventoryStore` | 共享存储，保留盘点、取药、补货各自的结算时点 |
| 控制与恢复 | `inspect`、任务取消、`start_operator_recovery`、`operator_recovery` | 调试不绕过当前请求归属和取消交接 |

共享对齐在 `DeliveryLocate`、`DeliveryAlign` 和 `RestockAlign` 等既有阶段调用，输入为目标标记 ID、目标相机距离和当前停稳观测；完成后直接进入原业务成功分支，不另发内部完成消息。交付与满架退回使用交付平台标记和 `delivery.camera_distance_m`；补货取药台使用平台标记距离，补货货架使用 `observation_distance_m − front_edge_y_m` 的架层标记距离；不同工位的标记 ID 与距离不能混用。调整期间保留原 `Pending`，一次 CV 回调只处理当前目标，成功后等待停稳后的新源帧再继续，不在同一次回调中连续下发第二段运动。业务取消或阶段切换时撤销未决请求，晚到观测不能推进下一阶段；视觉方向计算与位姿修正的现场适用性需按实际工位和标记安装条件核对，任务运行中不动态切换算法。

## 4. 配置与参数

Manager 的启动配置由 launch 参数传入，不在运行时热加载：

| 参数/路径 | 作用 |
| --- | --- |
| `fetch_config_file` | 取药、交付和补货任务 YAML；现场使用 `config/fetch.yaml` 或 `config/fetch-restock.yaml` |
| `warehouse_config_file` | schema 2 仓库 JSON，例如 `config/maps/pharmacy.c9ec58cfa976.warehouse.json` |
| `survey_config_file` | 盘点任务 YAML，例如 `config/survey.yaml` |
| `drug_catalog_file` | 药品规范名、别名与 OCR 关键词，例如 `config/drug_catalog.yaml` |
| `config_dir` | 运行配置目录；`prescriptions.json` 位于该目录 |
| `enable_ocr` | 是否启用 OCR 组件及补货抓取前文字确认；默认关闭 |

`fetch.yaml` 的 `enabled`、`calibration_confirmed`、`grasp.mode`、`delivery.enabled`、`restock.enabled` 和公共运动几何决定各业务是否可受理。补货要求 `delivery.enabled=true`、已标定的正抓 profile、相机外参、交付平台和至少一个已标定架层；仅 `survey.enabled=true` 时仍可独立运行盘点。具体字段见[平台回收补货规范](platform_restock.md)、[盘点规范](survey.md)和[启动规范](startup.md)。

药单文件位于 `config_dir/prescriptions.json`，保存药单号、手机尾号、药品清单、任务关联、实际交付数量和可选手动标记；文件不存在时为空集合，损坏时拒绝药单操作并保留原文件。补货与取药共享 `InventoryStore`，库存文件位置和字段见[数量规范](inventory.md)。

## 5. 验证状态与已知边界

- 当前代码已接入盘点、取药、交付、补货、药单、库存、OCR 和人工恢复的统一分派；各业务的准入、动作交接和结算仍按对应规范独立验证。
- Manager 不缓存第二个活动任务，不自动重放失败或超时动作，不把服务受理、导航受理或取消请求当作实际完成。任一未决回执保持原归属，直到真实回执或明确的失败收尾。
- 药单领取与取药共用准入、计划和逐盒结算；只重建语音节点不会替换 Manager 已加载的药品目录，目录变化需要同步并重启相关组件。`prescriptions.json` 的保存与库存文件相互独立。
- 补货 OCR 只影响药名来源、目标库位与库存结算所用药名；文字确认失败时仍按 YOLO 标签或配置覆写继续抓取，不改变抓取/放置终态。其现场识别效果、架层标定和平台回收轨迹需按真实货架与药盒复核。
- 共享对齐和局部运动保留原业务的目标归属、标记身份及调整上限；视觉朝向算法和工位参数的现场适用条件应在部署前确认，不能仅凭配置或接口存在认定已通过实机验证。
