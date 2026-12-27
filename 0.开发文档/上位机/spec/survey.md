# 逐架逐层盘点与一维位置计数规范

## 概述

盘点任务由 `SurveyWarehouse` Action 提交，支持整仓盘点和指定一种规范药品的全部配置位置盘点。任务按货架和层高顺序逐层执行：到达观察位、按升降高度就位、定位左右边界、沿架单向扫描、用 YOLO/ByteTrack 的二维实测框在沿架一维坐标系中关联药盒位置，并在两端标记和覆盖范围满足条件后结算数量。盘点仅在层结果确认后写入库存，不改变取药扣减、补货增量、OCR 旁路或机械臂抓取规则。

## 1. 功能与范围

- 输入为请求的地图 `map_id`、可选规范药名 `drug_name`，以及已加载的 schema 2 仓库、导航上下文和起点、相机与升降几何、YOLO/ByteTrack 检测结果、CV ArUco 标记观测和标记独立深度。
- 输出为每层本次扫描结果、数量保存状态、返航结果和完整任务终态。`summary_json` 只包含本单选中的层列表；未选中层不产生本次结果，也不更新库存元数据。
- 整仓盘点选择仓库全部层；指定药品时一次筛选所有 `drug` 完全匹配的配置层。没有位置返回 `survey_drug_not_found`；有位置但本单全部不可扫返回 `no_scannable_layers`；两种情况都在发出运动前拒绝。
- 执行沿用 TaskManager 原执行器、业务槽、导航/升降/视觉回调和速度门，不新增扫描节点、运动 owner、工作线程或任务队列。盘点仅支持取消和重新开始；取药的暂停和断点能力保持其原有范围。
- 盘点不订阅药盒 3D 目标，不要求药盒具备深度，也不使用 PnP 或法线估计；左右端点深度仅用于 ArUco 标记和沿架边界定位。OCR 在盘点中为旁路诊断，见[OCR 规范](ocr.md)。

## 2. 实现结构

### 2.1 源码位置

| 位置 | 职责 |
| --- | --- |
| `ros2_ws/src/k1muse_manager/include/k1muse_manager/task_manager_node_impl.hpp`、`src/task_manager_node.cpp` | `TaskKind::Survey`、`SurveyRun`、扫描层表、业务准入和集中分派 |
| `src/task_manager_survey.cpp` | `admit_survey()`、阶段推进、有限恢复、层结果保存和任务收尾 |
| `src/task_manager_sweep.cpp` | 横移扫描、端点运动、源位姿配对和目标停止 |
| `src/survey_counter.cpp`、`include/k1muse_manager/survey_counter.hpp` | 无 ROS、无文件 I/O 的 `ShelfCounter`：一维位置关联、多帧确认、边界归属和暂计 |
| `src/task_manager_marker_alignment.cpp`、`task_manager_vision.cpp` | 对码深度、观测回调分派、左右边界定位和横移阶段观测 |
| `src/warehouse_config.cpp`、`include/k1muse_manager/warehouse_config.hpp` | `build_survey_layers()`：从仓库文档生成排序、观察位和可扫描性信息 |
| `src/voice_command_node.cpp`、`ros2_ws/src/k1muse_web/src/web_operator.cpp`、`scripts/task_debug.py` | 语音、网页和调试工具提交同一盘点 Action；取消、查询沿用原接口 |
| `ros2_ws/src/k1muse_interfaces/action/SurveyWarehouse.action` | 盘点 Action 定义 |
| `ros2_ws/src/k1muse_manager/src/task_manager_navigation.cpp`、`task_manager_motion.cpp`、`task_manager_arm_lift.cpp` | 复用导航、局部运动、升降和回执匹配 |

### 2.2 关键函数与调用链

| 函数 | 输入/职责 | 后续 |
| --- | --- | --- |
| `build_survey_layers(document, motion)` | 保留架/层/药名、左右码、层高、观察位、扫描几何和本层缺口；按架 ID 与层高排序 | `load_warehouse` 保留小表并释放原 JSON |
| `admit_survey(uuid, goal)` | 复用公共预检，按 `goal.drug_name` 一次筛选和检查可扫性，冻结地图、范围、清单和返航点 | `accepted` 回调提交活动任务并进入 `advance_survey()` |
| `survey_admission_error()` / `survey_layer()` | 公共准入与当前层索引映射；`inspect` 不分配扫描列表 | 无运动、无新缓存 |
| `advance_survey()` | 根据 `SurveyPhase`、`Pending` 和硬件/视觉回执推进一个阶段 | 调用原导航、升降、视觉和局部运动函数 |
| `on_survey_cv()` / `on_survey_qr()` | 选定目标侧、获取同源深度、生成固定横向目标；移动后停稳复查；同次请求只消费一个有效结果 | `observe_start()` 或 `settle_end()` |
| `open_local(SurveySweep)` / `survey_local_tick()` | 初始化局部运动所有权，按同一速度门沿架移动，衔接固定终端目标 | 实测二维帧进入 `ShelfCounter` |
| `ShelfCounter::reset()`、`observe_boxes()`、`set_boundary()`、`finalize()` | 每层或每次重扫清空位置表，按源帧确认位置，应用左右边界并输出数量 | 层成功时提交库存 |
| `finalize_survey_layer()` | 尾部结算、完整性、覆盖和边界校验 | 成功提交数量；失败进入恢复或未完成 |
| `finish_survey()` | 等待导航、局部运动、视觉和观测真实收尾，构造结果并释放业务占用 | 发布 Action 终态 |

```text
三入口（Action/网页/语音/调试）
  → admit_survey（整仓或单药全部位置的一次筛选）
  → accepted 提交 Active → advance_survey
  → Nav2 到架 → LIFT 到层 → 入口 ArUco/深度定位
  → observe_start → 沿架扫描 → ShelfCounter 逐帧观测
  → 取得终侧固定目标和深度 → 到位停稳 → 新深度复查
  → 左右边界与覆盖/尾帧结算 → finalize_survey_layer
  → commit_scan_layer → 下一层/下一架 → Nav2 返航 → finish_survey
```

## 3. 关键行为与接口

### 3.1 准入、顺序和状态

- `build_survey_layers()` 一次遍历已排序全表，按架 ID 的 ASCII 字典序和层高升序（同高按 `layer` ID）执行。每架第一个有效选中层从左到右扫描，随后从当前实际端点反向；新架重新从左侧开始。
- 准入要求盘点已启用、当前地图/仓库/锚点/返航点有效、导航已准备且无活动或预受理业务、运动禁行/空夹/准备姿态和新鲜硬件条件允许移动，并且本单选中列表至少有一个配置药名且具备扫描几何的层。整仓保留全表；单药只包含规范名的所有匹配位置。`survey_drug_not_found` 与 `no_scannable_layers` 在发运动前拒绝，且不修改库存。
- 整仓中 `drug` 为空的层记为 `skipped`；已分配药品但缺左右码、缺 ArUco 深度、缺配置或标记 ID 冲突等记 `incomplete`，不写为 0。部分选中层不可扫不阻断其他可扫层，逐层记录原因；未选中层不参与准入、结果或库存元数据更新。
- 盘点目录和报错不依赖取药是否启用、抓法标定、药名是否在取药目录、pick/exit/IK 或库存数量；只需要相机、升降、导航和运动几何。`survey.enabled=false` 时不启动盘点业务；坏配置只影响盘点，不使导航或取药不可用。
- 当前 `SurveyRun` 保存规范药名 `drug_name`、本单 `layer_indices`、attempt、阶段、计数器、计数失败原因、单个待处理深度源时间、层结果和原始返航点；当前层索引只指向本单列表。异步回包必须匹配原 `Active`、操作序号和必要的 attempt。

### 3.2 阶段

| phase | 推进与完成条件 |
| --- | --- |
| `Prepare` | 占用整项业务，建立不可热改快照，确认准备姿态与导航上下文 |
| `ToShelf` | 到当前架首个可扫描层左观察位；等待 Nav2 真实成功和停稳交接 |
| `Lift` | 按层高减零位计算绝对行程；等待 LIFT 真实成功和新鲜空闲反馈，不重复精度判定 |
| `LocateStart` | 用一次有效深度计算横向目标；固定目标移动完成后停稳复测，超容差才有限修正；不按标记纠正 Z |
| `ObserveStart` | 入口对齐后的同步初始化；可直接进入 `Sweep`，不增加额外等待条件 |
| `Sweep` | 在局部速度 owner 下沿架移动；计数持续接收实测帧；看到终侧标记不立即停车，只取得一次深度目标 |
| `SettleEnd` | 横移衔接到已计算的终侧固定目标；到位停稳后取新深度，超容差才再次修正 |
| `Finalize` | 确认两端边界、尾帧和覆盖；成功数量只提交一次 |
| `Recovery` | 对确定不可恢复的计数缺口直接重扫或记未完成；仅对仍可由新尾帧补齐的尝试做短时重观测；回起点和调距不计数 |
| `NextLayer` | 重新确认实际入口侧，升到下一有效层并重新识别该层码；不按 layer 奇偶换向 |
| `NextShelf` | 关闭非必要视觉，下一架重新从左开始 |
| `Return` | 关闭 YOLO/CV 并交还推理许可后，经 Nav2 返回保存起点 |
| `Finish` | 等待真实收尾后发布终态；不能因 ACK、取消请求或超时直接释放资源 |

缺某层码、覆盖断点、边界不明等属于层问题。仅计数失效时先记录原因，在原行程/期限和有效反馈内继续查码及有限终端对齐，再进入重扫或未完成；YOLO 全局不可用、导航/硬件失败或回执未决沿整任务收尾，不自动重放或用调距覆盖未决动作。当前架没有可用入口的层只做有限尝试，不无界横移找码。

导航计算按[导航规范](navigation.md)第 3.3 节执行：到达货架并完成真实终态和停稳后进入 `paused`，同架换层和局部扫描保持 `paused`；换架、返回入口重扫、返航前按需恢复计算，返航结束再暂停。`paused` 不拒绝盘点任务，复用共享导航切换，不新增盘点导航旁路。

### 3.3 Action 定义与结果

Action 路径 `/k1muse/task/survey`，类型 `k1muse_interfaces/action/SurveyWarehouse`：

```text
# Goal: empty map_id binds the currently prepared map.
string map_id
# Empty drug_name scans the whole warehouse; otherwise all locations of one canonical drug.
string drug_name
---
string message
string summary_json
---
string stage
string shelf_id
int32 layer
string direction
uint8 attempt
int32 provisional_count
```

- `map_id` 为空时在受理时绑定当前地图；非空必须与当前地图匹配。`drug_name` 严格为空表示整仓；非空必须是仓库中完全匹配的规范药名，并选中全部匹配位置。非空但无效的名称（包括只有空白）不得被改写为空串后执行整仓。
- 反馈 `direction` 为 `left_to_right`、`right_to_left` 或 `none`；无当前层时 `shelf_id` 为空、`layer=0`、`attempt=0`；本层 attempt 为 1 或 2，`provisional_count=-1` 表示尚无可展示暂计值。
- 反馈只在字段变化时发布，不逐帧发布完整层表或 ID 清单。暂计值可能在终侧空间边界确定后减少，界面必须标记为暂计。
- 取消锁存、Goal UUID、受理未决和原回包匹配沿既有 Action 做法。默认观察 5 s 未收到受理回包时只标记 `unresolved` 并保留原 UUID，不重发。

`summary_json` 只在终态构造一次，完整内容由显式查询取得：

| 字段 | 语义 |
| --- | --- |
| `map_id`、`warehouse_revision` | 本单冻结的地图与仓库修订 |
| `drug_name` | 空为整仓，非空为本单规范药名，与 Goal 及选中列表一致 |
| `completion` | `complete` 或 `partial`；仅本单选中列表中全部已分配药品层成功、数量已保存且返航成功时为 `complete`；未选中药品的失败不影响本单 |
| `persisted` | 当前数量快照是否全部保存，见[数量规范](inventory.md)；保存失败不自动重扫 |
| `return_status` | `not_started`、`succeeded`、`failed` 或 `canceled` |
| `layers` | 本单选中列表的冻结顺序数组；未选中层不补 `skipped`/`not_visited`；每项含 `shelf_id`、`layer`、`drug`、`status`、`attempts`、`quantity`、`reason` |
| `layers[].status` | `complete`、`incomplete`、`skipped` 或 `not_visited`；取消或全局失败后剩余层为 `not_visited` |
| `layers[].quantity` | 本次成功扫描值；其他状态为 `null`，不能用于覆盖旧数量 |

同一药品分布于多层时仍逐层记录，不增加持久化的 `drug_total` 或第二个总量真值。调用方若显示单药总数，只有本单全部目标成功且结果已保存时才可求和；`partial` 只显示成功层小计和未完成项。

成功遍历本单目标并真实返航可能得到 ROS `SUCCEEDED`，但 `completion` 仍可为 `partial`，网页不能只凭 ROS 状态称全部盘点成功。全局执行或返航失败为 `ABORTED`，用户取消为 `CANCELED`；已保存层结果不随终态撤销。

`inspect` 增加小型 `survey` 对象：`enabled`、`config_error`、`admission_error`、本次 `drug_name`、当前 `stage`/架/层/方向/attempt/暂计、最近源时间、缺口/边界原因，以及 `last_survey_rejection{goal_id, reason}` 和最近结果；完整 `layers` 不进入 1 Hz 心跳。

### 3.4 输入、视觉与深度许可

全部复用现有检测、标记、深度和推理许可接口，不新增原图订阅或计数 Topic。

| 输入/输出 | 盘点行为 |
| --- | --- |
| `/k1muse/perception/detections` | Reliable/Volatile/KeepLast(1) 的二维实测轨迹；保留 RGB 源 `header`，不用帧内编号替代跨帧 ID；YOLO 关闭 tracker 时用 frame/前缀标识同帧 ID，并报告 `survey_requires_tracker`，不将这些 ID 用于计数 |
| `/k1muse/perception/cv/observations` | 只接受与当前架/层绑定 ID 匹配且该侧唯一有效的标记和四角；左右各路按源时间分别去重 |
| `/k1muse/perception/qr_depth/requests` | TaskManager 按当前侧提交一次原 RGB `header`，`id` 为 `架/层/left` 或 `架/层/right`，`class_id` 为 `qr_left`/`qr_right`；首个有效结果后发空数组撤销，移动期间不持续重发 |
| `/k1muse/perception/qr_depth/points` | 匹配原 `header`、`id` 和 `class` 的 optical 点；按现有旋转与源时刻里程计换算横向移动，停车后重新观测；无深度不伪造点 |
| `CameraInfo`、`/odom`、ARM/LIFT 状态 | 复用当前订阅和几何；源 frame、分辨率、内参变化时不拼接旧 attempt |

同一时刻至多一个待处理深度请求。首次有效点转换为源时刻 odom 中的固定目标，原请求随即撤销；匹配空结果、源帧超龄或 `qr.max_frame_age_sec` 到期也清除请求，只能使用下一张新鲜识别帧重取，不重置原对齐总期限。终侧首次取点可在横移开始时进行，必须使用该点源时刻的反馈换算目标，不能把迟到相对差直接叠加到当前姿态；切换终端目标时保留当前局部运动所有权，不为阶段切换额外停车。

左右端点使用同一测量、固定目标和复查函数以及已有 pending。停稳后记录新的源时间屏障，重新请求一个有效点；只有横向偏差超过原 `qr` 容差时，才按原次数、累计行程和期限再修正。复查不改变 Z；同一有效点用于统计边界，不另起计数深度请求。识别结果、`start_armed`/`end_seen` 和计数有效性均不直接开关运动或视觉许可。

原 `CameraInfo` 回调在盘点观察期复用同一条订阅，不新建第二份内参订阅。推理许可由 `InferenceControl` 的 `on_idle`/`on_vision_failure` 按当前业务续接；语音意图尚未交还许可时，盘点等待原 release 回调，不在同一执行器内阻塞等待或另开推理。CV 与 YOLO 沿既有规则并行；进入长导航/返航时关闭，层间重设计数但不重载模型。

### 3.5 ShelfCounter：沿架投影与位置关联

#### 3.5.1 沿架投影

每层每次尝试使用同一冻结参考：原点为 `O`，沿架向右单位向量为 `e`，朝货架的水平单位向量为 `n`，由入口姿态和货架朝向得到。右→左扫描仍使用同一向右坐标定义。

入口和终侧分别由 ArUco 同源深度得到水平点 `M`，参考平面为 `n·(P−M)=0`，只需保存标量 `q=n·(M−O)`；左扫和右扫都使用当次实际入口点。入口成功后冻结 `q` 与入口边界；终侧复查只补齐终侧边界，避免先前记录随参考面变化。

`on_survey_boxes` 先沿用源时间、帧、场景类别、分数和层 ROI 条件，只接收完整落在图像中的框，中心仍按既有 ROI 判定。由 `survey_pose` 得到图像源时刻相机光心 `C` 和姿态；用原图像素框中心 `(u, v)` 与缓存内参得到光学射线 `[(u−cx)/fx, (v−cy)/fy, 1]`，经固定相机旋转和源时刻底盘 yaw 得到水平分量 `r`。取交点系数 `λ = (q − n·(C−O))/(n·r)`，输出沿架位置 `s = e·(C−O) + λ(e·r)`；只采用 `n·r > 0` 且 `λ > 0` 的有限投影。

入口前有效二维帧仍可用于入口辅助观测；位置表从参考面建立后的新源帧开始写入。原外侧补移可覆盖入口贴边盒，补移收尾按既有规则清空临时计数并重置源时间屏障，保留本次确认的平面和入口边界。整层重扫重新采集入口标记并清空全部计数状态。

odom 缓存保存当前层的源时间和平面位姿，窗口长度为允许源龄的较大值与尾部结算期限之和；姿态由前后有效样本插值，yaw 走最短角。无法插值的框帧跳过，由覆盖逻辑处理缺口。

#### 3.5.2 位置关联与确认

每帧按沿架位置从小到大处理。对每个位置，在当前记录中寻找距离不超过 `match_distance_m` 的最近且本帧未使用的记录；等距时取位置较小者，位置相同则取先建立者。未找到时新建记录，新记录在本帧也视为已使用。

记录位置固定为首次有效观测；确认次数只按不同实测源帧累加，达到 `confirm_observations` 后饱和。缺帧时保留记录，Tracker 换 ID 仍可就近匹配。同一帧中每条记录最多接受一个框，避免把同帧两盒合并；重复源时间和重复帧不重复确认。当前规模下直接线性遍历记录，空间随本层候选数增长；计数函数只接收位置，不接收 Tracker ID，OCR 旁路仍独立读取 ID。

#### 3.5.3 左右边界、尾帧与覆盖

以左右标记停稳复查的同源深度点分别确定 `s_left` 和 `s_right`，各自一经确认即在当前 attempt 内有效。反向扫描也使用同一向右坐标和严格区间 `s_left < s < s_right`，只有满足确认次数且位于区间内的记录计入数量。暂计使用已知边界，终侧边界到达时重新计算归属；端点缺失或左右顺序错误则该层未完成。单次候选不加数，结算无需等待其补齐。

各路源时间分别有序，跨 Topic 不共用 `last_stamp`。新 attempt 使用新的源时间屏障；frame、内参或 odom 重置导致证据失配时，不拼接旧 attempt。有效空数组推进帧，不等于没有帧。

`coverage_gap` 必须同时满足严格大于条件：相邻有效二维源帧间隔 `Δt > max_frame_gap_sec`，且对应源时刻 odom 的平面位移 `hypot(Δx, Δy) > max_frame_gap_distance_m`。等于门限或只满足一个条件不触发；该门限与底盘位置容差 `search.position_tolerance_m` 分开。触发时只记录一次必要的 `Δt`/位移诊断，不逐帧输出。定位期命中时丢弃临时计数证据，完成定位停稳后重建；正式扫架/结算期命中时只记录一个 `count_error`，该原因不会因后续帧恢复而消除。

仍有有效硬件和 odom 时，即使尚未取得终侧深度，也可继续在原行程/期限内查码接近；取得深度后完成有限终端对齐，再进入重扫或记未完成。`count_error` 不写入会立即停止当前运动的全局 error，也不直接关闭底盘。硬件失效、取消或全局视觉故障仍沿原动作收尾。

终侧固定目标到达、停稳和新深度复查后，只在尚缺有效尾帧时继续接收；条件满足立即结算，`observation_timeout` 是上限而非固定驻留。已锁存 `coverage_gap` 的层直接进入重扫/未完成，不再等尾帧修复。晚到有效药盒框按源时刻位置投影到沿架参考。仅两端有效、覆盖有效、边界顺序正确并取得必要尾帧时提交数量，0 同样可成功；失败保留旧数量和旧盘点时间，记录本次未完成。

## 4. 配置与参数

`survey_config_file` 为启动只读路径，任务 YAML 位于 `ros2_ws/src/k1muse_manager/config/survey.yaml`；交付现场示例为 `config/survey.yaml`。仓库仍使用 schema 2，不新增层字段。模板示例：

```yaml
enabled: false
roi: [0.0, 0.0, 1.0, 1.0]
confirm_observations: 2
match_distance_m: null
max_frame_gap_sec: 1.0
max_frame_gap_distance_m: 0.02
sweep_speed_mps: 0.04
max_rescans: 0
edge_adjust_max_m: 0.03
distance_adjust_step_m: 0.03
distance_range_m: null
```

| 字段 | 约束与含义 |
| --- | --- |
| `enabled` | 是否启用盘点；当前交付 `config/survey.yaml` 为 `true`，包模板和默认模板为 `false` |
| `roi` | 0～1 的有序矩形 `[x1, y1, x2, y2]`，左右/上下严格有序；全图为模板，邻层入画时按真实视野收紧 |
| `confirm_observations` | 正整数，默认 2；同一位置需来自不同源帧的确认次数 |
| `match_distance_m` | 启用时必填的有限正数（米）；用于判断同盒位置关联与紧邻盒区分；交付配置为 0.02 m，需按实测复核 |
| `max_frame_gap_sec`、`max_frame_gap_distance_m` | 覆盖缺口判定的有限正数；模板 1.0 s / 0.02 m，交付配置为 0.5 s / 0.02 m |
| `sweep_speed_mps` | 扫架速度；默认 0.04 m/s，允许正值且不超过 0.20 m/s；为 `null` 时沿用原速度 |
| `max_rescans` | 仅 0 或 1；模板为 0，解析器缺省值为 1；重扫使用相同的扫架速度 |
| `edge_adjust_max_m`、`distance_adjust_step_m` | 有限非负米数；外侧修正和单次前后调距步长 |
| `distance_range_m` | `null` 或 `[min, max]`；填写时必须包含原观察距离，枚举现场允许的工作距离；调距不改变安装外参、层高、标记或保存配置 |

盘点复用的公共字段来自 `config/fetch*.yaml`，包括 `route.return_point`、`navigation.observation_distance_m`、`geometry`、`search` 的默认速度/容差、`qr` 的横向容差/最大行程/对齐期限/源帧年龄、`limits` 的观测源龄/观测期限/最短置信度/步进与导航期限。左右观察位使用仓库坐标公式，`q` 分别取对应侧 QR 的 `x_m`；初始 LIFT 行程为 `height_m − lift_zero_height_m`，范围沿硬件规则。

每层按 `levels[].drug` 归属库存，按同层 `fetch.class_id` 精确筛选 YOLO 标签；只有层标签未填时才读取旧现场文件显式设置的 `class_id`。有药名但两处均无标签时，该层标记 `class_id_unconfigured`，不写零库存。现场检查应在目标药旁放异类药盒，检查只统计目标药、切层后使用新标签，以及 OCR 开关和不匹配不影响计数或动作。

扫描段期限按本次速度 `v` 和左右标记间距 `W` 计算：`(W + 2 * edge_adjust_max_m) / v + 2 * observation_timeout`。该期限覆盖原 `search.timeout_sec`/`local_timeout_sec`；短修正仍使用原局部期限，重扫使用实际速度重新计算。端点定位使用原 QR 对齐期限；ARM、LIFT、Nav2 和短 RPC 保留各自真实期限与未决语义。

## 5. 验证状态与已知边界

- 当前实现已覆盖整仓/单药选择、逐架逐层扫描、左右端点深度、`ShelfCounter` 位置计数、覆盖缺口、有限重扫、层结果摘要和库存保存。`survey` 动作字段变化需要与 Manager、网页、语音和调试消费者配套部署。
- 盘点依赖现场标定：工作距离、扫描速度、`match_distance_m`、`confirm_observations`、ROI、左右标记深度、夹爪/药盒遮挡和货架相邻层入画条件。本规范只说明算法和接口；配置值本身不是所有货架的精度保证。
- 计数是一维位置关联：同一层内两个药盒在沿架位置上的距离若小于或等于匹配门限，可能被合并；若无法通过 ROI、工作距离或观测角度区分，不能仅靠增加确认次数解决。计数不要求药盒有深度，也不建立逐盒 3D 档案。
- 覆盖门限使用相邻有效源帧的时间差和底盘平面位移的严格“大于”条件；等于门限不触发。源帧间隔、源帧年龄和定位误差共同决定缺口判定，现场应记录实际可提交率、真值一致率、漏计与重计。
- 盘点允许不更新旧数量并继续处理剩余层；失败层保留旧值和最近盘点未完成状态，不因自动重扫覆盖已确认数量。OCR 在盘点中仅为旁路诊断，不影响计数、换层、保存和返航。
- 现场验证应覆盖双向扫描、空层、入口/终端贴边、紧邻两盒、短漏检、覆盖缺口、左右码缺失/冲突、取消、返航失败、单药多位置和未选中层的库存元数据保持；实车条件应与地图、模型、固件、内参和工作距离一并记录。
