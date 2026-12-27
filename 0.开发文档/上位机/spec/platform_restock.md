# 取药平台回收与补货规范

## 概述

平台回收补货用于将取药平台上的剩余药盒按药名回收到货架。机器人从保存的原点出发，先到取药平台逐盒识别并抓取，每批最多携带三盒，再按药名放置到对应货架层；常规补货在本批上架完成后根据台面余量决定继续下一批或返航，出现满架或其他无法上架的退回时，在本批处理后返航结束整单，台面余盒留给下一单。同药名可以有多盒，任务不需要事先输入总数。

补货在选中目标后，可使用 OCR 在抓取前确认或纠正药名；OCR 结果作为目标库位和库存结算药名，不改变抓取、放置动作的终态判定和库存结算规则。补货复用 `config/fetch-restock.yaml`、现有取药平台与货架标定、InventoryStore 和既有机械臂/升降/导航接口。

## 1. 功能与范围

| 项目 | 规定 |
| --- | --- |
| 任务入口 | `/k1muse/task/control` 的 `WebRequest`：`start_restock`（空参数）或 `start_restock_placement`（指定架层和左右托盘药名） |
| 任务范围 | 常规补货从取药台逐盒取盒、按药名上架、返回原点；任务无需输入药盒总数，单批最多三盒 |
| 任务状态 | `running`、`succeeded`、`failed`、`canceled`；`return_status` 为 `not_started`、`running`、`succeeded`、`failed` 或 `canceled` |
| 台面余量 | `platform_remaining` 取 `present`、`empty`、`unknown` 或 `no_target` |
| 任务归属 | Manager 负责导航、阶段推进、动作分派、目标选择和结算；STM32 的 ARM/LIFT Action 提供动作结果；`web_operator` 发布最终速度；感知层提供目标与深度；InventoryStore 保存库存 |
| 药名来源 | 初始候选来自 `yolo_drug_map` 或 `drug_override`；启用 OCR 后最终来源可为 `ocr_confirmed` 或 `ocr_corrected`，否则回退初始来源 |
| 不包含 | 不实现自动寻找未知药盒、不进行搬运中整理、不提供多任务队列，也不将库存保存失败当作物理放置失败 |

补货的货架坐标、点位与 ArUco 标记分别由[仓库规范](warehouse.md)和[标记规范](aruco.md)定义；库存修改规则见[数量规范](inventory.md)；OCR 文本和确认逻辑见[OCR 规范](ocr.md)。

## 2. 实现结构

### 2.1 源码组织

| 位置 | 职责 |
| --- | --- |
| `ros2_ws/src/k1muse_manager/src/task_manager_restock.cpp` | 补货入口、准入、阶段状态机、任务结果和完成收尾 |
| `src/task_manager_restock_config.cpp` | 解析 `restock` 配置，结合已加载仓库生成可用架层、放置带、升降目标和几何校验 |
| `src/task_manager_restock_pick.cpp` | 平台目标选择、横向对中、OCR 登记与 `RestockOcrConfirm`、抓取计划准备 |
| `src/task_manager_slot_detection.cpp`、`task_manager_placement.cpp` | 台面/货架深度观测、空位搜索、放置命令与落点确认 |
| `ros2_ws/src/k1muse_perception/src/depth_restock.cpp`、`depth_fusion_node.cpp` | 处理 `sample_restock` 局部深度请求：台面余量、货架空位和放置确认 |
| `ros2_ws/src/k1muse_perception/src/ocr_node.cpp`、`ros2_ws/src/k1muse_manager/src/task_manager_ocr.cpp` | 补货目标的 OCR 截图、识别结果和药名确认/纠正 |
| `ros2_ws/src/k1muse_manager/src/task_manager_navigation.cpp`、`task_manager_motion.cpp`、`task_manager_arm_lift.cpp` | 复用导航、局部运动、升降与 ARM 回执交接 |
| `ros2_ws/src/k1muse_manager/src/inventory_store.cpp` | `apply_restock_inventory_delta()` 与库存保存 |
| `ros2_ws/src/k1muse_web/src/web_operator.cpp`、`apps/k1muse_web/src/warehouse.ts` | 网页 `start_restock`、状态查询、取消和药名来源展示 |

### 2.2 主要阶段

```text
RestockPlatform → RestockAlign → RestockObserve → RestockPick
  → [RestockOcrConfirm] → Grasp → RestockPlatformReset
  → RestockSelect → RestockShelf → RestockAlign → RestockObserve
  → RestockApproach → RestockInward → RestockPlace → RestockWithdraw
  → RestockConfirm → RestockSelect / RestockPlatform / Return → Finish
```

方括号中的 `RestockOcrConfirm` 仅在启用 OCR 且选中目标后 OCR 请求仍处于等待状态时进入；未启用 OCR 或请求已同步失败时直接进入抓取规划。每个阶段均沿用 `Active` 的 `Pending`、操作序号、导航/局部运动门和真实回执；不建立第二套动作队列或独立状态机。

## 3. 关键行为与接口

### 3.1 入口、准入与状态

`start_restock` 的 `arguments` 必须为空对象。受理要求如下：

- 无活动任务、无预受理目标和恢复中的恢复流程；补货配置无错误且 `restock.enabled=true`；仓库上下文、地图和回程点有效。
- 交付配置可用，且 `delivery.enabled=true`；启动使用已标定的正抓 profile（`grasp.mode: front`），具备相机外参和交付平台配置。
- 当前硬件运动未禁止、ARM/LIFT 就绪且在途空闲、底盘已停稳；三处载位为空，扩展固件手持状态为空；导航、速度门、ARM、LIFT、YOLO 和深度服务均可用。
- 补货标签映射或显式单药覆写有效，至少有一个已标定的目标架层。

`start_restock_placement` 用于货架放置测试，参数为 `{shelf_id, layer, left_drug, right_drug}`，要求左右托盘药名均等于该架层药品。该模式只执行货架放置、退回观察位和确认，不启动取药台取盒、跨架导航或返航，也不更新正式库存；入口仍使用 `inspect.restock` 和任务 ID。网页 `start_restock` 受理后返回 `task_id`，不等待整项完成；进度由 Manager 的 `inspect.restock` 返回。

`restock_status()` 主要字段：

| 字段 | 含义 |
| --- | --- |
| `status`、`phase`、`batch` | 任务状态、当前阶段和批次号；失败时 `reason` 给出原因 |
| `platform_remaining` | 最近一次台面观察结果：`present`（有余盒）、`empty`（已清空）、`unknown`（证据不足）或 `no_target`（观察窗口内无下一目标） |
| `identification_source` | 初始候选来源：`yolo_map` 或 `override` |
| `drug_source` | 最终药名来源：`yolo_map`、`override`、`ocr_confirmed` 或 `ocr_corrected` |
| `ocr_confirmation` | `{enabled, diagnosis, target_id, expected_drug, confirmed_drug, source}`；未启用时 `diagnosis=disabled`，超时时 `diagnosis=timeout` |
| `target` | 当前目标架层 `{shelf_id, layer, drug}` 或 `null` |
| `picked_quantity`、`shelved_quantity`、`returned_quantity` | 已取、已上架和已退回数量 |
| `unplaced_drugs` | 未上架药品及原因：`full`（确认无空位）或 `unconfirmed`（无法确认空位） |
| `return_status` | 返航状态：`not_started`、`running`、`succeeded`、`failed` 或 `canceled` |
| `released_unconfirmed` | 已释放但落点未确认的放置记录 |
| `inventory_update`、`inventory_persisted` | 按架层记录的库存结算结果及当前保存状态 |

### 3.2 平台观察、目标选择与 OCR 确认

1. **台面观测**：到达取药平台后，机器人按交付平台点位对齐，并在 `delivery.search_height` 与升降零位计算的高度观察台面。`RestockObserve` 复用 `arm_targets`、RGB 和台面深度；看到台面范围内药盒或深度占用记为 `present`，标定区域完整覆盖且测到裸台面记为 `empty`，被夹爪/药盒遮挡、缺深度或关键区域未入画记为 `unknown`。还有空载位、主视角证据不足且配置了补充位时，可前往补充观察位再观察一次。
2. **候选选择**：`restock_pick()` 在停稳后使用越过时间屏障的新鲜 `arm_targets`，以 `pick_area_m` 和 `surface_z_m` 过滤框中心，跳过已尝试目标；配置 `drug_override` 时统一使用该药名，否则按 `yolo_drug_map` 映射 `hypothesis.class_id`。未映射但仍处于台面区域的框仍被视为台面有药，继续寻找其他已映射目标。选中目标后先做基于深度和相机外参的横向对中，再记录抓取 TCP。
3. **OCR 确认**：启用 OCR 时，Manager 在 `restock_pick()` 完成目标对中后调用 `observe_ocr()`，以 `mode=restock` 传入 `expected_drug`、该目标的 `target_id`、停稳源时间下界 `after_stamp_ns` 和药品目录的 `ocr_keywords`。OCR 只使用源时间晚于该下界的同 ID RGB 框。请求仍等待时进入 `RestockOcrConfirm`，截止时间取 `limits.observation_timeout_sec`；OCR 结果或超时后进入 `restock_plan_pick()`。
   - `matched` 且预期药名已标定：确认预期药名，`source=ocr_confirmed`。
   - 唯一识别到另一种已标定的药名：按 OCR 药名修正，来源为 `ocr_corrected`（若与预期相同则为 `ocr_confirmed`）。
   - 未确认、文字冲突、OCR 不可用或错误：保留 `expected_drug`，来源保持 `yolo_map` 或 `override`。
   - 等待超时：`diagnosis=timeout`，保留 `expected_drug` 与原来源，直接继续抓取规划。
4. **抓取与载位**：`restock_plan_pick()` 按当前载位优先顺序选择目标槽位（左托盘、右托盘、手持），发送正抓序列；抓取成功后把最终药名写入对应 `cargo_drugs[]`。抓取完成后收拢机械臂并回到已保存的 ArUco 观察点，释放视觉后继续观察台面或进入上架。
5. **台面结束**：本批满载时直接上架；未满载时继续寻找下一盒。确认空台或本次观察窗口结束仍未选出下一盒时，若已载药则先完成本批上架再返航；空载则直接返航。台面深度提示有占用但未找到可映射目标时，可保留为线索并以本次可用目标结束，不将其当作成功盘点。

### 3.3 货架选位、放置与确认

货架坐标以层板前沿为 `y=0`，`x` 沿货架向右，`y` 指向架内，`z` 向上。补货在启动时根据加载仓库、公共放置配置和每层标定的 `front_edge_y_m` 生成目标层参数；每层先升到观察高度，按同源 ArUco 深度确定码面并应用前沿偏移。观测位、跟随移动和放置使用相同的架层参考；换层或换架重新对齐。

- **上架选择**：`RestockSelect` 优先处理手中药盒及其同层余盒，再按实际载位选择可上架药品（载位顺序为手持、左、右）。同一药品按 `layers` 配置顺序尝试可用架层；当前层视野用完仍无可用位时向右扩展，超过右边界后继续下一层。某药所有配置架层均确认无空位时记为 `full`；仍有未覆盖空间或深度证据不足时记为 `unconfirmed`，该药剩余载位留作退回，继续处理其他在车药品。
- **空位搜索**：`RestockApproach` 先把底盘对准观察位；`RestockInward` 按标定的 `place_base_distance` 与升降行程前进到放置位置；到达后发送对应载位的正放命令。货架选位逐列读取停稳后的对齐深度，前部有效回波提供空闲证据，障碍切断可放区间，缺测或出画为未知。搜索从当前沿架位置起的第一个连续可用窗口开始，窗口宽度为实际盒宽与两侧 `placement_margin_m` 之和；确认一盒后，下一次搜索起点推进到当前落点中心加半个盒宽和单侧余量。
- **放置动作**：Manager 按手持、右托盘、左托盘分别发送正放命令（front place 命令号分别为 19、21、20；顶放命令号为 16、18、17，沿用现有动作表）。正放共用段为正抓准备位、目标前一 70 mm、上方 5 mm、沿 +X 直送、慢降 5 mm、张爪、300 ms 稳定、沿 −X 水平退出 70 mm、回到准备位；正放 roll=π/2、pitch=0，货架松爪角度由 `front_place.open` 指定（当前为 1.1 rad）。动作完成于公共 Carry 位；手持正放需配对释放事件，托盘正放需配对夹取和释放事件，扩展固件在空爪收尾后返回空闲。
- **退回与确认**：`RestockWithdraw` 返回记录的观察位，`RestockConfirm` 用新深度检查目标盒体范围内的前部和上部回波；回波须在预期盒体范围内且高出层板，命中足够横向列后确认上架；无法确认时保留释放事实并记录 `released_unconfirmed`。每盒确认后按当前架层只结算一次库存。
- **退回流程**：夹爪持有待退盒且仍有可放的托盘药盒时，先返回取药平台仅卸夹爪，再继续上架其余可放盒；随后按各托盘药名和交付平台落点退回剩余药盒。所有载位清空后返回原点。发生退回时，本次补货在本批处理后结束整单，台面余盒留给下一单。

补货正抓的前进余量以 ArUco 对齐后保存的码面和方向为准，结合当前 odom、相机安装偏移和 `min_camera_to_marker_m` 计算；单段调位受 `approach.max_step_m` 限制，后退受 `delivery.retreat_distance_m` 限制。取盒前夹爪为空，抓取使用正抓序列，取盒完成后回到保存的 ArUco 观察点再找下一盒。

### 3.4 局部深度服务

复用 `/k1muse/perception/depth/control` 的 `WebRequest`，新增 `sample_restock` 操作；Manager 每个停稳观测只登记一次，图像保留在深度节点。请求包含 `request_id`、`purpose`（`platform`、`shelf_slot` 或 `shelf_confirm`）、`after_stamp_ns`、`work_from_optical` 的平移与四元数、选位边界或 `support_y_m` 等。深度节点只消费源时间越过下界且内参有效的首帧，返回 `source_stamp_ns` 和 `state`：台面为 `present/empty/unknown`，货架选位为 `usable/no_slot/unknown`（可用时附 `x_m` 和 `unknown_before_slot`），放置确认为 `confirmed/unknown`；解析或执行失败沿原 `error` 返回。深度节点至多保存一个未完成请求，关闭会话时清理；Manager 仅消费当前匹配操作的响应。

### 3.5 库存、失败与取消

| 结果 | 处理与记录 |
| --- | --- |
| 确认上架 | 按当前放置操作调用 `apply_restock_inventory_delta()`，对应当前架层只结算一次；已知数量加 1、来源 `restock`；未知数量保持未知并提示待核对 |
| 台面无下一盒 | 观察窗口结束时已有越过停稳屏障的新鲜抓点帧且始终未选出目标，记 `no_target`；已载药时先完成本批再返航，空载时直接返航 |
| 台面未收到有效观测 | 已载药时先上架本批再回平台复查；空载且无法完成观察时以 `restock_platform_review` 失败 |
| 架层无空位 | 同药按配置顺序检查架层；单层无可用位继续下一层；所有层无可用位且确认覆盖记 `full`，存在未覆盖或证据不足记 `unconfirmed`；不能确认不记为满架 |
| ARM 失败或释放未确认 | 执行前坐标拒绝保留原载物，换位后最多补发一次；部分执行按回执维护实际或未知载位；确认已释放但落点不可见时保留释放事实并结束供核对 |
| 取消或返航失败 | 复用内部业务取消和原速度交接；未决 ARM/LIFT 由原回执收尾；保留已确认放置、库存和实际或未知载位，不自动回滚 |

库存在线入口与离线入口共用 `InventoryStore`；补货取盒只更新车上载位，上架确认才修改库存。全流程不新增数据库、动作前事务、后台重试或掉电恢复机制。

## 4. 配置与参数

补货配置位于取药任务 YAML 的 `restock` 段。管理器随包模板 `ros2_ws/src/k1muse_manager/config/fetch.default.yaml` 默认关闭补货，现场配置使用 `config/fetch-restock.yaml` 并设置 `enabled: true`。配置在启动时读取，修改后需重启 Manager。

| 字段 | 默认/当前示例 | 含义 |
| --- | --- | --- |
| `enabled` | 模板 `false`；`config/fetch-restock.yaml` 为 `true` | 是否启用补货 |
| `alignment_tolerance_m`、`alignment_yaw_tolerance_rad` | 0.02 m、0.08 rad | 取药台/货架 ArUco 停稳复测的平面合成误差和朝向误差上限；未达标继续调整 |
| `yolo_drug_map` | `amoxilin: 阿莫西林`、`buluofen: 布洛芬胶囊`、`jiujing: 酒精`、`ganmaoling: 感冒灵颗粒` | YOLO `class_id` 到仓库规范药名的候选映射；每个药品须有盒型和可上架层 |
| `drug_override` | 空字符串 | 可选单药覆写；设置后所有选中目标按该药名处理，但仍须有对应标定 |
| `platform.pick_area_m` | `[-0.25, 0.25, -0.3, 0.0]` | 窗口工位坐标下的台面抓取区域 `[x_min, x_max, y_min, y_max]`，单位米 |
| `platform.surface_z_m` | `-0.03` | 台面高程，单位米；窗口抓取偏移使用 `grasp.front.surface_to_tcp_xyz` |
| `platform.min_camera_to_marker_m` | 缺省为 `delivery.camera_distance_m` | 相机光心到平台码面的最小法向距离，需大于 0 且不超过交付对齐距离 |
| `platform.extra_view_x_m` | 可选 | 主观察位无法确认台面余量时的补充沿窗横向坐标，绝对值不超过 0.5 m |
| `platform.grasp_lift_margin_m` | `0.003` | 平台正抓升降余量，单位米 |
| `placement_profile.size_m` | `[0.05, 0.05, 0.05]` | 公共盒型尺寸 `[横宽, 进深, 高]`，单位米；四类贴标 5 cm 方盒共用 |
| `placement_profile.release_tcp_offset_m` | `[0, 0, 0.025]` | 盒底中心到释放 TCP 的三轴偏移，单位米 |
| `placement_profile.side_margin_m` | `0.05` | 从网页模型左右码横坐标向内留出的距离，用于推导前排放置带 |
| `placement_profile.observe_lift_offset_m`、`place_lift_offset_m` | `0.06`、`-0.025` | 相对层板升降基准的观察/放置偏移；基准为层高减升降零位安装高度 |
| `placement_profile.release_y_m`、`place_base_distance_m` | `0.035`、`0.405406` | 盒底中心至实际层板前沿的进深，以及放置时底盘参考点到实际前沿的距离 |
| `layers[].shelf_id`、`layer`、`front_edge_y_m` | 当前配置含 A/1、A/2、B/1、B/2，均为 `0.0` | 现场确认可正放的架层及码面到实际前沿的法向偏移；缺少公共配置时必填 |
| `layers[].band_x_m`、`release_y_m`、`place_base_distance_m`、`reference_y_m`、`observe_lift_offset_m`、`place_lift_offset_m` | 可按层覆盖 | 逐层覆盖放置带、进深、距离、参考面和升降偏移；缺省时使用公共配置 |
| `depth.cell_m`、`evidence_margin_m`、`placement_margin_m` | `0.01`、`0.01`、`0.04` | 深度采样分辨率、测量容差与单侧放置空间余量，单位米 |
| `placement_test` | 可选 | 指定 `{shelf_id, layer}` 的货架放置测试入口；需与启动参数 `start_at_restock_shelf_loaded` 同时配置 |

配置加载时校验尺寸、边界、层与药名引用、升降范围、放置带、释放进深和底盘距离；任一必需药名没有已标定层时拒绝该配置。未提供 `placement_profile` 的旧配置会继续读取逐药 `boxes` 和逐层绝对标定字段。Web 配置模板与字段定义以 `ros2_ws/src/k1muse_web/config/web.yaml`、`config/fetch-restock.yaml` 为准。

以 A/2 层为例，层高 0.600 m、升降零位 0.222 m 时，放置带为 `[0.05, 0.45]` m，观察升降 0.438 m、放置升降 0.353 m；按臂安装偏移，名义释放 `X = 0.405406 + 0.035 − 0.030406 = 0.410` m，`Z = 0.025 − (−0.025) = 0.050` m；水平段起点 `X = 0.340` m，盒体最内侧距前沿 10 mm。更换物理货架或标记位置后，应按实测偏移重新登记。

## 5. 验证状态与已知边界

- 当前源码已接入平台取盒、单手/左右托盘载位、货架单排选位、正放、落点确认、退回、库存增量和 OCR 抓取前确认。货架放置另提供 `start_restock_placement` 测试入口，不改变正式补货的库存和返航规则。
- 补货能力依赖现场标定：平台抓取区域与高程、交付平台点位/ArUco、层高、左右码、前沿偏移、放置带、释放 TCP、升降行程、深度容差和夹爪净空均需按实际机械结构复核。软件配置通过不代表实物可达。
- 当前选位仅投影前排单层盒体与夹爪空间，要求连续可放窗口；遮挡、缺深度、出画和未覆盖区域按未知处理，不能将未知空间直接判为满架或空位。台面余量判断也受视野和深度质量限制。
- OCR 抓取前确认在启用 OCR 且请求进入等待时增加 `RestockOcrConfirm` 等待；OCR 结果可能纠正药名并改变目标架层。OCR 不可用、未确认、文字冲突或超时会回退原 YOLO/覆写来源，抓取与放置是否继续取决于业务动作本身。
- 现场验证应覆盖：台面有药/空台/未知观察、正抓与左右托盘载位、同层连续放置、跨层和跨架、满架/无空位退回、落点未确认、OCR 确认/纠正/回退、库存已知/未知增量，以及取消或返航失败时的实际载物保留。
