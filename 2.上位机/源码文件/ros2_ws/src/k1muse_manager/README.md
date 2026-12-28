# k1muse_manager

`k1muse_manager` 是 K1Muse 的任务编排、语音意图与共享推理调度核心。Manager 维护一个活动业务任务（`TaskKind`：导航、取送、盘点、交付、补货），持有业务 Nav2 Goal，协调导航、感知许可、机械臂/升降动作、库存与药单结算；同时提供共享 AI 进程入口、语音命令节点与离线文件工具。

## 可执行程序与库

| 可执行程序 | 入口文件 | 职责 |
| --- | --- | --- |
| `task_manager_node` | `src/task_manager_main.cpp` | 任务编排节点 `task_manager` |
| `ai_inference` | `src/ai_inference_main.cpp` | 共享推理进程：装配 `voice_input`、`voice_command`、`yolo_detector` 与可选 `ocr_detector` |
| `voice_command` | `src/voice_command_main.cpp` | 语音意图节点（规则/云端/本地后端） |
| `voice_config` | `src/voice_config_main.cpp` | 离线读写意图配置/提示词的一次性工具 |
| `inventory_file` | `src/inventory_file_main.cpp` | 离线库存读写工具（与 Manager 共用 schema、文件锁与原子写） |

库目标：`k1muse_manager_node`（Manager 实现）、`k1muse_manager_voice_command`、`k1muse_manager_voice_intent`、`k1muse_manager_voice_local`、`k1muse_manager_voice_config`、`k1muse_manager_drug_catalog`。

## 源文件结构

| 文件/组 | 说明 |
| --- | --- |
| `src/task_manager_node.cpp`、`task_manager_runtime.cpp` | 节点初始化、任务受理、公共阶段切换、截止时间、失败与恢复 |
| `src/task_manager_control.cpp` | `inspect`、`preview`、`inventory_*`、`pause/next/continue`、`cancel`、`confirm_empty` 等控制操作 |
| `src/task_manager_restock.cpp`、`task_manager_restock_config.cpp`、`task_manager_restock_pick.cpp` | 补货配置加载、状态机、台面选盒、货架选位与放置 |
| `src/task_manager_slot_detection.cpp`、`task_manager_placement.cpp` | 补货台面/货架空位深度观测与放置命令 |
| `src/task_manager_ocr.cpp` | OCR 旁路登记、结果诊断与补货药名确认 |
| `src/task_manager_fetch.cpp`、`task_manager_grasp.cpp`、`task_manager_arm_lift.cpp`、`task_manager_arm_adjust.cpp` | 取送编排、正/顶抓序列、ARM/LIFT 回执与坐标纠偏 |
| `src/task_manager_delivery.cpp` | 平台交付（ArUco 对齐、顶放卸货、退回） |
| `src/task_manager_survey.cpp`、`task_manager_sweep.cpp`、`survey_counter.cpp` | 盘点任务、沿架扫描与一维位置计数 |
| `src/task_manager_marker_alignment.cpp`、`task_manager_target_alignment.cpp`、`task_manager_navigation.cpp`、`task_manager_motion.cpp` | 标记/目标对齐、Nav2 导航与局部运动 |
| `src/task_manager_vision.cpp`、`task_manager_vision_control.cpp`、`task_manager_wake.cpp` | 视觉观测配对、YOLO/CV/深度启停、唤醒夹爪反馈 |
| `src/inference_control.cpp`、`include/k1muse_manager/inference_control.hpp` | 推理许可状态机（`starting/preparing/idle/wake_wait/...`）与 work_id 校验 |
| `src/voice_intent.cpp`、`voice_cloud.cpp`、`voice_local.cpp`、`voice_command_node.cpp` | 意图解析、云端 HTTP/本地 llama 推理、语音命令节点 |
| `src/inventory_store.cpp`、`prescription_order.cpp` | 库存 JSON 持久化与药单管理 |
| `src/drug_catalog.cpp`、`warehouse_config.cpp`、`front_grasp_plan.cpp`、`top_grasp_plan.cpp` | 药品目录、仓库布局/坐标、正/顶抓计划 |
| `src/grasp_lift_ik.cpp` | SO-101 逆解与轨迹预检（仅 `test_grasp_plan` 使用，依赖仓库未包含的 `vendor/so101-ik`） |
| `scripts/task_debug.py` | 任务调试工具（见下文） |

## 提供的 ROS 接口

### Action 服务端

| Action | 文件 | 说明 |
| --- | --- | --- |
| `/k1muse/task/navigate` | `task_manager_node.cpp` | `NavigateToTask`：命名标点或地图位姿 |
| `/k1muse/task/fetch_drug` | `task_manager_fetch.cpp` | `FetchDrug`：多药清单取送（每药一层，总计≤3盒，含交付与返航） |
| `/k1muse/task/survey` | `task_manager_survey.cpp` | `SurveyWarehouse`：整仓或指定药品盘点 |

### 服务

| 服务 | 类型 | 说明 |
| --- | --- | --- |
| `/k1muse/task/control` | `WebRequest` | 调试与业务控制接口（见下表） |
| `/k1muse/task/navigation/control` | `WebRequest` | 导航上下文配置：`get_context`、`suspend`、`configure` |
| `/k1muse/task/cancel` | `std_srvs/Trigger` | 请求取消当前任务（终态仍以真实回执为准） |
| `/k1muse/task/inference/control` | `WebRequest` | 推理许可控制：`initialize`、`acquire`、`speech_done`、`asr_done`、`release`、`inject_text`、`recover_runtime` |

`/k1muse/task/control` 常用 `operation`：

- 任务启动：`start_restock`、`start_restock_placement`、`start_delivery`；
- 药单：`prescription_record`、`prescription_claim`、`prescription_list`、`prescription_clear_delivered`、`prescription_clear_all`、`prescription_mark_picked`；
- 库存：`inventory_get`、`inventory_set`；
- 调试/恢复：`inspect`、`preview`、`reload`、`confirm_empty`、`breakpoints`、`cancel`、`pause`、`next`、`continue`、`recover_lower`、`recover_upper`。

### 话题

| 方向 | 话题 | 说明 |
| --- | --- | --- |
| 订阅 | `/k1muse/arm/status`、`/k1muse/lift/status`、`/k1muse/chassis/status` | 硬件状态与终态 |
| 订阅 | `/odom` | 底盘里程计 |
| 订阅 | `/k1muse/perception/detections`、`/k1muse/perception/arm_targets` | 2D 检测框与 `arm_base` 空间目标 |
| 订阅 | `/k1muse/perception/cv/observations`、`/k1muse/perception/qr_depth/points` | ArUco/扫码与标记深度 |
| 订阅 | `/k1muse/perception/ocr/observations` | OCR version=2 观测结果 |
| 发布 | `/k1muse/task/cmd_vel` | 局部运动速度指令（独立于 `/cmd_vel`，由 web_operator 交接） |
| 发布 | `/k1muse/perception/qr_depth/requests`、`/k1muse/perception/yolo/set_enabled` 等 | 感知控制请求 |
| 发布 | `/k1muse/task/ocr` | 任务 OCR 诊断摘要 |
| 发布 | `/k1muse/task/inference/status` | 推理许可状态快照（Reliable + Transient Local） |
| 发布 | `/k1muse/voice/intent/status`、`/k1muse/voice/transcript` | 意图状态与转写 |

## 任务阶段与状态机

核心阶段枚举（`include/k1muse_manager/task_manager_node_impl.hpp`）：

- 取送：`Prepare → ToShelf → Lift → Scan → Detect → Align → Grasp → Exit → Withdraw → NextTarget → TargetEntry → Return → Finish`（可进入 `ArmAdjust`、`Recover`）
- 交付：`DeliveryNavigate → DeliveryLocate → DeliveryAlign → DeliveryUnload → DeliveryReady → DeliveryWithdraw → Return → Finish`
- 补货：`RestockPlatform → RestockAlign → RestockObserve → RestockPick → RestockOcrConfirm → Grasp → RestockPlatformReset → RestockSelect → RestockShelf → RestockAlign → RestockObserve → RestockApproach → RestockInward → RestockPlace → RestockWithdraw → RestockConfirm → ... → Return → Finish`
- 盘点：`SurveyPhase` 内部状态（`Prepare/NextLayer/ToShelf/Lift/LocateStart/ObserveStart/Sweep/SettleEnd/Finalize/Recovery/Return/Finish`）

补货流程摘要：

1. 到取药台 ArUco 对齐并观察台面，用 YOLO 框、深度与 `restock.yolo_drug_map`（或 `drug_override`）选择目标与候选药名；
2. 对中并停稳后进入 `RestockPick`；启用 OCR 时登记 OCR 观察并进入 `RestockOcrConfirm`；
3. OCR 结果确认/纠正药名后执行正抓（优先左/右托盘再手持），回到观察位继续选下一盒；
4. 满载或确认空台后上架：货架层对齐、深度选空位、正放、退回观察位并确认落点；
5. 按载位与库存结算，末批空台/满架退回按规则返航或回取药台。

### 补货 OCR 药名确认

`task_manager_restock_pick.cpp` 选中目标后设置 `RestockRun::confirm`：

```text
RestockPick ──enable_ocr=false──────────────▶ restock_plan_pick (YOLO标签/覆写)
      │
      └─enable_ocr=true → observe_ocr(携带目标药名关键词) → RestockOcrConfirm
                 │ 终态完成/不可用/超时(limits.observation_timeout_sec)
                 ▼
        matched → ocr_confirmed（按预期药名）
        唯一识别到另一已标定药名 → ocr_corrected（按 OCR 读取药名）
        未确认/文字冲突/不可用/超时 → 回退 YOLO 标签或配置覆写
                 ▼
        restock_plan_pick → Grasp → ...
```

- `observe_ocr()`（`task_manager_ocr.cpp`）对补货目标传入 `mode=restock`、`expected_drug`、`target_id`、`after_stamp_ns` 与药品目录 `ocr_keywords`；OCR 引擎命中预期词可提前结束。
- `on_ocr()` 只在 `status=completed|unavailable` 的终态修改 `confirm`；确认后的药名写入 `r.drug`，抓取完成后登记到实际载位 `cargo_drugs_[]`，用于后续同名库位选择与放置。
- `restock_status()` 新增输出：`drug_source`（`yolo_map/override/ocr_confirmed/ocr_corrected`）与 `ocr_confirmation`（`enabled/diagnosis/target_id/expected_drug/confirmed_drug/source`）。网页仓库管理页显示药名来源。
- OCR 未启用或不可用时行为与原 YOLO 标签映射流程一致；该确认机制的正确性需在板端实景复测。

## 共享推理与语音意图

- `ai_inference_main.cpp` 按参数创建 `voice_input`、`voice_command`、`yolo_detector`、可选 `ocr_detector`；单个 `SingleThreadedExecutor`，各模型保留独立工作线程；启用 OCR 时设置 `cv::setNumThreads(1)` 并覆盖 YOLO 为 3 线程/CPU1-3。
- `InferenceControl` 以 `work_id` 串联 prepare/acquire/release，维护语音事务、视觉许可、业务暂停与恢复；状态快照发布到 `/k1muse/task/inference/status`。
- `voice_command_node.cpp`：
  - 输入来自 `/k1muse/voice/transcript`（真实或模拟 KWS/注入文本）；
  - 规则模式匹配单药取药、盘点、取消等固定指令与药单固定口令（`领取药单 <单号>，手机尾号 <4位>`）；
  - 云端/本地 LLM 输出紧凑 JSON：`fetch/survey/restock/unknown`，云端另支持 `prescription_claim`；解析后按药品目录规范化药名并派发 Action/服务；
  - `voice_command.launch.py` 单独启动时默认读取 `config/` 下的 `voice_intent.yaml`、`cloud_api.yaml`、`cloud_prompt.yaml`、`local_llm.yaml`、`local_prompt.yaml`。
- 本地意图（`voice_local.cpp`）使用 SpaceMIT llama.cpp 与约束 JSON grammar（`voice_intent_schema()`），已支持 `fetch/survey/restock/unknown`；云端与本地提示词见仓库 `config/cloud_prompt.yaml`、`config/local_prompt.yaml`。

## 配置与调试工具

| 配置（随包模板） | 说明 |
| --- | --- |
| `config/fetch.default.yaml` | 取送/交付/补货任务配置模板（默认关闭）；现场使用仓库 `config/fetch.yaml` 或 `fetch-restock.yaml` |
| `config/survey.yaml` | 盘点模板（默认关闭） |
| `config/drug_catalog.default.yaml` | 药名、别名与 OCR 关键词默认目录 |
| `config/task_points.yaml` | 命名标点模板 |
| `config/voice_command.yaml` | 唤醒词/导航词/取消词 |

`fetch.yaml`/`fetch-restock.yaml` 的主要段：`search`、`approach`、`framing`、`limits`、`grasp`（front/top）、`navigation`、`qr`、`delivery`、`restock`（`yolo_drug_map`、`platform`、`layers`、`depth`、`placement_profile`、`placement_margin_m`）。模型/地图/OCR 资源路径均相对于上位机源码根目录（`2.上位机/源码文件/`）。

`scripts/task_debug.py` 通过 `/k1muse/task/control` 与 Action 做调试，支持 `inspect`、`preview`、`reload`、`confirm_empty`、`pause`、`next`、`continue`、`cancel`、`breakpoints`、`fetch`、`survey`、`delivery`、`inventory_get`、`inventory_set`；只读 `inspect` 可直接使用，`fetch/survey` 会提交真实业务任务。

## 构建、依赖与测试

- 依赖：ROS 2 Humble、`rclcpp`/`rclcpp_action`、`yaml-cpp`、`nlohmann_json`、`libcurl`、`k1muse_interfaces`、`k1muse_perception`（OCR 文本工具）、`k1muse_voice` 及 nav2/geometry/vision 消息。
- 完整 `k1muse_manager_node` 编译需要 `ros2_ws/src/k1muse_manager/vendor/spacemit-llama-0.2.2/` 公共头（已包含）与目标侧 llama/ggml/common SDK；本地意图缺失时 CMake 在非 RISC-V 主机仅告警。
- `vendor/so101-ik/` 为现场固件对应的 SO-101 逆解/标定文件，展示仓库未包含；`test_grasp_plan` 在该目录缺失时自动跳过。
- 运行 `colcon build --packages-select k1muse_manager`；单测覆盖目录 `test/`（如 `test_ocr_diagnostics`、`test_fetch_task`、`test_survey_task`、`test_voice_intent`、`test_voice_command`、`test_voice_cloud_node`、`test_inference_control` 等；测试夹具 `test/data/` 为合成数据）。
- 主机端可先 `source /opt/ros/humble/setup.bash` 后按需构建；目标侧构建依赖 SpaceMIT SDK/RVV OpenCV 与 NPU/EP 库。
