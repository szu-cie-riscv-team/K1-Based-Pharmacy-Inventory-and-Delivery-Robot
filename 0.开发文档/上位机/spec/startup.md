# 启动、联合准备与位姿交接规范

## 概述

K1Muse 使用统一启动入口 `ros2_ws/src/k1muse_web/launch/robot.launch.py` 拉起网页服务、相机、深度与坐标变换、共享 AI 推理进程、可选 CV、TaskManager 和一次性准备节点 `startup_prepare`。准备节点负责在已有地图和已同步仓库的前提下，完成控制会话、导航模式切换、起点定位、空载确认、业务准入检查和推理就绪确认，并打印 `ROBOT READY`。准备阶段不自动提交取药、盘点或补货任务。

启动还定义两类受控起点：机器人位于地图保存的建图起点且空载确认（`start_at_origin_empty`），以及机器人已面向指定补货架层、左右托盘已装载对应药盒的货架放置测试模式（`start_at_restock_shelf_loaded`）。两类起点互斥，均需要显式启动旗标，不能由助手自行推断。

## 1. 功能与范围

- **普通启动**：完成一次混合准备，分别检查盘点（survey）和取药（fetch）是否可用，输出至少一项可用业务的 READY 信息；不关闭另一项业务，不因某一项不可用而跳过其原有用途。
- **货架放置测试启动**：在 `start_at_restock_shelf_loaded=true` 且取药 YAML 含 `restock.placement_test` 时，保留当前里程计，以 `restock_test_pose` 设置初始位姿，进入货架放置测试就绪状态；不重置里程计、不读取点名、不执行待机闭夹或空载确认，也不提交补货命令。
- **任务/待机姿态交接**：启动时不主动发送 `MOVE_POSE` 到 ready，保持固件上电默认姿态；任务准备和运输使用 Carry 或配置中的运输位姿；正常空载结束使用 `task_standby HOME`；失败或取消保留原持物和恢复语义。
- **启动准备边界**：只支持保存起点和货架放置测试两种受限入口，不扩展为任意位置或任意抓法初始化器；准备成功不保证后续目标视觉、导航或抓取标定有效。

## 2. 实现结构

### 2.1 启动文件与组件

| 位置 | 职责 |
| --- | --- |
| `ros2_ws/src/k1muse_web/launch/robot.launch.py` | 声明 launch 参数、检查必需文件与起点旗标，包含 web、camera、depth、target_transform、ai、可选 cv 和 `startup_prepare` |
| `ros2_ws/src/k1muse_web/launch/robot_no_voice.launch.py` | 兼容入口，仅包含统一 launch 并固定 `enable_voice=false`、`voice_backend=config`，不维护第二套逻辑 |
| `ros2_ws/src/k1muse_bringup/launch/ai.launch.py` | 启动一个 `task_manager_node` 和一个固定 `ai_inference` 进程；装配 voice_input、voice_command、YOLO 和可选 OCR |
| `ros2_ws/src/k1muse_bringup/k1muse_bringup/startup_prepare.py` | 一次性准备节点 `Preparation`：RPC、操作查询、硬件状态订阅、起点/定位/空载确认、READY 输出和退出清理 |
| `ros2_ws/src/k1muse_communication/src/stm32_communication_node.cpp` | 提供 `/k1muse/chassis/reset_odometry`，按请求发送串口清零命令 |
| `ros2_ws/src/k1muse_manager/src/task_manager_control.cpp`、`task_manager_fetch.cpp`、`task_manager_restock_config.cpp` | `inspect`、`confirm_empty`、取药准入和补货的 `restock_test_pose` |
| `ros2_ws/src/k1muse_bringup/config/*.yaml`、`config/*.yaml` | 相机、深度、YOLO、OCR、导航、语音和任务配置；现场入口通常从仓库 `config/` 传入 |

`robot.launch.py` 组合 depth 和 target_transform，并给 `ai.launch.py` 传入 `enable_fetch_perception=false`，避免重复拉起深度/视觉组件。AI 固定 `enable_yolo=true`；OCR 由 `enable_ocr` 控制；语音按 `enable_voice` 创建；CV 在满足“取药需要实体码或盘点启用或交付启用”时只包含一次。通信、原始里程计、雷达和 Nav2 仍由网页模式接口按需启动，不在该 launch 中重复启动。

### 2.2 助手使用的接口

| 接口 | 用途 |
| --- | --- |
| `/k1muse/web/request` `WebRequest` | 会话、模式切换、地图列表、点位、初始位姿、操作查询和释放控制 |
| `/k1muse/task/control` `WebRequest` | `inspect`、`confirm_empty` |
| `/k1muse/web/navigation/control` `WebRequest` | 设置导航计算模式（正常准备后进入 `parked`） |
| `/k1muse/chassis/reset_odometry` `std_srvs/Trigger` | 请求串口 owner 写出清零命令 |
| `/k1muse/arm/command` `ArmCommand` Action | 扩展固件启动 HOME 或待机空夹闭合 |
| `/k1muse/arm/status`、`/k1muse/lift/status`、`/odom` | 小型反馈，助手按 SensorData QoS 接收 |
| `/k1muse/task/inference/status`、可选 `/k1muse/voice/intent/status` | String JSON 状态订阅（TransientLocal，depth=1） |

## 3. 关键行为与接口

### 3.1 起点模式与启动校验

- `start_at_origin_empty` 和 `start_at_restock_shelf_loaded` 必须显式设为 `true` 且互斥；两者都为 `false` 或同时为 `true` 时 launch 拒绝启动。
- `start_at_origin_empty=true` 要求操作者确认机器人已在当前地图的建图起点、朝向保存方向、夹爪及左右平台全空、ARM 工作空间无遮挡；助手在校验阶段还会等待硬件空闲和停稳。
- `start_at_restock_shelf_loaded=true` 要求取药 YAML 存在 `restock.placement_test`，且两者一致；机器人由现场人员放置为面向所选架层左侧 ArUco、夹爪为空、左右托盘各装一盒该层药品。助手不做托盘和夹爪内容的物理检测，只按约定和状态校验。
- 统一 launch 在启动前检查 `fetch_config_file`、`warehouse_config_file`、`camera_params_file` 和 `web_config` 文件存在；文件存在不代表其语义、标定、麦克风或模型均有效。`survey_config_file`、`ocr_params`、`drug_catalog_file` 缺省时使用安装包模板或 `config_dir` 派生路径。
- 助手首先读取 Manager `inspect`，要求 Manager 空闲、未运动禁止、未 ready；若仓库或地图不可加载，或未启用盘点准备时取药配置不可加载，则终止。`restock.placement_test` 存在时会提供 `restock_test_pose`，助手将启动旗标与该字段一致性作为启动前检查。

### 3.2 普通启动流程

```text
services → inspect manager → inference ready（最长 210 s）
→ claim_control → set_teleop_enabled(false) → list_maps
→ set_mode(MANUAL) → idle
→ 若扩展 ARM 报告 HOME_REQUIRED：发送一次 HOME 并等待空爪、空闲、LIFT 已寻零
→ reset_odometry → 等待本次新零 odom
→ set_mode(NAVIGATION, map_id) → get_points
→ set_initial_pose(建图起点)
→ idle → prepare_standby（保持默认姿态；按需空夹闭合）
→ confirm_empty → inspect 读取 survey/fetch 准入
→ set_navigation_compute(parked)
→ inference ready 再次确认（5 s）
→ READY 输出业务与语音模式 → close / 释放控制 → 退出 0
```

- 初始 `map_id` 取 Manager 已加载仓库的 `map_id`；起点坐标取当前地图点位文件中的 `tasks["建图起点"]`，不假设旧地图原点为零。
- `set_mode(NAVIGATION)` 只完成地图加载、AMCL 和初始位姿设置阶段；`set_initial_pose` 还要求网页确认新的定位、导航生命周期以及 Manager 上下文，不能把前一步成功当作导航可用。
- 清零服务返回 `success=true` 只证明串口写出；助手继续等待发送之后的新零 odom，要求 XY 范数小于 5 mm、yaw 绝对值小于 0.01 rad 且底盘仍空闲，否则失败。
- `prepare_standby` 保持固件默认位姿；仅在唤醒提示启用且夹爪目标不为 0 时执行一次位置闭合，核对真实结果和新鲜空闲反馈，不发送 HOME 到 ready，不把它当作任务 `GRIP`。
- `confirm_empty` 由操作者确认夹爪和左右平台均空后提交；助手的空载确认不自动清空或卸载载物。Manager 用它更新运输位点，随后一次 `inspect` 解析盘点准入、取药准入和可取药名。
- 正常 READY 至少要求盘点或取药一项已启用且配置/公共运动条件可用；库存为零不阻断准备。两类业务不要求同时可用，实际任务受理时仍按请求目标数量重新检查。
- 准备完成前统一助手将导航计算置为 `parked`，保留已准备的定位、地图和 Manager 上下文；之后由业务按需要恢复导航。助手退出时尝试释放控制会话，但不停止业务节点、不取消未决动作。

### 3.3 货架放置测试流程

```text
services → inspect manager → inference ready
→ claim_control → set_teleop_enabled(false) → list_maps
→ set_mode(MANUAL) → idle（保留当前里程计）
→ set_mode(NAVIGATION, map_id) → set_initial_pose(restock_test_pose)
→ idle → READY "restock placement test at shelf" → close / 退出 0
```

`restock_test_pose` 由 Manager 根据 `restock.placement_test` 指定的架层左观察位给出；观察距离 0.30 m 为相机到层板左 ArUco 标记的距离，底盘中心还需按相机前向安装距离后退。测试模式不调用 `get_points`、`reset_odometry`、`prepare_standby` 或 `confirm_empty`，也不提交 `start_restock`/`start_restock_placement`。之后由板端测试脚本以该架层的 `shelf_id`、`layer` 和左右托盘药名提交 `start_restock_placement`。

### 3.4 准备边界、空载与推理判据

| 检查 | 当前判据 | 失败含义 |
| --- | --- | --- |
| Manager 初始状态 | `busy=false`、`motion_inhibited=false`、`ready=false`；公共配置可读，业务配置错误分别报告 | 不接受已准备或已有活动任务的旧启动组 |
| 推理交接 | 无语音时为 `idle`；语音时为 `wake_wait`、`input_enabled=true`、实际模式为 `rules`/`local`/`cloud`、`preparing=false`、`restarting=false`，且两种模式均无 `work_id` | `blocked` 立即失败；READY 不证明云端 API 请求成功 |
| 硬件空闲 | ARM/LIFT/odom 源龄均小于 0.5 s；无 busy/fault；LIFT 已寻零（扩展固件确认 HOME 的启动路径可先处于待回零，HOME 后再等待寻零）；平移速度小于 0.02 m/s、转速小于 0.05 rad/s | 启动 HOME 仅用于扩展固件报告 `HOME_REQUIRED` 的确认入口；旧固件等待既有寻零完成 |
| ARM 启动回零 | 扩展固件 `HOME_REQUIRED` 时发送一次 HOME；要求本次真实结果、更新后的空闲空爪反馈、LIFT 已寻零 | 准入或回执超时不能视为未执行；失败不重发动作 |
| ARM 待机 | 保持固件默认位姿；唤醒提示启用且夹爪目标非 0 时仅闭合空夹 | 不在启动路径发送 ready/HOME 姿态，除非扩展固件要求确认回零 |
| 空夹与业务交接 | 操作者确认夹爪/左右平台为空 → `confirm_empty`；一次 `inspect` 分别读取 `survey.admission_error`、`fetch_ready`、`fetch_admission` | 至少一项业务已启用且公共条件可用才交接；实际请求按目标数量和库存展示规则重查 |
| 导航准备 | `set_mode(NAVIGATION)`、有效 `set_initial_pose` 和真实生命周期回执；正常起点完成后请求 `parked` | 准备成功不等于后续地图/定位/导航无需现场复核 |

`fetch_ready` 表示取药配置与公共运动条件就绪，`fetch_admission` 给出各药的配置与执行条件。库存用于展示和逐盒结算，不因数量未知或为零阻断准备。盘点准入使用盘点配置和实际层条件，不依赖取药抓法标定。

### 3.5 有界重试与超时

仅保留两处启动准入有界重试：

1. 首次 Manager `inspect`：单次 RPC 超时或未决时，含首次最多尝试 4 次、间隔 1 s；仅首次 inspect 适用。
2. `set_initial_pose` 返回 `relocalization_requires_fresh_stopped_odometry` 时，含首次最多尝试 5 次、间隔 0.5 s；其他错误不重试。

已受理的操作不重发；其他服务错误、`localize` 超时、定位/导航回执未决不能通过重试消除，准备按原失败出口退出。

| 等待项 | 窗口 |
| --- | --- |
| web/manager 服务 | 各 30 s |
| 首次 manager inspect | 单次 8 s；最多 4 次、间隔 1 s；总等待可超过单次 8 s |
| set_initial_pose 停稳拒绝 | 最多 5 次、间隔 0.5 s；已受理后的定位仍受 web 定位窗口与助手 75 s 查询窗约束 |
| 原推理启动/最后交接 | 210 s / 5 s |
| 单次 WebRequest 回执 | 8 s；`set_navigation_compute` 使用 16 s |
| 一项 web 操作 running 查询 | 外层 75 s，单次 RPC 仍有自己的 8 s 窗口，不是严格 75 s 总上限 |
| 进入 MANUAL 后 idle | 15 s |
| 清零服务可用/回执/新零 odom | 各 5 s |
| ARM 服务/受理/真实终态/新反馈 | 5 s / 8 s / 65 s / 8 s |

网页自身的模式/定位准备窗口默认 60 s，前端对模式/定位操作等待 90 s；Nav2 生命周期回执另有 15 s 异常上界。助手超时不会改变 Manager 已发出的动作或取消未决任务。

### 3.6 任务与待机姿态交接

扩展固件以 ARM 回报的 Carry 姿态和持物状态决定任务准备和运输；旧固件沿用配置中的 `ready` 与 `transport` 位姿。物理姿态和 TCP 参考以 `config/fetch*.yaml` 中的配置值为准。

- `Prepare`：盘点与取药任务完成原准入和 `set_business` 后，调用 `prepare_business_arm(true)`。扩展固件使用 Carry，旧固件使用 `MOVE_POSE` 到 `profile.poses.ready`；不再因当前 XYZ 不是 ready 拒绝任务。导航恢复与 ARM 准备并行推进，导航计算按[导航规范](navigation.md)第 3.3 节恢复；两项真实完成前不发导航 Goal。
- `Return`（取药整单最后一项结束且仍有已取药盒）：先调用 `prepare_business_arm(true)`，扩展固件使用 Carry，旧固件移动到 `profile.poses.transport`；同时并行恢复导航。只增加一次运输姿态动作，不替代抓取后的安全收回，不在逐盒或跨药换层时重复。
- `Finish`：正常返航、无取消和全局错误、姿态可导航且夹爪/左右平台均明确为空时，发送一次 `task_standby HOME`，并行请求导航 `parked`；两项真实完成后结束业务、返回 Action 结果并恢复 KWS。HOME 成功闭夹已由固件动作包含，不再追加一次任务末尾 `GRIPPER`。已有载物、失败或取消时不自动 HOME。
- 独立交付在携物续送时保留原 `ready` 准入；正常卸空返航后也执行上述收尾。普通网页导航不新增 ARM 动作。
- `transport` 为必填运输位姿，模板给出名义 TCP `[0.151602476, −0.000176812, 0.049272274, 1.5, 1.4]`（按当前 HOME 关节目标 FK 换算，可现场调整）。`MOVE_POSE` 不保证选择与 HOME 完全相同的关节解或路径，须实测持盒收臂净空。HOME 会关闭扭矩、重置 `GRIP` 并设置夹爪目标，不能用作持物运输收臂。

姿态状态只使用当前 `Active` 中的 `Ready`、`Transport`、`Standby` 标记及真实完成事实；ARM 完成不额外复判 XYZ 精度。动作或生命周期回执未决时不重发、不释放业务。

## 4. 配置与参数

### 4.1 顶层 launch 参数

| 参数 | 默认/规则 | 消费者 |
| --- | --- | --- |
| `fetch_config_file`、`warehouse_config_file` | 必传，文件必须存在 | Manager 加载；准备助手读取业务启用字段；例如 `config/fetch.yaml`、`config/fetch-restock.yaml`、`config/maps/pharmacy.c9ec58cfa976.warehouse.json` |
| `start_at_origin_empty` | `false`；显式 `true` 时允许普通起点启动 | launch 与助手检查起点条件 |
| `start_at_restock_shelf_loaded` | `false`；与 `start_at_origin_empty` 互斥，且需与 `restock.placement_test` 一致 | 选择货架放置测试启动分支 |
| `survey_config_file` | 默认 Manager 包 `survey.yaml`；现场可传 `config/survey.yaml` | Manager 加载盘点配置；launch 判断 CV 与盘点能力 |
| `enable_voice` | `false` | AI 节点创建、Manager 推理许可和助手就绪判据 |
| `voice_backend` | `config`、`local_llm` 或 `cloud_llm`，默认 `config` | 映射为空、`local` 或 `cloud` 的本次启动覆盖；无语音时不转发覆盖 |
| `config_dir` | 默认 `config` | web、voice 和 Manager 的现场静态配置目录 |
| `voice_config_dir` | 未指定时为 `config_dir` | 意图模式、云/本地配置和提示词 |
| `drug_catalog_file` | 未指定时为 `config_dir/drug_catalog.yaml` | Manager 加载药品目录；缺现场文件时可使用包内默认文件 |
| `enable_ocr`、`ocr_params` | 默认 `false`、感知包 `ocr.yaml` 模板；现场通常传入 `config/ocr.yaml`；`enable_ocr=true` 需 `enable_yolo=true` | AI 可选 OCR 组件；不影响原 YOLO READY |
| `yolo_params`、`depth_params_file`、`target_transform_params_file`、`cv_params_file` | 缺省为各感知包模板，可显式指定现场文件 | AI、depth、target_transform、按需 CV |
| `voice_input_params`、`voice_command_params` | 默认包模板 | 语音输入与意图节点 ROS 参数 |
| `camera_params_file` | 默认 bringup 包 `camera_front.yaml` | RealSense 相机参数；默认取流规格见[深度与坐标变换规范](depth_tf.md) |
| `web_config` | 默认 `config_dir/web.yaml`，不存在时使用 web 包模板 | web_operator/Foxglove 参数。整机启动时网页地图目录由 `warehouse_config_file` 的父目录覆盖 |

### 4.2 任务配置与现场路径

- 普通取送使用 `config/fetch.yaml`；补货使用 `config/fetch-restock.yaml`（启用 `restock`）。两者共享 `route.return_point`、`geometry`、`navigation`、`qr`、`limits`、`grasp` 等公共字段，补货另含 `restock` 段。
- `warehouse_config_file` 指向 schema 2 JSON；示例为 `config/maps/pharmacy.c9ec58cfa976.warehouse.json`。`drug_catalog_file` 例如 `config/drug_catalog.yaml`；盘点配置例如 `config/survey.yaml`。
- 模型路径使用仓库相对路径：YOLO 为 `config/models/vision/med4/k1_320.q.onnx`，OCR 为 `config/models/ocr/...`，语音 KWS/VAD/ASR 为 `config/models/kws/...`、`config/models/vad/silero/`、`config/models/asr/sensevoice/`，本地意图模型为 `config/models/llm/Qwen3-0.6B-Q4_0.gguf`。
- `robot.launch.py` 将解析后的 `config_dir`、`voice_config_dir` 和 `drug_catalog_file` 传给 web 与消费者；显式覆盖优先。配置可集中在同一目录，但 `config_dir` 不会隐式覆盖相机、深度、TF、CV 和 YOLO 参数文件，统一启动时需显式传入同目录文件。
- `fetch.yaml` 等任务配置在 manager 启动时读取，不热加载；`config_dir/prescriptions.json` 为运行数据文件。修改仓库或任务配置后需重新启动。`survey.enabled`、`fetch.enabled`、`delivery.enabled`、`restock.enabled` 由各自业务检查，不新增 `mission_mode`。

## 5. 验证状态与已知边界

- 当前实现已覆盖统一启动、双业务联合准备、货架放置测试启动、扩展固件 HOME、两处有界重试、待机/任务姿态交接和推理就绪检查。启动准备只确认公共运行条件和业务准入，不代替实机标定或业务任务本身的有效性。
- 已知边界：准备助手依赖真实服务、硬件状态、里程计和控制会话；任一服务缺失、状态过期、回执未决或导航生命周期未准备都会终止准备。退出失败只保留现场状态供检查，不自动关闭进程组、不自动取消未决 ARM，也不撤销已发出的里程计清零或地图切换。
- 已知边界：`start_at_restock_shelf_loaded` 的夹爪/托盘内容、机器人面向左侧标记和起始位置由现场约定；助手不通过传感器验证托盘药名或夹爪载荷，只校验启动旗标与 `restock.placement_test` 一致性。
- 已知边界：准备完成后没有自动业务 Goal，也不保证语音后端成功完成远程请求或本地模型识别准确；云端初始化失败可能在运行时回退到规则模式，助手只报告实际模式和请求结果。
- 现场验证应在匹配的固件、地图、任务 YAML 和模型版本下核对：普通起点、空载/持物场景、HOME 与待机闭夹、清零后的零 odom、初始定位、联合业务 READY、货架放置测试，以及启动失败和超时时的真实动作归属。
