# 网页会话、仓库交互与操作结果规范

## 概述

网页控制台运行在机器人上位机，通过 Foxglove Bridge 和 `web_operator` 提供建图与导航、底盘遥控、仓库配置、仓库管理、药单管理、意图识别配置、Debug 和人工恢复能力。浏览器不直接访问机器人文件系统或 ROS 图：所有控制、文件操作和业务请求统一经 `/k1muse/web/request` 进入 `web_operator`，由它负责会话鉴权、单操作槽、模式与安全门、业务适配和结果摘要。前端源码位于 `apps/k1muse_web/src/`，生产静态资源由构建生成并由 `ros2_ws/src/k1muse_web/` 托管。

## 1. 功能与范围

| 页面/区域 | 主要功能 |
| --- | --- |
| 总览 | 机器人连接状态、模式、导航就绪、任务摘要和页面入口 |
| 建图与导航 | 地图选择与保存、点位编辑、模式切换、初始位姿、普通导航、激光/位姿显示、底盘遥控、恢复下位机/恢复上位机 |
| 仓库配置 | 3D 布局草稿编辑、层高/药名/标记/抓法预览、锚定与参数预览、库存数量人工设置、药品目录与别名编辑 |
| 仓库管理 | 只读 3D 布局与库存、整仓盘点、多药取药、平台回收补货、药单管理、任务查询与取消、药盒文字核验展示 |
| 意图识别模式 | 保存 `rules`/`cloud`/`local` 模式、云端 API 和提示词、查看运行状态、检查云端配置、重建意图节点 |
| Debug | 查询 Manager 任务快照、模拟 KWS、注入文本、恢复按钮和语音运行状态 |

页面不提供独立的遥控页、TTS/问答入口、第二个业务队列或浏览器本地库存副本。仓库配置页和仓库管理页共用同一个 `WarehousePanel`、控制会话、未决操作和单个 Three.js 场景；仅修改视图不保存、不取消任务、不创建第二个场景。

## 2. 实现结构

| 位置 | 职责 |
| --- | --- |
| `ros2_ws/src/k1muse_web/launch/web.launch.py` | 启动 `web_operator`、Foxglove Bridge 和标准库 HTTP 服务；不主动启动 Manager，模式切换时再按需启动基础驱动/导航 |
| `ros2_ws/src/k1muse_web/src/web_operator.cpp` | `/k1muse/web/request` 服务、会话/租约、单操作槽、模式管理、速度门、文件操作、业务转发、恢复和 WebState |
| `ros2_ws/src/k1muse_web/scripts/map_helper.py`、`map_store.py`、`warehouse_store.py`、`drug_catalog_store.py` | 地图、点位、仓库、药品目录和库存离线文件操作；库存调用 `inventory_file_main` |
| `apps/k1muse_web/src/main.ts`、`connection.ts`、`core.ts` | 连接/模式/操作主流程、Foxglove CDR 请求、单会话租约、结果轮询和页面导航 |
| `apps/k1muse_web/src/warehouse.ts`、`warehouse_operation.ts`、`warehouse_scene.ts`、`warehouse_edit.ts`、`warehouse_qr.ts` | 仓库双视图、草稿与 baseline、3D 场景、库存、药单、取药、盘点和补货操作 |
| `apps/k1muse_web/src/intent.ts`、`debug.ts`、`map.ts` | 意图配置、Debug 页、地图和点位交互 |
| `ros2_ws/src/k1muse_web/config/web.yaml` 或 `config/web.yaml` | 地图目录、设备、导航组合开关、模式准备窗口、Foxglove 参数 |

前端通过 `Connection` 使用 Foxglove CDR 服务/Topic；每个 `request` 关联 `call_id`，在本地等待回执约 4 s。服务端只保留一个当前操作槽，新的业务请求在忙时被拒绝；浏览器通过 `get_operation` 查询原 `operation_id`，不因为本地回执超时就自动重发。前端源码改动需要重新执行构建以生成 `web/` 生产资源；板端运行不需要 Node.js 或 Vite，依赖本地打包，不使用在线模型或 CDN。

## 3. 关键行为与接口

### 3.1 会话、租约、遥控与显示

- 每次显式连接调用 `claim_control` 获取 `client` 与 `token`；同一 `client` 保留 token，不同客户端只有在旧租约过期至少 3 s 且手动输入禁用时才可接管。`token`/租约 3 s 不续约只关闭残留展示，不清除会话；`release_control`、手动接管或进程退出才释放会话。系统只有一个控制会话，不积累历史。
- `blur` 或页面隐藏时解除遥控、关闭 display 连接、发送空 `set_views`，保留 control/state/token 和页面内草稿，停止非必要 DOM 和结果轮询；返回前台后按当前页恢复展示、重新提交最新缓存或查询原操作，不重放 Goal 或文件同步，不自动重新启用遥控。
- `pagehide` 或主动断开时尽力 `release_control` 并关闭连接；网络断开或浏览器丢弃页面需要人工重连，不保证电脑睡眠期间保持物理长连接。
- 遥控仅在“建图与导航”页、模式为 `MANUAL` 或 `MAPPING` 且 ready 时允许启用；前端以 20 Hz 发送最新命令，200 ms 输入期限，合平移速度不超过 0.20 m/s、yaw 不超过 0.6 rad/s，不设逐包 ACK。`web_operator` 会按模式、速度和来源门再次校验。
- WebState 是小型状态 Topic，字段包括 `boot_id`、`mode`、`ready`、`initial_pose_available`、`navigation_ready`、`teleop_enabled`、`map_id`、`client_id`、`navigation_state`、`operation_id`、`operation_result` 等；状态变化或 1 Hz 心跳发布。完整仓库、完整盘点层表和完整库存不进入心跳。显示数据按页面约 2 Hz 读取源样本/绘图，激光可降采样到不超过 360 点，降采样只用于显示，不改变导航雷达频率。

### 3.2 单操作槽与通用请求语义

`/k1muse/web/request` 的 `WebRequest` 字段为 `request_id`、`client_id`、`token`、`operation`、`arguments`（JSON 字符串）；响应字段为 `accepted`、`operation_id`、`error`、`result`（JSON 字符串）。`accepted` 仅表示服务受理；长操作需要 `result.status` 为 `succeeded`、`failed` 或 `canceled` 才能确认终态。`get_operation` 必须匹配当前 `request_id` 或 `operation_id`；单槽会保留当前/最近操作，新的操作可覆盖已完成旧结果，未知 operation 不证明旧动作从未执行。

同一时刻只允许一个 running 操作；当前 `request_id` 重复调用返回原槽，不增加历史队列或持久化去重库。连接 4 s 超时只是本地未知：文件操作保持 pending，只有明确拒绝才清理；常规查询可在外层等待期间轮询原 ID。仓库操作在隐藏页面经 `whenVisible` 暂停等待，返回时先查询结果，不按后台停留时长推断失败。回执未知时禁止再次发起 `sync`、写文件或业务提交，应显式查询原操作；禁止自动重试写入。

### 3.3 仓库配置、仓库管理与库存

- **配置页**：维护草稿、3D 几何、层属性、ArUco 标记、药品目录与别名、锚定与预览，不提供盘点/取药按钮；可编辑草稿不会自动同步或热更新 Manager。`warehouse_get` 返回文件、点位和 `configured_capabilities`，`warehouse_sync` 按[仓库规范](warehouse.md)写入并返回 `restart_required`。
- **管理页**：只读已保存布局，支持搜索、点选药品/层、查看库存、整仓盘点、多药取药、平台回收补货和药单管理。管理页使用已保存身份，不因配置页存在草稿而禁用已经加载匹配版本的取药；只有当前地图/保存版本与 Manager 已加载版本一致时，页面才提示运行版本一致。
- **库存**：管理页与配置页均按已保存层身份展示数量，人工绝对设值仅在配置页提供；新增层或改药名必须先保存布局，再设置数量。`inventory_get` 为只读短操作，不占用盘点长操作槽；`inventory_set` 仅任务空闲时允许，沿用原单操作槽。Manager 在线时转发；不可达时由网页文件助手调用原生库存工具读写同一 JSON，规则见[数量规范](inventory.md)。
- 页面状态包括未同步、处理中、结果未知、已同步待重启和与运行版本一致。`map_id`、`synced_revision`、`manager.loaded_*` 分开比较；同步后即使下一单也使用 Manager 旧快照，不暗示热生效。页面换图或重连不重放盘点、改数或文件同步，也不热切 Manager 已加载的仓库。
- 3D 场景遵循 Z-up；配置页允许货架 XY 平移/Z 转、标记本架 XZ 且 Y=0，管理页禁止变换控件并保留浏览/点选。按控件、数据或 resize 请求一帧；相同文档/选择不重建几何，库存和反馈只更新文字。离开仓库后释放几何、材质、标签、控件、监听和 WebGL 上下文；隐藏页面保留对象，不持续绘制或新订阅图像。3D 失败仍允许数值编辑。

### 3.4 取药、盘点、补货与药单操作

| 操作 | 参数与页面行为 |
| --- | --- |
| `fetch_drug` | 参数为 `{items:[{drug_name, quantity}]}`；整单 1～255 盒，启用交付后每趟最多三盒，关闭交付时单次最多三盒，或兼容旧单药参数 `{drug_name, quantity}`（缺省 1）。`web_operator` 校验总数后提交一个 `FetchDrug` Action；结果展示全单及逐药请求/计划/已取/已交付数量和手/左右平台位置。成功后不因返航不足显示“已取齐”，取到后未交付不显示“已交付”。5 s 无 Goal ACK 时显示 `admission_unresolved` 并保留 running，不按拒绝重发。 |
| `survey_warehouse` | 参数为 `{map_id}`，网页按钮提交整仓盘点；适配 `SurveyWarehouse` 时显式令 `drug_name` 为空。反馈展示当前架层、方向、第几轮和暂计；终态解析 `summary_json`，解析失败返回 `survey_summary_invalid` 并保留原 message/action_status，不把空摘要当成功，也不重发任务。 |
| `start_restock` | 空参数；要求模式为 `NAVIGATION`、导航就绪且无忙业务。受理后显示任务 ID，`warehouse_status`/`inspect.restock` 展示批次、台面余量、目标架层、载位、已上架数量、失败原因、库存待核对项及药名来源；原“取消任务”入口转给当前补货任务。 |
| `cancel_task` | 取消当前完整业务；普通网页导航可通过 `cancel_navigation` 接管，`cancel_navigation` 不能替代盘点、取药或补货任务的整单取消。取消/停止 ACK 只表示请求被记录，需等待真实终态。 |
| 药单管理 | 复用取药清单，支持逐单保存、多单同时待领取、刷新记录、清除已取记录、清除全部药单和手动标记已取。记录包含药单号、手机尾号、药品、状态、任务 ID 和已交付/待交付信息；操作规则见[Manager 工作流规范](manager_workflows.md)。 |

取药和盘点共用原任务占用，回执不明时查询原请求，不重复提交。补货任务的详细阶段、终态、退回和库存规则见[平台回收补货规范](platform_restock.md)。`warehouse_status` 只查询 Manager `inspect`，不读写仓库文件、不替换配置草稿；运行摘要不可用时仍可编辑文件，文件操作超时不清除导航 ready 或改变速度来源。

补货状态在管理页“当前任务”区域显示 `status`、`batch`、`phase`、`platform_remaining`、`shelved_quantity`、`target`、药名来源、`reason`、库存待核对层和 `inventory_persisted`。药名来源按 `ocr_confirmation.source` 映射显示为“OCR确认”“OCR纠偏”“YOLO标签”或“配置覆写”；OCR 未启用时 `ocr_confirmation.diagnosis` 为 `disabled`，来源仍显示初始 YOLO 标签或配置覆写，具体字段见[OCR 规范](ocr.md)。

### 3.5 药盒文字核验展示

管理页提供独立的“药盒文字核验”区域，提示文字明确区分两种语义：补货在抓取前用文字核验确认药名；盘点与取药仅反馈线索，动作照常执行。显示列为任务/架层/目标、预期药品、核验结果、已识别文字及问题；行数据来自 `web/state` 中 `operation_result.ocr`，其中保留记录的 `task_id`、`shelf_id`、`layer`、`target_id`、`expected_drug`、`diagnosis`、`texts` 和 `error` 等字段。

OCR 准备、排队、结果和错误不占用原操作槽，不写入 `operation_result.status` 或 `error`，不改变任务成功/失败，也不禁用取药、盘点、取消或控制按钮。浏览器接收 OCR 摘要事件后即时更新；首次进入页面沿原显式状态查询补充保留记录，不增加 OCR 专用轮询、图像订阅、确认弹窗或常驻渲染。晚到结果按原任务 ID 归属，不覆盖新任务；原任务已结束时只展示其保留结果，不回改终态。补货药名来源与 `ocr_confirmation` 字段随补货任务进度展示，具体确认/纠偏/回退逻辑见[OCR 规范](ocr.md)。

### 3.6 配置独立保存与运行操作

网页将文件读写与运行 RPC 分开，静态配置不要求 Manager、语音节点或模型在线：

| 网页 operation | 处理 |
| --- | --- |
| `voice_intent_get` | 直接读取有效 `voice_config_dir` 和包默认模板，返回保存的 `cloud`、`system_prompt`、`startup_mode`、`config_errors`；不等待 voice 运行状态 |
| `voice_intent_save_cloud` | 校验并保存 `cloud_api.yaml`；`api_key` 省略时保留当前持久文件中的值，显式空串才清除；不向浏览器返回真实密钥 |
| `voice_intent_save_prompt` | 按原文保存 `cloud_prompt.yaml` 的 `system_prompt`；程序不追加固定契约或目录 |
| `voice_intent_set_mode` | 直接保存 `voice_intent.yaml`，仅允许 `rules`/`cloud`/`local`；不以 voice 在线、模型已加载或 API 已检测为保存条件 |
| `voice_intent_set_cloud_enabled` | 兼容旧网页语义，按当前文件保存模式映射到同一文件路径，不转发给 voice |
| `voice_intent_check_cloud`、`voice_intent_restart` | 转发给运行中的 voice：检查最新保存的 API/提示词，或重建意图节点；未启动 voice 只使这两个运行操作不可用 |
| `drug_catalog_get` / `drug_catalog_save` | 读写全局药品目录、别名和 `ocr_keywords`，不绑定地图；沿用文件槽与原子替换 |
| `warehouse_get` / `warehouse_sync` | 读写所选地图关联的仓库文件；保存不要求 Manager 运行 |
| `inventory_get` / `inventory_set` | 按[数量规范](inventory.md)在线转发，Manager 不可达时调用文件助手 |
| `set_views` | 按页面需要开启/关闭状态、地图、激光、位姿、路径和意图显示订阅；不申请未使用的地图/TF/图像数据 |

文件操作沿原操作槽的 `status`/`result`、原 `request_id` 查询和失败语义，内容只出现在显式结果中，不进入 1 Hz 心跳。文件操作与外部任务的 `set_business`/`set_motion` 速度交接相互独立，不触发前端解除遥控或自动发零速；实际业务/运动仍归当前 owner。格式错误沿配置错误返回，读失败不能冒充空配置；允许用户提交完整合法值修正。保存成功只表示文件已写，不表示运行中的模型或 Manager 已加载。

### 3.7 人工恢复与 Debug

- 建图与导航的遥控区和 Debug 页提供“恢复下位机”“恢复上位机”；Debug 另提供“原点复位”。三个操作使用原控制会话和操作槽，提交 `recover_lower`、`recover_upper`、`recover_origin`。网页关闭速度门并转发 Manager，恢复期间约 0.5 s 查询 `inspect.operator_recovery`，成功/失败沿原 `get_operation` 结果展示；旧操作只查询自己的 `operation_id`。
- 恢复可接管普通导航、取药、盘点和取消阶段；配置类操作需先结束。`recover_origin` 仅在导航模式、已有初始位姿、地图含 `建图起点` 且底盘停稳时发起，成功后清零里程计并按保存起点重定位。恢复的实际动作、载物清理和失败语义见[人工恢复规范](operator_recovery.md)。
- Debug 页通过 `debug_status` 向 Manager 转发 `inspect` 查询任务快照，展示任务 ID、阶段、步骤、运输、补货、恢复和最近结果；通过 `simulate_kws` 由语音输入节点在等待唤醒时按真实 KWS 命中路径受理，通过 `inject_text` 在意图节点完成准备、协调器空闲且无业务占用时暂停监听并注入同一 intent 入口。两条入口分别报告受理结果和实际业务结果，不绕过 Manager 许可、业务占用或取消交接。

## 4. 配置与参数

| 参数/项目 | 规则 |
| --- | --- |
| 默认 HTTP / Foxglove 端口 | HTTP 8080，Foxglove Bridge 8765；修改 Bridge 端口需同步前端连接地址 |
| `maps_directory` | 地图、点位、仓库与库存文件的目录。整机启动时取仓库 JSON 所在目录，独立启动时随仓默认值为 `config/maps` |
| `navigation_use_composition` | 代码默认 `true`，使用 isolated Nav2 容器；当前交付 `config/web.yaml` 设为 `false`，保留多进程 |
| `mode_prepare_timeout_sec` | 默认 60 s；等待用户提交初始位姿本身不计时 |
| `navigation_control_timeout_ms` | 默认 1000 ms（允许 1～2000 ms）；不是行程时限 |
| 会话租约 | 3 s 不续约只关闭残留展示；手动接管需旧租约过期至少 3 s 且输入禁用 |
| 本地连接等待 | `Connection.request` 约 4 s；长操作按原 operation_id 查询，不重复发副作用请求 |
| 文件操作期限 | 常规文件操作 10 s；`warehouse_status` 沿用 `navigation_control_timeout_ms`，超时显示 `available=false` |
| 常规操作前端等待 | 一般 26 s；模式/初始位姿 90 s；恢复操作 360 s，`recover_origin` 540 s；均以服务端真实结果为准 |
| 配置目录 | `config_dir`（默认 `config`）及 `voice_config_dir`、`drug_catalog_file`；由统一启动传入，见[启动规范](startup.md) |
| 设备与网络 | `serial_device`、`laser_device`、`use_ekf`、`imu_xyz`/`imu_rpy`、Foxglove 白名单等位于 `web.yaml` |

`web_operator` 启动的底盘、雷达、建图及导航进程通过 `setpriv --pdeathsig INT` 原位执行 `ros2 launch`；正常退出由 Child 析构清理，父进程异常退出时由内核通知启动器关闭其节点。外部启动的组仍由原入口管理，冲突检查保留。网页不提供在线模型下载或 CDN 请求。

## 5. 验证状态与已知边界

- 当前实现已覆盖单会话控制、模式/定位/导航操作、仓库双视图、库存与药单读写、多药取药、盘点、补货、OCR 展示、配置独立保存、人工恢复和 Debug 入口；源码与生产静态资源需配套构建。
- 已知边界：网页 ready、`accepted`、`get_operation` 与前端倒计时都不是硬件动作完成证明。长操作必须有真实业务终态或硬件回执；回执丢失时只能查询原操作，不能重复提交。
- 已知边界：浏览器刷新、关闭或后台隐藏不提供持久化草稿和未决 ID 恢复；隐藏页面停止非必要轮询和显示，返回时可能看到较晚更新的服务端结果。连接断开不自动停止机器人任务。
- 已知边界：配置保存只写文件，不热改 Manager、语音模型或导航参数；目录变更需重启 Manager 相关组，`voice_intent_save_*` 不改变正在运行的语音实例。云端检查结果只对应本次快照，HTTP 成功也不代表任务执行正确。
- 已知边界：补货展示中的“OCR确认/OCR纠偏”以服务端 `ocr_confirmation.source` 为准；补货 OCR 超时或回退时页面显示原来源，不能将旧 OCR 结果当作当前任务确认。盘点/取药 OCR 仅是诊断，不影响业务结果。
- 现场检查应覆盖：会话接管和租约过期、页面隐藏/恢复、网络回执丢失、取药/盘点/补货/药单/库存状态一致、配置离线读写与重启生效、OCR 药名来源展示、恢复期间的轮询和失败呈现，以及生产构建与目标浏览器连接。
