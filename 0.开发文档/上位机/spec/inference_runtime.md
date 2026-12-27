# 同进程模型与推理阶段交接

## 概述

K1 通过一个固定的 AI 进程组合语音输入、语音命令、生命周期 YOLO 检测以及可选的文字识别组件。各模型之间通过 `InferenceControl` 协调准备、运行、实际停算与业务占用；模型工作线程使用各自的 CPU 核集合，进程本身使用单线程 executor。ArUco 标记识别已部署并支持盘点 A/1 实物闭环，模型全部资源的验证状态以各关联文档为准。

OCR 在盘点与取药中保持旁路诊断；在补货流程中，Manager 通过 `RestockOcrConfirm` 阶段等待 OCR 结果以确认或纠正药名，未确认、冲突、不可用或超时回退到 YOLO 标签映射或显式覆写。OCR 仍不纳入推理许可互斥，其准备与工作线程独立于原受管模型链。设计说明见[语音与推理模块](../design/modules/voice_inference.md)，视觉启停见[检测与跟踪](detection_tracking.md)，OCR 细节见[文字识别契约](ocr.md)。

## 1. 功能与范围

- `k1muse_bringup/launch/ai.launch.py` 启动独立的 task_manager 与单个 `ai_inference`；后者在 `k1muse_manager/src/ai_inference_main.cpp` 中通过工厂组合 `voice_input`、`voice_command`、生命周期 YOLO，以及默认关闭的可选 OCR。`NodeOptions` 禁用全局参数，分别传入各组件参数文件，不把全局 `__node` 重映射应用到全部组件。voice 与 YOLO 都关闭时不创建空的 AI 进程。
- 核分配遵循[系统设计](../design/system.md)：K1 启动的默认 ROS 与通信线程使用 CPU 4～7，模型工作线程显式使用自己的核集合；LLM 固定 4 线程并禁用 TCM。AI 进程使用 `SingleThreadedExecutor`；采音、ASR 与意图的已有 worker 及 SDK 线程另行计算，YOLO 推理仍在回调线程中执行。
- 受管模型的许可互斥不等于只有一个 OS 线程，也不表示模型常驻内存为零。OCR 作为独立 worker 运行，不扩展这套互斥许可，也不把 OCR 自身忙状态加入原推理业务条件；补货的确认等待由 Manager 阶段控制。不为各模块再建立独立进程或 dispatcher。
- 网页人工恢复新增 `InferenceControl::recover`、`recover_intent`、`abandon_recovery`，以及 Manager 专用的 voice intent `recover_runtime`。恢复时沿原许可关闭视觉与采音，等待实际 ASR 与意图 worker 结束，退休旧的 generation 与业务回调后恢复 KWS；模型保持加载，未能真实停算时报告失败。只有恢复期间设置检查定时器，不增加待机轮询；语义见[人工恢复](operator_recovery.md)。该恢复路径尚未完成独立的编译与实物验证。

## 2. 实现结构

| 文件/函数 | 职责与后续步骤 |
| --- | --- |
| `include/k1muse_manager/inference_control.hpp`、`src/inference_control.cpp` | Manager 内唯一的许可对象，不是独立节点 |
| `initialize` → `prepare` → `after_prepare` → `resume` | 顺序预热；准备完成后才恢复 KWS 或进入 idle |
| `control(acquire/speech_done/asr_done/release)` | 校验 role、work_id 与阶段，实际模型完成时交还；迟到的非当前 ID 被拒绝 |
| `call` / `set_bool` / `listening`、`block` / `finish` | 短 RPC 期限、实际停算 ACK；失败时保留占用，不是无条件自动解锁 |
| `business(bool)` | 原 TaskManager 在受理与真实结束时设置业务占用；导航等待模型许可归还；完整业务期间不重新开启 KWS |
| `scan` | CV 独立请求与期限，与 vision RPC 隔离；CV 与 YOLO 可以并行 |
| `ai_inference_main` 重建分支 | 在同一 PID 中替换 `voice_command`，等析构 join 完成才重建，保留其他模型 |

## 3. 状态、许可与消息

控制服务 `/k1muse/task/inference/control` 为 `WebRequest`，包含 `request_id`、`client_id`、`operation` 与 `arguments` JSON；`work_id` 是推理阶段的关联键，不是 Fetch Goal ID。状态话题 `/k1muse/task/inference/status` 为 `String`，Reliable/TransientLocal/KeepLast(1)，仅在变化时发布，字段包括 `phase`、`owner`、`work_id`、`input_enabled`、`cv_work_id`、`cv_pending`、`last_error`。

| 流程 | 实际交接 |
| --- | --- |
| `starting → preparing` | 原受管链为 `voice_input`（KWS/VAD/ASR）→ YOLO → `voice_command`，跳过未启用能力；OCR 在其 worker 中独立准备，原链不等待它 |
| `wake_wait → pausing → speech` | `voice_input` 申请；采集线程真正停止 KWS/VAD 并 ACK 后，授权 VAD 采集一句 |
| `speech → asr → intent` | `speech_done` 后进入 ASR；`asr_done` 沿原 ID 把文本交给 `voice_command`，空结果直接 finish |
| `intent → idle` 或 `resuming → wake_wait` | worker 真实结束、结果被消费且没有业务 Goal 受理待决后 release；业务已受理则保持 `input_enabled=false`，等真实业务结束后恢复 KWS，否则沿原恢复 ACK |
| `idle/wake_wait → vision` | `yolo_detector` 申请，先停止语音；实际 YOLO 停算 release 后，仅在无业务占用时恢复 KWS |
| `restarting` | `voice_command` 可以替换自己的 intent ID；取消旧结果、析构 join、重建预热结束才 release |
| `blocked` | 暂停、恢复、短 RPC 或准备失败时保留原占用；匹配原阶段的合法迟到 release 可以收尾，超时不能当作计算已停止 |

- CV 扫描启动时先暂停语音并占用 `cv_work_id`。扫描完成后 phase 可以为 `idle`，但 CV 仍在工作，此时只有 vision 可以并行 acquire；不能仅由 `idle` 文字推断语音可以重启。关闭 CV 使用独立 RPC 与 2 秒期限，不清除正在等待的 vision RPC；CV 与 vision 全部结束后才恢复语音。无码取药不为取药启动 CV；盘点仍可按阶段申请 CV。
- Manager 自动初始化参数 `inference_auto_initialize` 默认 `false`，统一 launch 设为 `true`；`inference_enable_voice`/`inference_enable_yolo` 跟随 launch。启动服务发现默认 30 秒（启动阶段 100 ms 定时器）；每次 prepare/restart 默认 60 秒；短 Control/SetBool ACK 由 `inference_control_timeout_ms` 控制，默认 500 ms，范围 1～1000 ms。该超时不限制模型识别耗时。准备完成 release 早于短 ACK 时会退休原 RPC，防止旧回包覆盖新阶段。
- 准备日志保持稀疏：Manager 记录 PREPARE begin/complete 的 owner、work_id 以及 blocked 时的原阶段；`voice_input` 记录 KWS、VAD、ASR 的加载与预热起止；YOLO 记录 configure 与 warmup 起止；意图记录后端准备与预热结果。计算阶段开始日志包含 PID/TID，可与 GDB 线程对应；日志只在准备或异常边界输出，不增加定时器、线程或图像订阅。release 表示上层计算完成，不表示 SDK 已销毁 EP/TCM 上下文；段错误排查与验证边界见[语音与推理分析](../design/reviews/语音与推理分析.md)。
- release 对最近 completed ID 幂等。正常结束由 owner 匹配；准备失败进入 blocked；普通 speech、asr、intent 完成不统一视为取药失败。匹配的 vision 失败 release 在确认计算已停止后，把视觉标记为不可再次申请，并通过原进程内回调通知活动取药失败。Manager 保留首次失败观测后再清除输入，不与 provider 尚在途的 release ACK 竞争发送冗余关闭请求。ASR/intent 单次完成通知已消费 ACK 并核对 `request_id`，1.5 秒未获回执只诊断未决，不自动重发模型或业务。`voice_command` 保留原 `inference_work`，completion 未决时不允许重建，迟到的原 ACK 可以解除。`voice_input` 通过既有 control 的 `get_status` 报告最近完成记录，旧回调在 Manager 新工作完成通知替代时清除，避免丢 ACK 后无界累积；完成 ACK 不代替业务终态。
- 上述计算停算与占用交接不同于 STM32 执行器的到位判定，不能按“重复安全检查”删除。
- 采音重连期间，`set_listening` 返回成功与 `capture_reconnecting`，Manager 保留语音许可。此时 `wake_wait` 表示允许唤醒，设备状态以输入 `get_status.capture_error` 为准；设备离线期间禁止模拟唤醒，重新上线后按最后一次许可执行，业务持有期间保持暂停。只有采集线程终止的 `capture_unavailable:` 回执才令 Manager 清除 `voice_ready` 并回到 idle，保留视觉与导航。未知的暂停或恢复失败、服务消失、超时仍按 `blocked` 处理。
- 盘点增量：原 `on_idle`/`on_vision_failure` 按当前业务种类分派到盘点，仍使用同一 `InferenceControl` 与停算/许可回执；视觉失败可以通知当前盘点任务收尾。语音盘点受理后先完成 intent 交还，再申请视觉，不能持有 intent 直到整次盘点结束。阶段启停见[盘点契约](survey.md)，不增加调度线程或模型控制端点。
- 目录快照：仅初次 `prepare_runtime` 请求携带 Manager 已加载的 `drug_catalog`；意图重建把旧 command 已有的快照与 `work_id` 沿原回调交给新 command，不改变 `acquire(stage=restart)`/`replaces` 许可消息，也不读取更新后的磁盘。逐句 `accept_transcript`、视觉控制与状态 Topic 不携带完整目录，不增加 RPC、阶段或定时器；字段与交接见[药品知识目录](drug_catalog.md)。

## 4. 补货 OCR 确认与旁路边界

- OCR 通过只读启动参数 `enable_ocr` 启用，缺省 `false`，且要求 YOLO 同时启用。OCR 参数位于 `config/ocr.yaml`，模型文件为 `config/models/ocr/PP-OCRv6_tiny_det_640x640.fp16.onnx`、`config/models/ocr/PP-OCRv6_tiny_rec_48x320.dynq.onnx` 与 `config/models/ocr/ppocrv6_tiny_dict.txt`。OCR 由 AI 进程中的可选组件创建并复用单个 worker；构造或参数错误在该组件入口报告，不退出整个 AI；原模型准备链不等待 OCR 就绪。
- 盘点与取送任务的 OCR 仍为旁路：Manager 在 `on_detections`/`on_targets` 的目标事件中登记一次 `observe`，由 OCR worker 异步处理，结果只更新诊断记录、`inspect`/`last_result` 与网页显示，不等待、不改变抓取、计数、扣库存或 Action 终态。
- 补货流程使用 `config/fetch-restock.yaml`，在选中目标并完成横向对中后进入药名确认：
  1. `restock_pick` 记录 `target_id`、`expected_drug`、`tcp` 与候选来源（`yolo_map` 或 `override`），把确认状态置为 pending，并调用 `observe_ocr({target_id})`。请求携带 `mode=restock`、`expected_drug`、`attempt`、`after_stamp_ns`（取当前时间屏障），`shelf_id` 为空、`layer=0`，`keywords` 取目录中该药的关键词，缺失时使用规范药名。
  2. 若 `observe_ocr` 已同步判定不可用（如关键词错误、服务未就绪或请求失败），确认状态立即结束并直接进入抓取规划；否则 Manager 进入 `RestockOcrConfirm` 阶段并设置 `observation_timeout`（默认 5 秒，来自 `limits.observation_timeout_sec`）期限，等待 OCR 终态事件。
  3. OCR 返回 `completed` 且无错误时，Manager 按关键词匹配得到诊断（`matched`、`suspected_mismatch`、`text_conflict` 或 `unconfirmed`）：
     - `matched` 且预期药名已标定（存在于补货药盒配置，且至少一个补货库位使用该药名）：药名取预期值，来源记为 `ocr_confirmed`；
     - 识别结果唯一命中一个已标定的药名：采用该药名；与预期相同则来源为 `ocr_confirmed`，否则为 `ocr_corrected`；
     - 其他情况，以及 `unavailable`、未取得图像或等待超时：药名回退为预期值，来源保持 `yolo_map` 或 `override`。
  4. 确认结束后调用 `restock_plan_pick` 规划抓取并进入 `Grasp` 阶段；等待超时由 `restock_confirm_timeout` 处理，诊断记为 `timeout`，同样按预期药名继续，不阻断补货。
- `RestockOcrConfirm` 只是 Manager 的业务阶段，不申请或改变推理许可，也不扩展 OCR 为受管模型；OCR 请求与 ACK 不占用 `Active::Pending` 或业务许可。任务结束时 `end_ocr` 发送 `end_task` 退休未完成登记。
- `restock_status` 输出 `identification_source`、`drug_source` 以及 `ocr_confirmation`（包含 `enabled`、`diagnosis`、`target_id`、`expected_drug`、`confirmed_drug`、`source`）。`drug_source` 在确认未产生新来源时回退为 `yolo_map` 或 `override`；`confirmed_drug` 在确认未完成时显示预期药名。OCR 观察记录 `ocr` 仍只作为诊断记录保存，补货的业务确认状态位于 `RestockRun::Confirm`，两者不混用。
- 超时、冲突、不可用和未确认都会在确认阶段结束后继续抓取，不会重试 OCR、重拍或改变抓取目标；识别结果不会绕过 `calibrated` 校验把未标定药名写入业务药名。

## 5. 唤醒提示与硬件交接

真实 KWS 与网页模拟唤醒共用一次张合提示；扩展固件须支持空爪位置控制并保持空载。空闲时按 `wake_feedback.open_rad` 张开，动作完成即闭合至 0 rad，与语音采集并行。`acquire(speech)` 的 `wake_detected` 缺省为 `false`；阶段、role 与 work_id 准入仍只走原 control 边界。grant 先更新 speech 并发送许可回复，再调用 `on_wake` 注册的进程内回调。模拟 ASR 与旧调用方缺省不触发提示，不新增服务、Topic、Action 字段或等待提示的许可状态。

| 实现 | 职责 |
| --- | --- |
| `InferenceControl::on_wake` / control 中的 grant | 返回 speech 许可后触发一次 Manager 回调；不调用硬件等待 |
| `task_manager_wake.cpp`：`start_gripper_feedback` | 提示启动时复用已准备、空载已知、停稳与新鲜空闲的硬件条件；允许固件默认位姿，不要求 ready；不满足则跳过 |
| `send_gripper_feedback` / `check_gripper_feedback` | 仅一条在途 GRIPPER；Open 完成并有新鲜空闲反馈后发送 Close；关闭完成后再交还硬件执行 |
| `hardware_ready_for_task` / 原 advance 入口 | 只允许本次 Manager 自有夹爪提示与任务准入重叠；已受理任务等待提示收尾，其他 ARM/LIFT 忙不放行 |
| `startup_prepare::prepare_standby` / 正常业务 finish | 启动只按需闭合空夹、保留默认位姿；正常空载返航由 HOME 恢复默认并闭夹，不追加 GRIPPER 提示 |

- 现场复核时，唤醒前与张合完成后应分别读到扩展 ARM STATUS 的 `holding=1`。仅有 `WAKE gripper finished success=1` 表示夹爪动作完成，不能单独证明持物状态。板端在张合后连续两次取药均读到 `holding=0`，需要核对 STM32 烧录版本。
- 配置位于实际 `fetch_config_file` 的 `wake_feedback` 段：`enabled` 缺省 `false`；`open_rad` 缺省 0.5，加载时一次校验为正有限数，闭合固定为 0 rad。包内模板与本地现场 YAML 显式启用；旧外部文件缺少该段时保持关闭。两个字段进入原 `startup_fields`，变更需要重启，不通过机械 profile reload 热切换。`inspect` 增加 `wake_feedback` 的 `enabled`、`open_rad`、`pending`、`phase`、`error`；`error` 是最近提示诊断，不改变推理 phase。
- 提示只有 None、Open、Close 三态及当前结果、发送源时刻；复用原 ArmCommand 位置命令、ARM/LIFT 订阅和现有 `step_timeout_sec` 的一次性期限。成功必须匹配 Action SUCCEEDED 且 MCU `result=3`、`reason/fault=0`，然后等待发送后的新鲜空闲反馈；不使用角度阈值或固定 sleep 替代 MCU 到位。明确拒绝或终态失败不再发送下一条；待真实空闲后释放提示占用，语音继续。结果未知或到期未确认只做诊断并保留硬件占用；迟到的真实结果按原回调继续交接，不自动重发。待执行业务仍保留其原 Active 与取消请求，不另存业务队列。
- 任务默认位姿与 ready 交接归[启动契约](startup.md)；受理后先等本次唤醒开合的真实结束，再开始任务 ready，导航恢复仍等原推理许可，不抢占 LLM。VAD/ASR/LLM 不等待上述动作，不增加 CPU 0～3 的模型工作或常驻线程；ARM 控制沿原 Manager 与 communication 资源。启动闭合属于原空载现场准备，不能在持物时运行准备。电机声对 VAD 与实际响应时延的影响待现场验证，不能把异步设计当作零声学影响的实测结论。

## 6. 配置与参数

### 6.1 核分配与 SDK 约束

| 工作 | 当前安排 |
| --- | --- |
| KWS / VAD / ASR | 分别为 CPU 1 单线程 / CPU 4（可 5）/ CPU 2～3、2 个 EP 线程，由输入参数负责 |
| YOLO / local LLM | YOLO 默认 CPU 0～3、4 个 EP 线程，启用 OCR 时启动入口选择 CPU 1～3、3 个 EP 线程；LLM 为 CPU 0～3、4 线程，按原许可交接 |
| CV / OCR | CV 独立使用 CPU 4/5、最高 5 Hz；文字核验默认关闭，启用后由 CPU 0 的原 worker 按事件串行执行 det/rec。核分配已在单盒板端测试中读回 |

launch 必须在加载库之前设置 `SPACEMIT_PERFER_CORE_ID=0,1,2,3`（SDK 原始拼写）与 `SPACEMIT_DISABLE_TCM=1`。当前共用 SpaceMIT ORT/EP 2.0.8、SpineRuntime 0.6.3 与 libllama 0.2.2；应用环境不能代替匹配的 SDK 补丁：

- `tools/cross/patches/asr-sensevoice-ep-affinity.patch`：使 AsrConfig → adapter/backend 的 EP 线程数与亲和性生效，避免只绑定外层线程而 EP 仍跨核。
- `tools/cross/patches/llama-0.2.2-honor-disable-tcm.patch`：`spacemit_spert_shared_buffer` 在 `use_tcm=false` 时返回空 scratch；只关闭 LLM 的 TCM，保留 IME/RVV 与 ASR/YOLO 的 TCM。4×128 KiB 映射仍可正常存在，映射数量不能说明谁在使用。
- `third_party/patches/spacemit-sensevoice-verbose-perf.patch`：使 SDK 的多行性能输出服从 verbose，产品 ASR 保留一句一行计时。

目标构建缺少 SDK 是真实失败，不能以 host 上未编译目标分支的 PASS 替代。运行升级需要同步 SDK、sysroot 与实际消费者；文档不提供未经验证的换库命令。历史多进程失败、同进程短测与 LLM scratch 补丁的证据见[语音与推理分析](../design/reviews/语音与推理分析.md)，不代表当前整机性能保证。

### 6.2 关键超时与开关

- `inference_auto_initialize`、`inference_enable_voice`、`inference_enable_yolo` 由统一 launch 设置；`enable_ocr` 缺省 `false`。
- 启动服务发现默认 30 秒；prepare/restart 默认 60 秒；短 Control/SetBool ACK 默认 500 ms（1～1000 ms）；CV 关闭 RPC 期限 2 秒。
- 补货确认使用 `limits.observation_timeout_sec`，默认 5 秒；超时后按预期药名继续抓取。

## 7. 验证状态与已知边界

- 完成 ACK 诊断与视觉失败交接已接入，同进程组合 AI 已随构建部署并完成正常模型短时运行与核分配读回；文字核验旁路已通过取送单盒实机测试，补货药名确认路径已接入源码，其真实模型、四类药盒与终端/网页联动的端到端验收仍待完成。
- 完成 ACK、视觉失败通知、异常组停止与真实消费者交叉构建已有实现与验证；模型异常注入、断连交错等故障注入尚未执行，未覆盖分支不视为通过。
- 「视觉 EP 与 OCR 耗时测量」尚未执行：计划复用现有 YOLO、OCR det 与 OCR rec 会话配置，在独立测试进程中分别运行当前权重。固定输入、模型版本与线程亲和性，YOLO 复用现有 `pre/infer/post` 统计，OCR 在测试程序中用临时时钟分别测量 det 与 rec 的预处理、`Session.Run` 与后处理。通过 ORT profile 与板端 SDK 支持的 EP profile/子图输出定位 provider、耗时算子、CPU 回退与格式转换；关闭追踪后比较稳态耗时，并按实际部署配置复测 YOLO 与 OCR 并发。这些数据只用于定位与选择模型候选，正式会话仍走原资源交接。方法设计见[K1 视觉 RVV 优化设计](../design/reviews/K1视觉RVV优化设计.md)。
- 尚缺真实硬件上的完整故障注入、长时连续运行与所有模型并发的端到端时序结果；相关分析见[语音与推理分析](../design/reviews/语音与推理分析.md)。
