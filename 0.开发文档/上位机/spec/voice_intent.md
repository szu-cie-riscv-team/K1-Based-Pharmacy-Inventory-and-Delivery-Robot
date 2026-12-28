# 语音意图、模型后端与配置生效规范

## 概述

语音意图节点将 ASR 转写解析为结构化命令，并按当前模式分派给规则解析器、云端 LLM 或本地 LLM。规则模式使用有限句式和药品目录别名匹配；云端与本地模型均输出单键紧凑 JSON，支持取药、盘点和补货；云端额外支持药单领取的自然语序提取，本地模型不包含 `prescription_claim`。意图解析只决定业务请求及参数，实际任务受理、库存、导航和动作仍由 Manager 按对应规范校验。

## 1. 功能与范围

- 支持三种后端模式：`rules`（规则）、`cloud`（云端 API）和 `local`（本地量化模型）。默认启动模式保存在 `config/voice_intent.yaml`，可在启动参数中覆盖本次进程的启动选择。
- 常规单句支持取药、整仓/单药盘点、补货以及固定口令领取药单；规则模式支持单药取药（支持分趟）和两类盘点，不处理补货模型输出。
- 云端和本地模式共用同一紧凑 JSON 协议与解析器；本地模型使用 JSON grammar 约束输出结构，云端通过提示词和响应校验约束输出。两者在有效请求后都只向 Manager 提交一次目标业务请求。
- 取消任务和“小赛取消导航”等控制口令先于模型分派；固定药单领取口令也在所有后端分派之前处理。网络错误、模型错误、语义 `unknown`、格式错误和业务拒绝分别报告，不混为同一结果。
- 不实现多轮对话、语音播报（TTS）、药品目录的向量检索或任意问答。药品目录规范化由运行中的 Manager 快照和 VoiceCommand 已加载目录完成，模型不接收完整目录表。

## 2. 实现结构

### 2.1 代码入口

| 位置 | 职责 |
| --- | --- |
| `ros2_ws/src/k1muse_manager/src/voice_command_node.cpp`：`control()`、`on_transcript()` | 只接受 Manager 的 `accept_transcript(text, work_id)`；处理固定口令、取消快路径和模式分派；同文件包含规则解析、云端/本地请求、任务受理回调 |
| `src/voice_command_node.cpp`：`parse_voice_command()`、`apply_rules()`、`execute_command()` | 精确规则与单药数量提取，派发 `FetchDrug`、`SurveyWarehouse` 或 `NavigateToTask` |
| `src/voice_command_node.cpp`：`start_cloud()`、`start_local()`、`consume_cloud()` | 共用单槽 `VoiceCloudWorker`；generation 丢弃过时结果，结果回调完成业务派发 |
| `src/voice_command_node.cpp`：`request_fetch()`、`request_survey()`、`request_restock()`、`clear_goal()`、`request_task_cancel()` | Action/服务受理、反馈、真实终态及取消；不建立第二套业务执行器 |
| `src/voice_command_node.cpp`：`prepare_runtime()`、`request_restart()`、`finish_inference()` | 后端预热/检测、原 PID 进程重建、计算许可交还 |
| `src/voice_intent.cpp`、`include/k1muse_manager/voice_intent.hpp` | 严格 JSON 解析、配置加载、提示词/API 配置读写、原子替换、紧凑协议和本地 grammar |
| `src/voice_cloud.cpp` | 云端 curl/HTTPS 请求与单槽 worker；本地 llama 推理、grammar 和同步回收 |
| `src/voice_local.cpp`、`include/k1muse_manager/voice_local.hpp` | `LocalLlm`：官方模板、grammar、tokenize、前缀 KV、prefill/decode、候选优先采样和同步退出 |
| `ros2_ws/src/k1muse_voice/src/voice_input_node.cpp` | 真实转写发布、KWS/VAD/ASR 控制与 `work_id` 交接；见[语音输入规范](voice_input.md) |

### 2.2 处理主链

```text
voice_input 非空转写 + asr_done
  → Manager 推理许可交接 → voice_command.on_transcript(text)
  → 固定药单口令 / 取消任务或导航口令
  → rules：parse_voice_command → apply_rules
  → cloud：start_cloud → VoiceCloudWorker → HTTP 响应 → parse_voice_intent(cloud=true)
  → local：start_local → LocalLlm + grammar → parse_voice_intent(cloud=false)
  → request_fetch / request_survey / request_restock / 药单领取
  → 完成通知交还推理许可
```

正常链路不订阅 `/k1muse/voice/transcript` Topic 作为业务入口；转写仍发布到该调试 Topic，并写入 INFO 日志。`/k1muse/voice/intent/control` 继续服务于运行配置、预热/检测、重建和 Manager 专用 `prepare_runtime`、`accept_transcript`。

## 3. 关键行为与接口

### 3.1 规则模式

规则模式接受完整句式 `帮我拿<药名>` 或 `帮我拿<数量><单位><药名>`。数量支持 1、2、3 及“一、二、两、三”，单位支持“个、盒”；省略数量默认为 1。解析只去除 ASCII 空白和一次句末标点，并按当前药品目录的规范名或显式别名匹配，不做模糊纠错或拼音近似。规则解析必须命中已知药品，未知药名、模糊指代或复合指令返回 `unknown`。

规则模式还保留取消任务、`<address_word>取消导航` 和 `<address_word>去<点名>` 等控制/导航口令，`address_word` 默认“小赛”。取消口令先于业务解析处理；取消请求被接受不等于任务已停止，仍需等待真实终态。

### 3.2 固定药单口令

`on_transcript()` 在所有后端分派之前检查“领取药单”命令。完整口令为“领取药单 <单号>，手机尾号 <4 位>”，号段和尾号均支持阿拉伯数字及逐位中文数字（零/〇/洞=0、幺=1、两=2），保留前导零。有效口令只发送一次 `prescription_claim`，并立即交还本次计算许可，不等待取药任务完成。

固定口令解析失败时，云端模式将原句交给云端模型按自然语序提取；规则和本地模式提示用户按固定句式重说，不把失败口令降级为取药或 `unknown` 处理。云端提取的 `prescription_claim` 仍通过同一 Manager 领取请求提交，Manager 拒绝后不再调用模型。药单匹配、状态和结算规则见[Manager 工作流规范](manager_workflows.md)。

### 3.3 云端与本地紧凑输出

两个模型后端的输出均为单键 JSON 对象：

```json
{"fetch":[["酒精",2],["感冒灵颗粒",1]]}
```

| 键 | 约束 |
| --- | --- |
| `fetch` | 非空数组，每项为 `[非空药名, 正整数数量]`；客户端派发检查每项为正、全单总和不超过 255；同药由 Manager 合并 |
| `survey` | 字符串；空串表示整仓，非空字符串表示指定药名 |
| `restock` | 整数 `1`；明确要求“把取药台上的药放回货架”或开始补货时输出 |
| `unknown` | 整数 `0`；缺药名、数量/范围含糊、否定、仅查询、复合或非指令内容 |
| `prescription_claim` | **仅云端**；对象 `{order_no, phone_tail}`，两值均为非空数字字符串，手机尾号为四位；本地 grammar 不接受该键 |

对象必须恰有一个键，拒绝布尔值、浮点数、额外键、空 `fetch` 数组或错误长度。模型可以输出超出可执行容量的清单，以保持完整提取，随后由 `parse_voice_intent()` 和 `request_fetch()` 按容量拒绝整单；不会静默截断。`parse_voice_intent(text, cloud)` 对云端解析时允许 `prescription_claim`，本地和普通调用不允许；`unknown` 仅接受整数 0，`restock` 仅接受整数 1。

两个模型均应在一次推理中纠正能确定为同一种药的同音、近音或常见简称，例如“布洛分”或“布洛芬”可规范为“布洛芬胶囊”，“感冒零”可规范为“感冒灵颗粒”，“阿莫西林胶囊”可规范为“阿莫西林”，“九精”可规范为“酒精”。明确的规范名或别名也可原样输出，再由运行目录逐项精确归一化；不能确定的药名保留原词或输出 `unknown`。未知药名在派发时报告 `unsupported_drug`，整单拒绝。模型漏项或语义错误属于模型输出问题，不能被语法校验或接口受理自动修正。

### 3.4 本地模型的 grammar 与推理

`voice_intent_schema()` 生成 `anyOf` 四个闭合对象分支，每支只允许一个必填属性并禁止额外属性：

| 必填键 | grammar 约束 |
| --- | --- |
| `fetch` | 至少一项的数组，使用 `prefixItems` 表示定长药名与数量对；药名为非空字符串，数量为整数且最小 1 |
| `survey` | 字符串，空串表示整仓 |
| `restock` | 整数常量 1 |
| `unknown` | 整数常量 0 |

grammar 不约束业务容量上限：清单保留原始数量，由 `request_fetch()` 检查整单总量，由 Manager 按三载位分趟执行，从而避免模型把无法执行的请求截断成另一个请求。grammar 只保证字段形状、键名、枚举和整数约束，不保证自然语言意图、药名或数量的语义正确；原解析和派发校验保留。

本地推理使用 SpaceMIT llama 0.2.2 接口，模型为 `config/models/llm/Qwen3-0.6B-Q4_0.gguf`，CPU 0～3 四线程，`context_size=1024`、batch/ubatch 128、`mmap=false`、`flash_attention=auto`、`poll_level=0`、`max_tokens=96`，启动超时 60 s、单请求超时 10 s。推理仅使用 CPU，无 GPU、KV 或算子 offload；模板按官方 Jinja `enable_thinking=false`，采用 JSON grammar 和贪心采样。输入与输出预算不得超过上下文长度。

采样固定为贪心候选优先：从 logits 选最大值（同分保持 SDK 贪心首个 token），只将该候选交给原 JSON grammar 验证；合法则接受原链并推进一次，非法则调用原 grammar→贪心全词表路径并接受一次，避免重复推进语法状态。EOS 同样先验证，grammar 未满足时不得提前结束。每句沿原 sampler 重置，不扩展为温度采样或随机采样。保留公共前缀 KV，重算末输入 token 并删除旧尾，不保留整段聊天。输出达到 `max_tokens` 且未遇到 EOG 时按 `truncated` 失败；取消或超时不返回部分 JSON 作为成功。

### 3.5 云端模型与资源

云端使用复用 curl handle、HTTPS 校验、异步 DNS 和非 stream 请求，请求体 `temperature=0`、`response_format` 为 JSON object；DeepSeek 类型关闭 thinking。当前配置使用 `config/cloud_api.yaml` 中的模型与端点，`base_url` 后拼接 `/chat/completions`（若服务需要 `/v1`，应在 `base_url` 中预先包含）。默认连接超时 2 s、总请求 8 s、`max_tokens=256`；允许连接 1～5 s、总请求不超过 30 s 且不小于连接超时、输出 64～1024 tokens，响应上限 64 KiB。只接受 HTTP 成功、`finish_reason=stop` 且内容非空可解析的结果；不新增 HTTP 服务或自动重试。

云端提示词与本地提示词分别保存在 `config/cloud_prompt.yaml` 和 `config/local_prompt.yaml`，在对应后端加载，现场文件优先于 `.default.yaml` 模板：

- **云端提示词**：要求仅输出 JSON；支持 `fetch`、`survey`、`restock` 和 `unknown`，并支持 `prescription_claim`。明确领取药单或凭处方取药优先于直接取药；药单号和手机尾号可按自然语序颠倒，按含义提取为数字字符串，支持逐位中文数字转换并保留前导零；缺号、尾号非四位、归属不明、否定或仅查询必须输出 `unknown`，禁止猜号补位。提示词还给出药名同音/近音/简称规范示例、药品清单保留、数量不裁剪、省略数量为 1、同药合并和补货/查询否定规则。
- **本地提示词**：同样要求只输出一个 JSON 对象，覆盖取药、两类盘点、补货和 `unknown`；强调取药必须说出药名或别名，示例覆盖多药数量、同音药名和“九精”等归一化；范围或数量含糊、否定、混合任务和其他内容输出 `unknown`。本地提示词和 grammar **不包含** `prescription_claim`；固定药单口令仍通过第 3.2 节的前置分支处理。

### 3.6 业务派发与任务所有权

- `request_fetch(items)` 将清单组装为单个 `FetchDrug` Goal，按当前目录转换规范名；任一药名不在目录时整单拒绝并报告 `unsupported_drug`。`request_survey(drug)` 将空串或规范名传入 `SurveyWarehouse.Goal.drug_name`，一次只发一个 Goal。`request_restock()` 通过 `/k1muse/task/control` 的 `start_restock` 提交空参数，成功后记录任务 ID。
- 受理回调结束本次推理许可；`business_busy` 持续到整项取药、盘点和交付完成，不在一盒或一药结束时释放。意图节点不维护第二套任务状态，不重复提交 Goal。
- 通过 Humble 原 Goal UUID 做受理跟踪；5 s 未收到受理回执时发布 `unresolved` 和 `goal_id`，保留 busy 和原 Goal，不重发、不清除占用。迟到回执仍按原请求处理；`pending`、`accepted`、`rejected`、`terminal`、`unresolved` 沿 `inspect` 和状态 Topic 展示。
- 取消整项任务由 Manager 处理；缺服务时只取消本客户端持有的 Fetch/Survey handle，不取消其他客户端的任务。云端/本地单句失败不自动重复提交；语义 `unknown` 不额外调用模型。
- `last_intent` 在模型模式下展示紧凑清单、盘点、补货或 unknown；规则模式保留原诊断字段。`last_intent_backend`、`last_intent_duration_ms`、`last_error` 与推理许可状态一并在意图状态中展示。

### 3.7 失败、模式回退与重建

- 云端预热成功后，单次请求的网络、HTTP 或输出格式错误只结束本句，保留当前 `cloud` 模式和错误诊断，下一句继续走云端；云端请求失败不重试，也不自动执行规则。预热或检测失败时按原机制使用规则模式，不把保存模式值改写。
- 本地推理失败沿原路径释放后端并退出到 `rules`，对原句执行一次有限规则解析；语义拒绝不触发另一模型调用。过时 generation 的结果不解析、不派发；预热/检测的口令仅允许 `unknown`。
- `restart_node` 拒绝业务 busy，先申请 restart 许可，使旧 generation 失效并取消；`ai_inference` 在原 PID 中移除并析构 voice_command、join worker，再重建/预热并更换 `instance_id`；ASR/KWS/YOLO 实例保留。相同 request_id 返回原响应；旧模型完成销毁前不重用计算资源。改麦克风/SDK 环境需整组重启；独立 `voice_command.launch.py` 不具备同进程重建和完整共享环境。
- 云端请求使用参数允许范围；连接/总请求/输出 token 超限、响应为空、格式错误、`finish_reason` 非 `stop`、HTTP 非 2xx 以及 `truncated_response` 等均形成本句失败，不把不完整 JSON 作为成功。

## 4. 配置与参数

### 4.1 配置文件与生效

`voice_config_dir` 默认从 `config_dir` 派生，显式覆盖优先。该目录下的五个文件分别为：

| 文件 | 内容 |
| --- | --- |
| `voice_intent.yaml` | 保存的启动模式 `startup_mode`，取 `rules`、`cloud` 或 `local`；仓库交付配置默认 `rules` |
| `cloud_api.yaml` | 云端 API 类型、端点、模型、`api_key`、连接与请求超时、输出 token 上限；密钥留空或由网页/部署填写 |
| `cloud_prompt.yaml` | 云端 `system_prompt`，支持取药、盘点、补货及 `prescription_claim` 自然语序提取 |
| `local_llm.yaml` | 本地模型路径和线程、上下文、batch、采样与超时参数 |
| `local_prompt.yaml` | 本地 `system_prompt`，支持取药、盘点、补货和 `unknown`，不含 `prescription_claim` |

文件缺省时优先读取对应 `.default.yaml` 模板；现场文件存在时优先于模板。安装包不自动覆盖现场密钥、自定义提示词或模式。语音构造时加载这些文件，运行中不热加载；`voice_intent.yaml` 的保存值不等于当前进程实际模式。

`startup_mode_override` 来自 launch 的 `voice_backend` 映射（`config` 不覆盖，`local_llm` 映射 `local`，`cloud_llm` 映射 `cloud`），仅在本次进程启动时覆盖保存模式；重建 voice_command 后仍保留覆盖，不改写文件中的保存值。实际运行模式在预热/检测成功后可能从保存值回退到 `rules`。状态中的 `startup_mode`、`active_startup_mode` 和 `mode` 分别表示上次读取的保存值、启动选择和实际模式。

### 4.2 状态与配置操作

状态字符串 `/k1muse/voice/intent/status` 为 Reliable/TransientLocal/KeepLast(1)，变化时发布，字段包括 `instance_id`、`startup_mode`、`override`、`active_startup_mode`、`mode`、`restart_required`、`preparing`、`restarting`、`business_busy`、云端/本地状态、`last_error`、最后意图、后端与耗时以及 Manager 许可状态。

- 网页保存配置和提示词通过文件操作完成，不转发给 voice 的旧保存分支；`voice_intent_get` 读取文件，保存不要求 voice 在线，也不需要模型已加载或 API 已检测。
- `check_cloud` 在请求时读取最新保存的 API 和基础提示词作为本次检查快照，不热切换活动配置、不激活模式；检查结果只对应本次请求，网页保存后不能沿用旧检查结果。
- `voice_intent_set_mode` 只写下次启动的 `rules`/`cloud`/`local` 值，不以运行状态为前提；`restart_node` 和 `check_cloud` 仍依赖正在运行的 voice 节点、业务空闲和计算许可。
- 药品目录独立于这五个模型文件，由 Manager 加载并在准备时传给语音节点。修改目录需要重启 Manager 相关运行组；仅重建 voice 仍使用 Manager 已加载的目录快照。基础提示词不内嵌具体药名或目录，模型输出药名最终经运行目录归一化和可用性校验。

## 5. 验证状态与已知边界

- 当前实现已覆盖规则、云端和本地三后端；云端与本地均支持 `fetch`、`survey`、`restock`、`unknown`，云端额外支持 `prescription_claim`，本地 grammar 与本地提示词不包含药单自然语序领取。`config/cloud_prompt.yaml` 与 `config/local_prompt.yaml` 已按该分工更新，`config/voice_intent.yaml` 默认 `rules`，可在文件中或启动参数切换。
- 模型输出仍受提示词、采样和输入质量影响；grammar 只约束 JSON 形状，不保证药名、数量、盘点范围或补货意图的语义正确。实际语音识别、云端网络和本地 Qwen 模型表现需要在目标设备上分别复测，不能仅凭解析器测试或模拟输入宣称语义准确。
- 固定药单口令在本地模式下不依赖模型；本地模型不能自然抽取任意语序的药单号和尾号。若需要该能力，只能使用云端提示词和 `cloud` 模式，或使用固定口令路径。
- 云端失败不自动重试也不自动切规则，本地失败只回退一次规则；超量清单会整单拒绝，不截断执行。云端 API 密钥不进入日志或示例；节点只暴露 `api_key_set` 状态，省略密钥保存时保留旧值，显式空串才清除。
- 修改 `voice_intent.yaml`、云端/本地配置或提示词后需要重启相关运行组或重建 voice 节点；运行中的业务任务、Manager 药品目录快照和旧 generation 结果不会因网页保存而热切换。
