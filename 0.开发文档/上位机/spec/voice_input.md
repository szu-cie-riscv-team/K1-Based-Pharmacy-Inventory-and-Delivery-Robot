# 语音唤醒、分句与 ASR 规范

## 概述

语音输入链路负责 ALSA 采音、关键词唤醒（KWS）、语音活动检测（VAD）、单句切分和 SenseVoice 自动语音识别（ASR）。它由共享推理进程中的 `voice_input` 节点承担，按管理器的推理许可在 `wake_wait`、采音、VAD 和 ASR 阶段之间切换，并输出非空转写供意图节点处理。该链路不解析业务意图，也不直接向 Manager 提交任务。

## 1. 功能与范围

- 设备以 16 kHz、单声道、`S16_LE` 格式采集，每块 512 个样本，约 32 ms；按实际协商采样率核对是否为 16 kHz。采集缓冲区保留 10 块 pre-roll（约 320 ms），单句上限 10 s。
- 唤醒阶段仅运行 KWS；命中后停止 KWS 并向管理器申请 `speech` 许可。收到许可后启动 VAD，先等待安静帧，再接收一句语音；超过一句上限则丢弃并复位，不截断后悄悄执行。
- 一句语音结束后交给 ASR 单槽识别；识别文本通过 `/k1muse/voice/transcript` 发布，并通过管理器完成通知交还计算许可。语音输入不保存或回放跨唤醒音频，不识别暂停期间音频。
- 支持真实设备断开后的采集重建；重建期间暂停/监听请求由输入节点保存，重连失败不伪装恢复。
- 负责唤醒提示中的真实 KWS 标记传递：只有真实 KWS 命中触发的 `speech` 许可携带 `wake_detected=true`，模拟 ASR 交接不携带该标记。提示动作和硬件时序由 Manager 负责。

## 2. 实现结构

### 2.1 源码入口

| 位置 | 职责 |
| --- | --- |
| `ros2_ws/src/k1muse_voice/src/voice_input_node.cpp` | 构造、参数校验、模型文件检查、ALSA 打开、`capture`/`asr` 两个既有线程、控制服务和状态发布 |
| `src/voice_input_node.cpp`：`capture_loop()`、`begin_wake()`、`end_speech()`、`read_frame()` | KWS/VAD 启停、采集分句、暂停处理和采集错误恢复 |
| `src/voice_kws.cpp`、`include/k1muse_voice/voice_kws.hpp` | `VoiceKws::begin()`、`detect()`、`stop()`：复用常驻 `KeywordSpotter`，单线程 `Decode`；`stop` 销毁 stream 而非卸载模型 |
| `src/voice_input_core.cpp` | `UtteranceBuffer`、`clean_sensevoice_text()`：有界 pre-roll 和单句 PCM，清理模型标签与空白，不纠正药名 |
| `src/voice_input_node.cpp`：`asr_loop()`、`initialize_asr()` | ASR worker 初始化、预热和 `Recognize`，完成时发送 `asr_done` |
| `src/voice_input_node.cpp`：`request_grant()`、`send_control()`、`complete_prepare()` | 申请/交还阶段许可；单次完成 ACK、未决诊断和最近记录 |

`voice_input` 由 `ai_inference` 进程通过工厂创建；独立 `voice_input.launch.py` 只用于分段检查，不代替 Manager 和推理许可。语音模型路径和运行参数见 `config/voice_input.yaml`（节点参数文件）或 `ros2_ws/src/k1muse_voice/config/voice_input.yaml`。

### 2.2 阶段与状态

语音输入在运行中经历以下阶段：模型准备、`idle` 或 `wake_wait`、等待 speech 许可、VAD 收句、等待 ASR 槽、ASR 识别、完成通知。Manager 通过 `/k1muse/task/inference/control` 的 `work_id` 串联准备、许可与释放；语音输入自身通过 `/k1muse/voice/input/control` 的 `prepare` 接受 Manager 准备，并通过 `/k1muse/voice/input/set_listening` 接受监听开关。

## 3. 关键行为与接口

### 3.1 唤醒、VAD 与 ASR 流程

1. **准备**：`prepare` 先运行 KWS 32 块零音频和 VAD 初始化/零帧，再由 ASR worker 执行 1 秒零输入预热；模型常驻，后续用户计时不包含预热。
2. **待机**：`wake_wait` 只运行 KWS。KWS 命中后停止 KWS，向 Manager 申请 `speech` 许可；若 `request_grant()` 超过 1.5 s 未取得结果，超时部分按未决处理，迟到许可交还，不重放录音。
3. **收句**：收到许可后启动 VAD；先等待安静帧，再累积一句语音。单句最多 10 s；达到上限时丢弃并复位，不把截断内容送入 ASR。VAD 在 5 s 内未检测到起音时释放本次 speech。暂停或监听关闭后恢复时不补识别暂停期间音频。
4. **ASR**：一句结束后停止 VAD，将 PCM 交给 ASR 单槽；获得 `speech_done` 许可后调用 `Recognize()`。ASR 忙时继续读取 ALSA 并丢弃当前音频块，不积攒指令。识别异常按空结果结束该句，不把前后音频拼成一句。
5. **发布与交还**：非空转写先发布到 `/k1muse/voice/transcript`，随后携带原 `work_id` 通知管理器；Manager 恢复意图节点并交还计算许可。`send_control` 等待同 `request_id` 的接受回执，1.5 s 未决只记录日志和状态，不重放；迟到 ACK 仍按原回调处理。

实际语音交互按“唤醒词 → 短暂停顿 → 指令”组织；语音输入不做跨唤醒音频缓存，因此不能把唤醒前的指令尾音与唤醒后的片段拼接。暂停期间的音频不缓存，不补识别。

### 3.2 控制服务与状态

| 接口 | 行为 |
| --- | --- |
| `/k1muse/voice/input/control` `WebRequest`，`operation=prepare` | 只接受 Manager 调用并校验 `work_id`；相同 `work_id` 幂等。准备或重新初始化模型，失败沿原阶段错误报告 |
| `/k1muse/voice/input/control` `get_status` | 只读返回最近完成项的 `request_id`、`work_id`、`operation`、`arguments`、`status`、`error` 以及当前 `capture_error`；重连成功后清空 `capture_error` |
| `/k1muse/voice/input/set_listening` `SetBool` | 设置监听状态；正常响应由采集线程在当前 KWS/VAD 块结束并复位后发出，不以设置布尔变量代替真实停算 |
| `/k1muse/voice/transcript` `std_msgs/String` | Reliable/Volatile/KeepLast(1)，仅发布非空转写；随后由控制交接携带原 `work_id` 通知 ASR 完成 |

运行中设备重连期间，已准备的输入节点保存最新监听请求并回复成功，同时标记 `capture_reconnecting`，表示请求已记录但采集尚未恢复。采集线程终止时，暂停请求以 `capture_unavailable:` 确认，恢复请求被拒绝。阶段和完成状态同时通过 Manager 的推理控制交接；`request_grant` 最多等待 1.5 s，迟到的许可只交还，不触发录音。

### 3.3 采集设备重连

当 `snd_pcm_recover` 返回 `-ENODEV`、`-ENXIO`、`-EBADFD` 或 `-EIO` 时，采集线程关闭旧句柄，在原线程监听 ALSA 设备节点的创建、移入和属性变化事件，先立即尝试重开；失败后只在设备事件到来时再次打开原 `capture_device`。重开后重建 16 kHz 单声道 `S16_LE` 采集，并从新帧开始接收音频。

重连会丢弃当前被中断的 VAD 语段并释放 `speech` 许可；已经移交给 ASR 的语段继续识别。等待唤醒时重建 KWS 流，暂停时保持停算，退出时解除阻塞。其他采集循环异常隔离在输入线程内，不退出整个 AI 进程。

### 3.4 唤醒提示与日志

- 仅真实 KWS 命中触发的 `acquire(speech)` 携带 `wake_detected=true`。Manager 先回复 speech 许可，再异步执行空夹提示；`voice_input` 不订阅动作结果、不等待夹爪、不新开线程或增加音频静音窗口。模拟 ASR 交接不携带该标记，因此不触发真实唤醒提示路径。
- ASR 每句输出一行日志：`ASR ... ms | audio=... s | rtf=... | result="..."`，异常行同样包含 `audio` 和 `rtf`。`steady_clock` 只计 `Recognize()` 的 SDK 调用时间，不含录音、VAD、许可、文本清理和派发。`audio` 为实际传入 `Recognize()` 的 PCM 样本数除以 16000，包含分句保留的 pre-roll 和静音；`RTF = 识别耗时秒数 / 音频秒数`，例如 1 秒处理 4 秒音频为 0.25，不代表整个语音链路延迟。
- `enable_perf_stats` 只控制 KWS 命中批次的性能日志，不是 KWS 整体 CPU 或 RTF 计时。

## 4. 配置与参数

`config/voice_input.yaml`（节点 `voice_input`）当前主要参数：

| 参数/资源 | 当前值及约束 |
| --- | --- |
| `capture_device` | 当前配置为 `plughw:CARD=Y1076,DEV=0`；默认构造为 `plughw:0,0`，设备更换后需重启 |
| `kws_cpu`、`kws_threshold`、`wake_command_timeout_ms` | 1、0.25、5000 ms；KWS 限 CPU0～3 |
| `vad_cpu`、`vad_trigger_threshold`、`vad_stop_threshold` | 4（可用 4 或 5）、0.50、0.35；约束 `0 < stop < trigger ≤ 1` |
| `asr_cpu_ids` | `[2, 3]`；两个不同 CPU0～3，且不占用 KWS 核；同时用于线程亲和性和 SDK EP 配置 |
| KWS 模型 | `config/models/kws/wenetspeech-3.3m/` 下 encoder、decoder、joiner INT8 ONNX 和 `tokens.txt`；`kws_keywords_file` 为空时解析包内 `wake_keywords.txt` |
| VAD 模型 | `config/models/vad/silero/` 下的 `silero_vad.onnx` |
| ASR 模型 | `config/models/asr/sensevoice/` 下的 `model_quant_optimized.onnx`、`tokens.txt`、`am.mvn`；识别语言为中文 |
| `enable_perf_stats` | 启动只读，默认 `false`；只控制 KWS 命中批次日志 |

KWS 基于 sherpa-onnx（v1.13.1 系列接口）的流式关键字检测，CPU provider、1 线程、`max_active_paths=4`、`trailing_blanks=1`、`keywords_score=1`。关键词文件使用模型 token 加 `@显示名` 的形式，当前唤醒词为 `x iǎo s ài @小赛`，不能直接写任意中文；修改唤醒词不会自动改变导航口令的 `address_word`。修改设备、模型或核分配需要重启整个 AI/语音进程，没有热更新回调。

## 5. 验证状态与已知边界

- 当前实现已接入 ALSA 采集、KWS、VAD、SenseVoice ASR、权限交接、设备重连和完成通知；模型文件与资源路径按仓库相对配置加载。实际识别率、唤醒率、误唤醒、端到端延迟和 RTF 受麦克风、声学环境、模型和 CPU 负载影响，需要在目标设备上按实际口令复测。
- 已知边界：单句最长 10 s，超时丢弃而不是截断识别；VAD 5 s 内无起音释放本次 speech；暂停不补识别；设备重连丢弃被中断的当前句，不拼接前后音频。
- 已知边界：`request_grant` 和完成回执的 1.5 s 窗口只是控制交接等待，不是识别质量或任务完成期限；超时只记录未决，迟到回执沿用原请求。`ASR` 日志中的 RTF 仅覆盖 `Recognize()`，不能作为整条语音链路的延迟指标。
- 已知边界：KWS 和 ASR 的 CPU 核分配、模型路径、关键词文件与固件/推理库版本相关；启用 OCR 时共享推理进程的 CPU 分配还需遵循[OCR 规范](ocr.md)和[启动规范](startup.md)，不能仅修改单个语音 YAML 认定整体资源冲突已解决。
