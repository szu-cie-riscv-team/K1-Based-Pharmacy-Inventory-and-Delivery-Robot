# k1muse_voice

`k1muse_voice` 提供 K1 上的单次唤醒语音输入链：ALSA 采音 → KWS 唤醒 → Silero VAD 分句 → SenseVoice ASR，转写文本经 `/k1muse/voice/transcript` 交给 `k1muse_manager` 的意图节点。本包只做音频采集与识别，不直接提交业务任务。

## 结构

| 文件 | 职责 |
| --- | --- |
| `src/voice_input_node.cpp` | 节点 `voice_input`：参数、ALSA 采集线程、KWS/VAD/ASR 工作线程、服务与话题 |
| `src/voice_input_main.cpp` | `voice_input` 可执行程序入口（也可由共享 `ai_inference` 进程构造节点） |
| `src/voice_input_core.cpp`、`include/k1muse_voice/voice_input_core.hpp` | 音频帧缓冲、预录/最大句长限制、VAD 分段事件 |
| `src/voice_kws.cpp`、`include/k1muse_voice/voice_kws.hpp` | sherpa-onnx KWS 封装与关键词配置 |
| `launch/voice_input.launch.py` | 单独启动语音输入节点 |
| `config/voice_input.yaml` | 采音、KWS/VAD/ASR 模型与 CPU 分配 |
| `config/wake_keywords.txt` | 默认唤醒词（`@小赛`） |

## 节点接口（`voice_input`）

参数（`config/voice_input.yaml`，启动时只读）：

| 参数 | 默认/示例 | 说明 |
| --- | --- | --- |
| `enable_perf_stats` | `false` | 是否输出分段计时日志 |
| `capture_device` | `plughw:CARD=Y1076,DEV=0` | ALSA 采音设备（16 kHz、单声道、S16_LE、512 样本/帧=32 ms） |
| `kws_encoder_model` / `decoder` / `joiner` | `config/models/kws/wenetspeech-3.3m/*.onnx` | sherpa-onnx KWS 模型 |
| `kws_tokens_file` | `config/models/kws/wenetspeech-3.3m/tokens.txt` | KWS 词表 |
| `kws_keywords_file` | 空 | 空则使用包内 `config/wake_keywords.txt` |
| `kws_threshold` | `0.25` | 唤醒阈值 |
| `wake_command_timeout_ms` | `5000` | 唤醒后等待指令超时 |
| `vad_model_dir` | `config/models/vad/silero/` | Silero VAD 模型目录（含 `silero_vad.onnx`） |
| `vad_trigger_threshold` / `vad_stop_threshold` | `0.50 / 0.35` | VAD 起止阈值 |
| `asr_model_dir` | `config/models/asr/sensevoice/` | SenseVoice 模型目录（`model_quant_optimized.onnx`、`tokens.txt`、`am.mvn`） |
| `kws_cpu` / `asr_cpu_ids` / `vad_cpu` | `1` / `[2,3]` / `4` | 工作线程绑核 |
| `transcript_topic` | `/k1muse/voice/transcript` | 转写结果话题 |

发布/订阅/服务：

| 接口 | 类型 | 说明 |
| --- | --- | --- |
| `/k1muse/voice/transcript` | 发布 `std_msgs/String` | ASR 得到的单句文本 |
| `/k1muse/voice/input/control` | 服务 `WebRequest` | `get_status`；Manager 用 `prepare` 接收 work_id 并启动/恢复语音准备；网页调试用 `simulate_kws` 模拟唤醒 |
| `/k1muse/voice/input/set_listening` | 服务 `std_srvs/SetBool` | 由 Manager 推理许可开启/关闭监听 |
| `/k1muse/task/inference/control` | 客户端 `WebRequest` | 向 Manager 上报语音段/ASR 完成事件（`speech_done`、`asr_done` 等） |

## 工作流程

1. **listen / 待机**：`set_listening(true)` 且 Manager 许可 `wake_wait` 时，采集线程持续读 32 ms 音频帧并送入 KWS，直到命中唤醒词。
2. **语音段**：唤醒后在 `wake_command_timeout_ms` 内等待说话，使用 Silero VAD 划分语音段；帧缓冲保留约 10 帧预录并限制最大 10 秒句长。
3. **ASR**：语音段交给 SenseVoice（`asr_cpu_ids` 线程/EP），完成后通过推理控制接口上报完成并发布转写文本。
4. **许可交接**：Manager 通过 `InferenceControl` 在业务期间暂停语音输入（`input_enabled=false`），任务结束后恢复监听；节点本身不决定业务时机。
5. **错误边界**：ALSA 设备错误/断连在节点内记录 `capture_error`；设备事件重连/恢复逻辑按当前源码实现，重启后可重新接收唤醒（板端实测状态见项目交接文档，展示仓库不包含内部测试记录）。

## 构建与测试

- 目标侧依赖：ALSA、SpaceMIT AI SDK（SenseVoice/VAD）、sherpa-onnx KWS、ONNX Runtime；CMake 在缺少 SDK 时仅构建核心库/测试，不构建 `voice_input` 节点（RISC-V 目标需要完整依赖）。
- 主机/目标 `colcon build --packages-select k1muse_voice`；测试 `test_voice_input_core`（缓冲/分句核心）与 `test_voice_input_launch`。
- 单独运行：

```bash
ros2 launch k1muse_voice voice_input.launch.py params_file:=config/voice_input.yaml
```

（通常由 `k1muse_bringup/launch/ai.launch.py` 以共享进程方式启动。）
