# K1Muse 上位机软件

K1Muse 是基于进迭时空 K1（MUSE Pi Pro）、ROS 2 Humble 与 STM32 的药房盘点与取送机器人上位机代码。系统支持整仓/指定药品盘点、按药名多盒取送、药单领取、取药平台回收补货，以及可选的药盒文字（OCR）核验。

## 目录结构

| 路径 | 内容 |
| --- | --- |
| `ros2_ws/src/k1muse_interfaces` | 消息、Action 与服务接口定义 |
| `ros2_ws/src/k1muse_bringup` | 相机/导航/通信/组合 AI 启动与一次性准备节点 |
| `ros2_ws/src/k1muse_communication` | STM32 串口唯一所有者，ARM/LIFT Action 与原始里程计 |
| `ros2_ws/src/k1muse_manager` | 任务编排、动作元应用、推理许可、语音意图、库存与药单 |
| `ros2_ws/src/k1muse_perception` | YOLO/ByteTrack、深度融合、TF 变换、ArUco、CV 与 OCR |
| `ros2_ws/src/k1muse_voice` | ALSA 采音、KWS、VAD 与 SenseVoice ASR |
| `ros2_ws/src/k1muse_web` | 网页静态服务、web_operator、地图/仓库/药品目录工具 |
| `apps/k1muse_web` | TypeScript + Vite 浏览器前端源码 |
| `config/` | 脱敏后的运行配置、地图与自训练视觉模型；第三方模型下载说明见 `config/models/` |

## 主要功能与实现要点

- **补货接入 OCR 核验**：补货选中目标后，Manager 在正抓前登记该目标框的 OCR 识别，并把药名关键词传给 OCR。OCR 读出的文字与药品目录比对：
  - 命中预期药名：`source=ocr_confirmed`，按 OCR 确认的药名上架；
  - 唯一命中另一已知且已标定药品：`source=ocr_corrected`，按 OCR 读取的药名修正 YOLO 标签分类；
  - 未确认、文字冲突、OCR 不可用或超时：保留 YOLO 标签/配置覆写结果作为回退。
  - 新增阶段 `RestockOcrConfirm`，等待时间受 `limits.observation_timeout_sec` 约束；状态输出新增 `drug_source` 与 `ocr_confirmation` 字段，网页显示药名来源。
- **云端与本地 LLM 提示词更新**：`config/cloud_prompt.yaml` 与 `config/local_prompt.yaml` 同步为最新规则（取药、盘点、补货、药名规范化；云端保留药单号/手机尾号自然语序领取）。本地意图语法也加入 `restock`，本地与云端后端均支持补货语音指令。

## 配置目录

`config/` 中的配置已移除 API 口令、个人/测试记录（药单、库存快照）及板端绝对路径，所有模型、地图与 OCR 资源使用相对于上位机源码根目录（`2.上位机/源码文件/`）的路径：

```text
config/
├── cloud_api.yaml / cloud_prompt.yaml      云端意图配置与提示词（api_key 需自行填写）
├── local_llm.yaml / local_prompt.yaml      本地 Qwen3-0.6B 配置与提示词
├── voice_intent.yaml / voice_input.yaml    意图启动模式与采音/ASR 模型路径
├── drug_catalog.yaml                       药名、别名与 OCR 关键词
├── fetch.yaml / fetch-restock.yaml         取送配置与补货配置（fetch-restock 启用 restock）
├── survey.yaml / yolo.yaml / ocr.yaml      盘点、检测与 OCR 配置
├── depth.yaml / target_transform.yaml / cv.yaml / camera_front.yaml
├── voice_command.yaml / web.yaml
├── maps/                                   地图、标点与仓库布局
└── models/
    ├── vision/med4/                        自训练四类药盒 YOLO INT8 模型与标签（随源码提供）
    ├── ocr/                                README：PP-OCR 模型与字典下载地址（不随仓库分发）
    ├── kws/                                README：WenetSpeech KWS 模型下载地址（不随仓库分发）
    ├── vad/                                README：Silero VAD 模型下载地址（不随仓库分发）
    ├── asr/                                README：SenseVoice ASR 模型下载地址（不随仓库分发）
    └── llm/                                README：Qwen3-0.6B GGUF 下载地址（不随仓库分发）
```

> 除 `models/vision/med4/` 自训练模型外，其余模型均来自官方模型库，已通过 `.gitignore` 排除，不随仓库分发；下载地址、文件结构与放置路径见 `config/models/<目录>/README.md`。

## 运行

整机启动条件和已部署配置的检查方法见 [部署指南第 8 节](../../部署指南.md#8-启动与首次验收阶段-g) 和 [配置目录核对](../../部署指南.md#部署后核对配置目录)。以下命令从 `2.上位机/源码文件` 目录执行（`start_robot.sh` 会先切换到此目录，配置中的模型路径也相对此目录）：

```bash
# 启动时启用 OCR，并使用补货配置
ros2 launch k1muse_web robot.launch.py \
  config_dir:=config \
  fetch_config_file:=config/fetch-restock.yaml \
  warehouse_config_file:=config/maps/pharmacy.c9ec58cfa976.warehouse.json \
  survey_config_file:=config/survey.yaml \
  web_config:=config/web.yaml \
  camera_params_file:=config/camera_front.yaml \
  voice_input_params:=config/voice_input.yaml \
  voice_command_params:=config/voice_command.yaml \
  yolo_params:=config/yolo.yaml \
  ocr_params:=config/ocr.yaml \
  depth_params_file:=config/depth.yaml \
  target_transform_params_file:=config/target_transform.yaml \
  cv_params_file:=config/cv.yaml \
  enable_ocr:=true enable_voice:=true voice_backend:=config \
  start_at_origin_empty:=true
```

普通取送把 `fetch_config_file` 换为 `config/fetch.yaml`。云端意图需先在 `config/cloud_api.yaml` 填入 `api_key`；也可在网页“意图识别模式”页面配置。网页前端在 `apps/k1muse_web` 中执行 `npm ci && npm run build` 生成 `ros2_ws/src/k1muse_web/web/`。

## 构建说明

- 任务管理包依赖与当前固件匹配的 SO-101 逆解/标定文件（`ros2_ws/src/k1muse_manager/vendor/so101-ik/`），该目录未随展示仓库提供；缺失时 `test_grasp_plan` 自动跳过。
- `k1muse_manager/vendor/spacemit-llama-0.2.2/` 保留 SpaceMIT llama.cpp 公共头文件及上游许可证，用于本地意图编译。
- 感知与语音的 K1 构建依赖目标系统 RVV OpenCV、ONNX Runtime/SpaceMIT EP 及 SpaceMIT AI SDK，详见各包 `CMakeLists.txt`。
