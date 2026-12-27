# 运行配置与资源

本目录是可随仓库分发的运行配置与资源集合，路径均相对于上位机源码根目录（即本 `config/` 目录的上一级）。
启动 ROS 节点或 launch 时请从仓库根目录执行，例如 `config_dir:=config`。

## 已脱敏内容

- `cloud_api.yaml`：已移除 API 口令，`api_key` 为空；请在部署时填写或通过网页“意图识别模式”配置。
- `voice_intent.yaml`：默认启动模式改为 `rules`，不依赖外部服务；可改为 `cloud` / `local`。
- 未包含现场运行产生的 `prescriptions.json`（药单与手机尾号）和 `*.inventory.json`（库存快照）。
- 模型目录仅 `models/vision/med4/` 为项目自训练的四类药盒检测模型（随源码保留）；`models/ocr/`、`kws/`、`vad/`、`asr/`、`llm/` 下的模型来自官方模型库，不随仓库分发，下载地址见各子目录 `README.md`，并已在 `.gitignore` 中排除。

## 文件与路径

| 配置 | 引用资源 |
| --- | --- |
| `yolo.yaml` | `models/vision/med4/k1_320.q.onnx`、`labels.txt` |
| `ocr.yaml` | `models/ocr/PP-OCRv6_tiny_det_640x640.fp16.onnx`、`PP-OCRv6_tiny_rec_48x320.dynq.onnx`、`ppocrv6_tiny_dict.txt` |
| `voice_input.yaml` | `models/kws/wenetspeech-3.3m/`、`models/vad/silero/`、`models/asr/sensevoice/` |
| `local_llm.yaml` | `models/llm/Qwen3-0.6B-Q4_0.gguf` |
| `web.yaml` | `maps/` |
| `fetch.yaml` / `fetch-restock.yaml` | 取送 / 补货任务参数；补货启用时配合 `enable_ocr:=true` 与 `ocr.yaml` 使用 |
| `survey.yaml` | 盘点参数 |
| `drug_catalog.yaml` | 药名、别名与 OCR 关键词 |

`fetch-restock.yaml` 中 `restock.yolo_drug_map` 提供 YOLO 标签到规范药名的候选映射；启用 OCR 后，补货抓取前会先用文字识别确认或纠正药名（详见根目录 README）。
