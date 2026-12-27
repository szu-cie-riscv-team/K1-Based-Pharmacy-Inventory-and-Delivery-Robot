# 模型目录

本目录存放 K1Muse 上位机运行所需的模型资源。

## 随仓库提供的自训练模型

- `vision/med4/`：四类药盒检测模型（YOLOv8n 四类药物，K1 INT8，`k1_320.q.onnx`）与 `labels.txt`，为本项目训练产物，随源码提供。

## 第三方模型（不随仓库分发）

以下模型均从官方模型库下载，文件体积较大，已通过仓库根目录 `.gitignore` 排除；每个子目录的 `README.md` 给出对应下载地址与放置结构：

| 目录 | 模型 | 下载来源 |
| --- | --- | --- |
| `ocr/` | PP-OCRv6 Tiny 检测/识别模型与字典 | SpaceMiT `model_zoo` vision/ppocr 与 `model-zoo-vision` 字典 |
| `kws/` | WenetSpeech 3.3M Zipformer KWS（INT8） | sherpa-onnx ModelScope 模型仓库（见 `kws/README.md`） |
| `vad/` | Silero VAD | SpaceMiT `model_zoo` vad |
| `asr/` | SpacemiT SenseVoice | SpaceMiT `model_zoo` asr |
| `llm/` | Qwen3-0.6B-Q4_0 GGUF | SpaceMiT `model_zoo` llm |

各配置中的模型路径均相对源码根目录，例如 `config/models/ocr/...`、`config/models/llm/Qwen3-0.6B-Q4_0.gguf`；下载后保持 README 中的目录结构即可直接运行。
