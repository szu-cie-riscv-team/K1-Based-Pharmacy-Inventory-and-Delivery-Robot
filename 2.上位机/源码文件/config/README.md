# 运行配置与资源

本目录是可随仓库分发的运行配置与资源集合，路径均相对于上位机源码根目录（即本 `config/` 目录的上一级）。
手动启动时先进入 [上位机源码根目录](../README.md#运行)，再使用 `config_dir:=config`。通过板端脚本启动时，运行 YAML 默认取自 `$HOME/k1muse_config`，详见 [部署后的路径核对](../../../部署指南.md#部署后核对配置目录)。

## 已脱敏内容

- [cloud_api.yaml](cloud_api.yaml)：已移除 API 口令，`api_key` 为空；请在部署时填写或通过网页“意图识别模式”配置。
- [voice_intent.yaml](voice_intent.yaml)：默认启动模式改为 `rules`，不依赖外部服务；可改为 `cloud` / `local`。
- 未包含现场运行产生的 `prescriptions.json`（药单与手机尾号）和 `*.inventory.json`（库存快照）。
- 模型目录仅 `models/vision/med4/` 为项目自训练的四类药盒检测模型（随源码保留）；`models/ocr/`、`kws/`、`vad/`、`asr/`、`llm/` 下的模型来自官方模型库，不随仓库分发，下载地址见各子目录 `README.md`，并已在 `.gitignore` 中排除。

## 文件与路径

| 配置 | 引用资源 |
| --- | --- |
| [yolo.yaml](yolo.yaml) | `models/vision/med4/k1_320.q.onnx`、`labels.txt` |
| [ocr.yaml](ocr.yaml) | `models/ocr/PP-OCRv6_tiny_det_640x640.fp16.onnx`、`PP-OCRv6_tiny_rec_48x320.dynq.onnx`、`ppocrv6_tiny_dict.txt` |
| [voice_input.yaml](voice_input.yaml) | `models/kws/wenetspeech-3.3m/`、`models/vad/silero/`、`models/asr/sensevoice/` |
| [local_llm.yaml](local_llm.yaml) | `models/llm/Qwen3-0.6B-Q4_0.gguf` |
| [web.yaml](web.yaml) | `maps/` |
| [fetch.yaml](fetch.yaml) / [fetch-restock.yaml](fetch-restock.yaml) | 取送 / 补货任务参数；补货启用时配合 `enable_ocr:=true` 与 [ocr.yaml](ocr.yaml) 使用 |
| [survey.yaml](survey.yaml) | 盘点参数 |
| [drug_catalog.yaml](drug_catalog.yaml) | 药名、别名与 OCR 关键词 |

[fetch-restock.yaml](fetch-restock.yaml) 中 `restock.yolo_drug_map` 提供 YOLO 标签到规范药名的候选映射；启用 OCR 后，补货抓取前会先用文字识别确认或纠正药名（见 [补货与文字核验](../../../赛事佐证材料导航.md#回收补货与文字核验)）。


## 演示货架与识别标签

[地图](maps/pharmacy.yaml)、[点位](maps/pharmacy.c9ec58cfa976.points.yaml) 和 [仓库布局](maps/pharmacy.c9ec58cfa976.warehouse.json) 使用同一地图 ID，前 12 位为 `c9ec58cfa976`。布局以货架 A 第 1 层为锚点。下表对应仓库配置第 7 版，层高取自 `height_m`，数量由盘点或库存管理单独维护。

| 货架与层号 | 层高 | 左 / 右 ArUco ID | 规范药名 | YOLO 标签 |
| --- | --- | --- | --- | --- |
| A / 1 | 0.30 m | 0 / 1 | 酒精 | `jiujing` |
| A / 2 | 0.60 m | 2 / 3 | 感冒灵颗粒 | `ganmaoling` |
| B / 1 | 0.30 m | 4 / 5 | 阿莫西林 | `amoxilin` |
| B / 2 | 0.60 m | 6 / 7 | 布洛芬胶囊 | `buluofen` |

[模型标签文件](models/vision/med4/labels.txt) 按模型输出顺序排列。核对某一层时，用该层的 `fetch.class_id` 在 [补货映射](fetch-restock.yaml) 中查找药名，再到 [药品目录](drug_catalog.yaml) 核对别名与 OCR 关键词。
