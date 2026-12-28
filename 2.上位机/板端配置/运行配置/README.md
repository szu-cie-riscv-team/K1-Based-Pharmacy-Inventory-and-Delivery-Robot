# 板端运行配置（脱敏副本）

本目录保存上位机现场运行使用的 YAML 配置与地图文件，与 `../../源码文件/config/`（脱敏后的仓库配置）内容一致，便于评审直接查看板端配置项。模型权重文件不在此重复存放：自训练视觉模型位于 `../../源码文件/config/models/vision/med4/`；OCR/KWS/VAD/ASR/LLM 等官方模型按 `../../源码文件/config/models/<目录>/README.md` 下载。

## 文件说明

| 文件/目录 | 用途 |
| --- | --- |
| `fetch.yaml` / `fetch-restock.yaml` | 取送与平台回收补货配置（路径、对齐、抓取、交付、补货架层与正放参数） |
| `survey.yaml` | 盘点配置（扫描速度、匹配距离、边界与重扫参数） |
| `yolo.yaml` / `ocr.yaml` | 四类药盒 YOLO 检测与 OCR 模型/阈值配置 |
| `depth.yaml` / `target_transform.yaml` / `cv.yaml` | 深度融合、相机到机械臂 TF、ArUco/CV 参数 |
| `camera_front.yaml` | RealSense D435i 彩色/深度流配置 |
| `voice_input.yaml` / `voice_command.yaml` / `voice_intent.yaml` | 音频采集与语音指令/意图启动模式 |
| `cloud_api.yaml` / `cloud_prompt.yaml` | 云端意图接口配置（`api_key` 已脱敏为空）与系统提示词 |
| `local_llm.yaml` / `local_prompt.yaml` | 本地 Qwen3-0.6B 模型参数与系统提示词 |
| `drug_catalog.yaml` | 规范药名、别名与 OCR 关键词 |
| `web.yaml` | `web_operator` 与 Foxglove Bridge 参数 |
| `maps/` | 演示地图与仓库布局（`pharmacy.yaml`、`pharmacy.pgm`、`pharmacy.c9ec58cfa976.warehouse.json`、`pharmacy.c9ec58cfa976.points.yaml`） |

## 路径约定

- 本目录 YAML 中模型与地图使用相对于 [上位机源码根目录](../../源码文件/README.md)的路径，例如 `config/models/vision/med4/k1_320.q.onnx`、`config/models/ocr/...`、`config/models/kws/...`、`config/models/vad/silero/`、`config/models/asr/sensevoice/`、`config/models/llm/Qwen3-0.6B-Q4_0.gguf`、`config/maps`。
- [板端配置脚本](../../../4.开发工具/交叉编译/board/02_configure_board.sh) 默认将此处的 YAML 和地图分别复制到 `$HOME/k1muse_config` 和 `$HOME/maps`。[启动脚本](../系统配置/scripts/start_robot.sh) 从上位机源码根目录解析 `config/models/...`。整机启动时网页的 `maps_directory` 自动取任务仓库文件所在目录，见 [部署核对步骤](../../../部署指南.md#部署后核对配置目录)。
- 仓库与 `start_robot.sh`、`02_configure_board.sh` 统一使用 `pharmacy.*` 文件名（内容与 `map_id=c9ec58cfa976...` 保持一致）；若沿用旧板端的 `test2.*` 文件名，请按现场同步改名或在启动脚本中修改 `warehouse_config_file`。
- 现场运行产生的 `prescriptions.json`、`*.inventory.json` 等状态/测试数据未包含在本目录；`cloud_api.yaml` 中的 API 口令已清空，需在部署时自行填写。
