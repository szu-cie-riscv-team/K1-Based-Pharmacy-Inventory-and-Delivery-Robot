# 模型目录

本目录用于存放运行期下载的模型或参考模型，实际文件不随工具提交，已由 `.gitignore` 排除。

| 路径 | 内容 | 获取方式 |
| --- | --- | --- |
| `models/pretrained/yolov8n.pt` | Ultralytics 官方预训练权重 | 运行 `bash scripts/download_assets.sh --config config.yaml` 按 `configs/assets.json` 的固定 URL 下载并校验 SHA-256 |
| `models/reference/` | 可选的历史/公开参考模型 | 由使用者按需自行放入，仅用于 `tools/inspect_models.py` 等只读结构分析 |

- 训练 fast 方案时，`yolov8n_k1_fast` 只从标准 `yolov8n.pt` 迁移结构与通道匹配的输入 stem 和检测头张量；其余骨干/neck 权重按目标拓扑初始化。
- fast 与 normal 方案生成的 `best.pt`、`last.pt` 不可跨方案当 checkpoint 复用，见 `docs/usage.md`。
