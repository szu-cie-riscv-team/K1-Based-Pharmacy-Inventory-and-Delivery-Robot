# 依赖与模型来源

- 本工具以 AGPL-3.0 分发，见 LICENSE。
- Ultralytics 8.3.200：<https://github.com/ultralytics/ultralytics/tree/v8.3.200> — AGPL-3.0 / 商业授权另议。作为训练框架依赖安装，不修改其源码。
- 官方 YOLOv8n 预训练权重：固定 URL、字节数与 SHA-256 见 `configs/assets.json`，许可说明见 <https://www.ultralytics.com/license>。下载权重不随本目录提交。
- SpacemiT XSlim 2.1.2：<https://github.com/spacemit-com/xslim> — Apache-2.0。通过官方命令行工具执行静态量化，不包含私有替代量化器。
- PyTorch / torchvision：<https://pytorch.org/get-started/previous-versions/>，CPU/cu126 wheel 从 PyTorch 官方索引下载。
- ONNX 与 ONNX Runtime：<https://onnx.ai/> 与 <https://onnxruntime.ai/>。主机 CPU runtime 与板端 SpacemiT runtime 分开管理。
- 历史参考模型的静态图检查记录见 `docs/research/reference-models.json`；参考模型本身不随本目录分发。
- 使用者自行提供数据集；数据来源与许可应随数据集清单记录。
