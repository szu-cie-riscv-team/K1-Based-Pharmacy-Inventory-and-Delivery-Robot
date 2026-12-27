# ASR 模型（SpacemiT SenseVoice）

本目录模型来自进迭时空（SpaceMiT）官方模型库，不随本仓库分发，已被 `.gitignore` 忽略。
下载并解压后目录应包含：

```text
asr/
└── sensevoice/
    ├── model_quant_optimized.onnx
    ├── tokens.txt
    └── am.mvn
```

## 下载地址

- 模型压缩包：<https://archive.spacemit.com/spacemit-ai/model_zoo/asr/sensevoice.tar.gz>

```bash
cd config/models/asr
curl -fLO https://archive.spacemit.com/spacemit-ai/model_zoo/asr/sensevoice.tar.gz
tar -xzf sensevoice.tar.gz
rm sensevoice.tar.gz
```

参考：`config/voice_input.yaml` 的 `asr_model_dir`。SpaceMiT 官方说明见 <https://github.com/spacemit-com/model-zoo-asr>。
