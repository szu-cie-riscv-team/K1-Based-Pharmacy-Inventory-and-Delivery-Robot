# VAD 模型（Silero VAD）

本目录模型来自进迭时空（SpaceMiT）官方模型库，不随本仓库分发，已被 `.gitignore` 忽略。
下载后目录结构应为：

```text
vad/
└── silero/
    └── silero_vad.onnx
```

## 下载地址

- 直接下载：<https://archive.spacemit.com/spacemit-ai/model_zoo/vad/silero/silero_vad.onnx>
- 模型目录：<https://archive.spacemit.com/spacemit-ai/model_zoo/vad/silero/>

```bash
cd config/models/vad
curl -fLo silero_vad.onnx https://archive.spacemit.com/spacemit-ai/model_zoo/vad/silero/silero_vad.onnx
```

参考：`config/voice_input.yaml` 的 `vad_model_dir`。SpaceMiT 官方说明见 <https://github.com/spacemit-com/model-zoo-vad>。
