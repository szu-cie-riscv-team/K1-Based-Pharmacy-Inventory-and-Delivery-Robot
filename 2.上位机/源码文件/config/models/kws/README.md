# KWS 唤醒模型（WenetSpeech 3.3M Zipformer）

本目录模型为 sherpa-onnx 的 WenetSpeech 3.3M Zipformer 关键词唤醒模型，不随本仓库分发，已被 `.gitignore` 忽略。

> 说明：SpaceMiT 官方模型库 `kws/` 目录当前提供的是 `xiaojin-v1` 等中文自定义唤醒词模型（<https://archive.spacemit.com/spacemit-ai/model_zoo/kws/>），与本项目使用的 `wenetspeech-3.3m` 模型不同；本项目实际使用 sherpa-onnx 发布的 WenetSpeech 3.3M 模型，需按以下 ModelScope 地址获取。

下载后目录结构应为：

```text
kws/
└── wenetspeech-3.3m/
    ├── encoder-epoch-12-avg-2-chunk-16-left-64.int8.onnx
    ├── decoder-epoch-12-avg-2-chunk-16-left-64.int8.onnx
    ├── joiner-epoch-12-avg-2-chunk-16-left-64.int8.onnx
    └── tokens.txt
```

## 下载地址

- ModelScope：<https://www.modelscope.cn/pkufool/sherpa-onnx-kws-zipformer-wenetspeech-3.3M-2024-01-01.git>

```bash
git lfs install
git clone https://www.modelscope.cn/pkufool/sherpa-onnx-kws-zipformer-wenetspeech-3.3M-2024-01-01.git /tmp/wenetspeech-3.3m
mkdir -p config/models/kws/wenetspeech-3.3m
cp /tmp/wenetspeech-3.3m/encoder-*.int8.onnx \
   /tmp/wenetspeech-3.3m/decoder-*.int8.onnx \
   /tmp/wenetspeech-3.3m/joiner-*.int8.onnx \
   /tmp/wenetspeech-3.3m/tokens.txt \
   config/models/kws/wenetspeech-3.3m/
```

参考：`config/voice_input.yaml` 的 `kws_*` 路径与包内 `wake_keywords.txt`。
