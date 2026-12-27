# OCR 模型（PP-OCRv6 Tiny）

本目录模型来自进迭时空（SpaceMiT）官方模型库，不随本仓库分发，已被 `.gitignore` 忽略。
下载后请保持以下文件名与位置：

```text
ocr/
├── PP-OCRv6_tiny_det_640x640.fp16.onnx
├── PP-OCRv6_tiny_rec_48x320.dynq.onnx
└── ppocrv6_tiny_dict.txt
```

## 下载地址

- 检测模型：<https://archive.spacemit.com/spacemit-ai/model_zoo/vision/ppocr/PP-OCRv6_tiny_det_640x640.fp16.onnx>
- 识别模型：<https://archive.spacemit.com/spacemit-ai/model_zoo/vision/ppocr/PP-OCRv6_tiny_rec_48x320.dynq.onnx>
- 字典文件：<https://raw.githubusercontent.com/spacemit-com/model-zoo-vision/main/assets/labels/ppocrv6_tiny_dict.txt>
  （位于 SpaceMiT `model-zoo-vision` 仓库 `assets/labels/ppocrv6_tiny_dict.txt`）

```bash
cd config/models/ocr
curl -fLO https://archive.spacemit.com/spacemit-ai/model_zoo/vision/ppocr/PP-OCRv6_tiny_det_640x640.fp16.onnx
curl -fLO https://archive.spacemit.com/spacemit-ai/model_zoo/vision/ppocr/PP-OCRv6_tiny_rec_48x320.dynq.onnx
curl -fLo ppocrv6_tiny_dict.txt https://raw.githubusercontent.com/spacemit-com/model-zoo-vision/main/assets/labels/ppocrv6_tiny_dict.txt
```

参考：`config/ocr.yaml`。
