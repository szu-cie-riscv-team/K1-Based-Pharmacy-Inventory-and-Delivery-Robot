# 本地 LLM 模型（Qwen3-0.6B-Q4_0）

本目录模型来自进迭时空（SpaceMiT）官方模型库，不随本仓库分发，已被 `.gitignore` 忽略。
下载后文件应为：

```text
llm/
└── Qwen3-0.6B-Q4_0.gguf
```

## 下载地址

- 模型文件：<https://archive.spacemit.com/spacemit-ai/model_zoo/llm/Qwen3-0.6B-Q4_0.gguf>
- 模型目录：<https://archive.spacemit.com/spacemit-ai/model_zoo/llm/>

```bash
cd config/models/llm
curl -fLO https://archive.spacemit.com/spacemit-ai/model_zoo/llm/Qwen3-0.6B-Q4_0.gguf
```

参考：`config/local_llm.yaml`。SpaceMiT 官方说明见 <https://github.com/spacemit-com/model-zoo-llm>。
