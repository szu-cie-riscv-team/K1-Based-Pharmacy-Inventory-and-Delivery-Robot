# 完整流程示例：200 train / 50 val / 500 calibration

本文按 320×320、4 类 `custom_only` 数据集示例说明从环境到部署包的完整步骤；实际命令、参数与验收范围以 [README](../README.md)、[使用说明](usage.md) 与 [验证记录](validation.md) 为准。使用 `replace_coco` 时还需准备原类回放和独立原类验证数据。

## 1. 准备环境

推荐使用 WSL2 Ubuntu 或 x86_64 Linux 主机。GPU 路线先在主机安装支持 WSL 的 Windows 驱动，再在 WSL 内用 `nvidia-smi` 与 PyTorch CUDA 张量运算验证；不要在 WSL 内另装 Linux 显卡驱动。[NVIDIA 官方指南](https://docs.nvidia.com/cuda/wsl-user-guide/index.html)

将本工具目录放在 Linux 文件系统（例如 `~/projects/k1-yolo`），数据和虚拟环境也放在同一文件系统，减少跨文件系统 I/O 开销。

```bash
cd ~/projects/k1-yolo
bash scripts/setup_env.sh --profile auto --install-system
```

脚本会建立独立训练/导出环境和量化环境；驱动问题与不支持的配置明确报错，指定 CUDA 时不静默切换 CPU。随后按 `configs/assets.json` 的固定 URL 和 SHA-256 下载预训练权重：

```bash
bash scripts/download_assets.sh --config config.yaml
```

## 2. 放入数据

```text
data/
├── raw/
│   ├── images/train/      # 200 张原始图像，例如 1024×1024
│   ├── images/val/        # 50 张原始图像
│   ├── labels/train/      # 对应 200 份 YOLO TXT，允许确认过的空标签
│   ├── labels/val/        # 对应 50 份标签
│   ├── classes.txt        # 类别名称，按局部 ID 顺序
│   └── groups.csv         # 图像相对路径与采集组，用于检查泄漏
└── calibration/images/    # 500 张校准图片，无需检测标签
```

原始图像保持只读；训练和校准时按目标分辨率执行同一 resize/letterbox。320×320 对 16:9 或 4:3 图像按比例缩放并填充；192×320 等矩形输入同样保持比例，不强行拉伸。

校准图片应覆盖真实部署场景，并检查与验证集重复/重叠；若使用验证图调量化，该验证指标不能作为独立最终验收。

## 3. 配置方案

复制完整模板并按需修改；fast 与 normal 示例分别见 `configs/fast-custom-4class.yaml` 与 `configs/normal-custom-4class.yaml`：

```bash
cp configs/fast-custom-4class.yaml config.yaml
```

核心片段：

```yaml
workflow:
  scheme: fast  # fast | normal
classes:
  mode: custom_only
  custom_names: [box_a, box_b, box_c, box_d]
model:
  input_hw: [320, 320]
data:
  source_dir: data/raw
  split_by: capture_group
  split:
    mode: provided
    expected_counts: {train: 200, val: 50, test: 0}
  calibration_source: directory
  calibration_dir: data/calibration/images
train:
  epochs: 200
  patience: 50
  batch: auto
  device: auto
quantize:
  calibration:
    max_samples: 500
```

`workflow.scheme` 自动选择架构与 XSlim 配方：fast 使用 `yolov8n_k1_fast`（43 Conv，RepConv + LeakyReLU）与 `p0/f3 + minmax + 0.9995`；normal 使用标准 YOLOv8n（63 Conv，C2f + SiLU）与 `p1/f2 + default`。如需调整方案默认值，修改 `config.example.yaml` 的 `workflow.profiles`。

`provided` 模式不重新划分已有 train/val/test，仅核对数量；此示例没有 test，独立测试标记为待补，不将 val 改名成 test。

## 4. 数据检查与预览

```bash
bash scripts/check_env.sh --config config.yaml
bash scripts/prepare_data.sh --config config.yaml
```

数据阶段检查实际张数、解码、标签缺失/越界、逐类图片及框数、跨集重复和采集组交叉；校准目录单独统计。生成实际划分清单、模型类别映射、`dataset.yaml`、数据报告和标注预览。

## 5. 训练

```bash
bash scripts/train.sh --config config.yaml --run-id RUN_ID
```

使用 200 张训练图更新权重，50 张验证图用于评估与选 best，500 张校准图不参与训练。记录实际 batch、设备、每轮损失和逐类指标，保存 `best.pt`、`last.pt`、参数快照与预测预览。增强不会把 200 张原图变成新的独立采集数据；断点续训使用同一 run-id 并将 `train.resume_from` 指向仍保留 optimizer 状态的 `last.pt`。

## 6. 导出与量化

```bash
bash scripts/export.sh --config config.yaml --run-id RUN_ID
bash scripts/quantize.sh --config config.yaml --run-id RUN_ID
```

导出选择 `best.pt`，固定 `batch=1`、输入 `[1,3,320,320]`、opset 17、九输出与类别通道 N，并做 PyTorch 数值对照。量化环境读取该 FP32 模型与最多 500 张校准图，生成官方 XSlim JSON 并显式设置 opset 17；保存 INT8 ONNX、日志与分析报告。fast 方案映射 SpaceMiT 公开 `spacemit-demo` 的 YOLOv8 xquant 配方（在 XSlim 2.1.2 中实现，不是与旧 Xquant 二进制等价复现）；normal 保留 `p1/f2 + default`。对比配方时使用同一校准清单。

## 7. 量化后评估与打包

```bash
bash scripts/evaluate.sh --config config.yaml --run-id RUN_ID
bash scripts/package.sh --config config.yaml --run-id RUN_ID
# 或一次执行：
bash scripts/run_pipeline.sh --config config.yaml --run-id RUN_ID --from train --to package
```

同一批验证图分别评估 FP32/INT8，采用一致的框解码与评估协议；报告逐类 AP、召回、模型大小与量化前后差异。模型包包含量化模型、`labels.txt`、`class_map.json`、推理配置、manifest、评估摘要与 K1 使用说明；FP32/checkpoint/完整日志保留在 `outputs`。

## 8. K1 验证与重复实验

将部署包复制到已安装配套官方 runtime 的 K1，先测单图推理与 EP 接管，再核对真实相机识别、延迟与内存。部署到当前 ROS 节点时模型需为 320×320 或 416×416 方形九输出，且 `labels.txt` 顺序与业务 `class_id` 映射一致；主机端量化成功不代表板端验收通过。

要对比 192×320 等尺寸，可复用同方案训练权重，修改 `export.input_hw` 后重新导出 → 按新尺寸校准 → 量化 → 验证 → K1 测量；若修改 `train.input_hw`，需建立新训练实验。仅修改部署阈值不需重训或重量化，但需重新评估；更换类别或网络结构通常需从训练开始。
