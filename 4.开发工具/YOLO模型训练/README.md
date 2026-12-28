# K1 YOLO 模型训练与量化工具

面向 SpacemiT K1（K1Muse 上位机视觉模块）的 YOLO 检测模型训练与部署工具。输入 YOLO 格式标注数据，输出可直接在 K1 端加载的静态 INT8 九输出 ONNX 部署包，覆盖数据检查与划分、训练、导出、官方 XSlim 量化、精度评估和打包全流程。

工具同时提供两套可切换的训练方案：

- **`fast`（默认）**：针对 K1 优化的轻量架构 `yolov8n_k1_fast`，减少卷积层数与通道宽度，使用 RepConv 训练分支 + 部署重参数化、LeakyReLU(0.1)，配套 `p0/f3 + minmax + 0.9995` 量化配方。
- **`normal`**：标准 Ultralytics YOLOv8n（C2f/SiLU），保留官方示例 `p1/f2 + default` 量化配方，作为精度与兼容性基线。

两套方案共用同一份数据、训练、导出、量化、评估和打包接口，通过 `workflow.scheme` 选择，无需修改代码。

## 1. 核心特性

| 能力 | 说明 |
| --- | --- |
| 双方案训练 | `workflow.scheme: fast \| normal`；fast 为 K1 优化拓扑，normal 为标准 YOLOv8n |
| 固定部署合同 | opset 17、静态 batch=1、输入 `[1,3,H,W]`、RGB letterbox（填充 114、1/255）、`reg_max=16`、三尺度九输出 |
| 类别处理 | `custom_only` 紧凑 N 类检测头；`replace_coco` 保留部分 COCO 类别并替换指定槽位（支持原类回放与独立验证集） |
| 数据质量检查 | 标签/框/类别校验、按采集组隔离划分、跨集重复检查、确认背景支持、校准集独立管理 |
| 可复现流水线 | 阶段级缓存、输入/源码哈希失效、断点续训、`--force` 归档重跑、完整配置与产物快照 |
| 官方量化链路 | 调用 SpacemiT XSlim 2.1.2 完成静态 INT8 PTQ，显式锁定 opset 17，保存校准清单、日志与分析报告 |
| 统一评估协议 | FP32 与 INT8 使用同一九输出解码与 COCO-style 评估，逐类输出 AP/precision/recall |
| 交付包 | 自动生成模型、标签、类别映射、推理配置、manifest、评估摘要及独立 N 类推理脚本 |

`fast` 与 `normal` 的差异：

| 项目 | `fast` | `normal` |
| --- | --- | --- |
| 模型结构 | `yolov8n_k1_fast`：31 层近似拓扑，骨干通道 16/32/64/96/128 | 标准 Ultralytics YOLOv8n |
| 卷积与激活 | RepConv（部署时融合为 Conv）+ LeakyReLU(0.1)，43 Conv / 37 LeakyReLU | C2f + SiLU，63 Conv |
| XSlim 配方 | `precision_level=0`、`finetune_level=3`、`minmax`、`max_percentile=0.9995` | `precision_level=1`、`finetune_level=2`、`default` |
| 适用场景 | K1 端低延迟部署默认路线 | 精度基线、标准模型兼容性对照 |

## 2. 流水线

```text
setup_env → check_env → download_assets → prepare_data → train → export → quantize → evaluate → package
                                                        └──────── run_pipeline 按阶段起止执行 ────────┘
```

产物写入 `outputs/<project>/<run-id>/<stage>/`；最终部署包写入 `dist/<project>/<run-id>/` 并生成 ZIP。

各阶段职责：

1. **环境**：分别建立训练/导出与量化两套独立虚拟环境，固定依赖版本并保存解析结果。
2. **数据**：检查图像与标签，按采集组划分 train/val/test，生成类别映射、`dataset.yaml`、校准清单和数据报告。
3. **训练**：加载预训练权重、训练与早停、逐类验证，保存 `best.pt`、`last.pt` 和参数快照。
4. **导出**：按固定合同导出 FP32 ONNX，并做 ONNX checker、结构检查与 PyTorch 数值对照。
5. **量化**：生成 XSlim 配置并调用官方 XSlim 2.1.2 执行静态 INT8 量化。
6. **评估**：同一解码与 NMS 协议评估 FP32/INT8，报告逐类 AP、召回、模型大小和量化前后差异。
7. **打包**：生成含模型、标签、配置、manifest、评估结果和独立推理脚本的部署包与 ZIP。

## 3. 目录结构

本工具位于 `robo_k1/4.开发工具/YOLO模型训练/`，与 `robo_k1/4.开发工具/交叉编译/` 并列。以下均为相对本目录的路径。

```text
4.开发工具/YOLO模型训练/
├── README.md                     # 本文件
├── config.example.yaml           # 完整配置模板
├── configs/
│   ├── fast-custom-4class.yaml   # fast 方案 + 4 类自定义数据示例
│   ├── normal-custom-4class.yaml # normal 方案 + 4 类自定义数据示例
│   ├── replace-coco.yaml         # COCO 保留类 + 自定义槽位替换示例
│   └── assets.json               # 预训练权重固定 URL、字节数与 SHA-256
├── scripts/                      # 环境、资产、各阶段与流水线入口
├── src/k1_yolo/                  # 核心实现（配置、数据、架构、训练、导出、量化、评估、打包）
│   └── models/yolov8n_k1_fast.yaml
├── tools/
│   ├── inspect_models.py         # ONNX 图结构只读审计
│   └── run_k1.py                 # 部署包内独立 N 类推理入口模板
├── tests/                        # 关键行为合约测试与合成 smoke 数据生成器
├── requirements/                 # 训练、量化、检查与测试依赖及版本锁
├── docs/                         # 使用说明、架构、验证记录与调研
├── data/                         # 使用者数据放置目录（原始数据不入库）
├── models/                       # 预训练与参考模型放置目录（权重不入库）
├── THIRD_PARTY.md                # 第三方依赖与模型来源
├── LICENSE                       # AGPL-3.0
└── pyproject.toml
```

## 4. 快速开始

运行环境为 x86_64 Linux 或 WSL2 Ubuntu，Python 3.11/3.12（引导环境可为 3.10）。训练/量化在主机完成，K1 只作为部署目标。

```bash
# 1. 安装依赖并建立独立的训练/量化环境
bash scripts/setup_env.sh --profile auto

# 2. 复制配置模板并选择方案（fast 或 normal）
cp config.example.yaml config.yaml
#    或从示例起步：
cp configs/fast-custom-4class.yaml config.yaml
cp configs/normal-custom-4class.yaml config.yaml

# 3. 下载并校验官方 YOLOv8n 预训练权重
bash scripts/download_assets.sh --config config.yaml

# 4. 按 data/README.md 准备数据后，运行完整流水线
bash scripts/run_pipeline.sh --config config.yaml --run-id RUN_ID --from prepare --to package
```

按阶段单独执行：

```bash
bash scripts/check_env.sh --config config.yaml
bash scripts/prepare_data.sh --config config.yaml --run-id RUN_ID
bash scripts/train.sh --config config.yaml --run-id RUN_ID
bash scripts/export.sh --config config.yaml --run-id RUN_ID
bash scripts/quantize.sh --config config.yaml --run-id RUN_ID
bash scripts/evaluate.sh --config config.yaml --run-id RUN_ID
bash scripts/package.sh --config config.yaml --run-id RUN_ID
```

详细步骤、数据布局与参数说明见 [完整流程示例](docs/workflow-walkthrough.md) 与 [使用、配置与故障处理](docs/usage.md)。

## 5. 配置要点

完整字段及默认值见 `config.example.yaml`，核心配置项：

| 配置 | 作用 |
| --- | --- |
| `workflow.scheme` | 选择 `fast` 或 `normal`，自动套用对应架构与 XSlim 配方；也可在 `workflow.profiles` 中调整默认值 |
| `classes.mode` | `custom_only`（N 类紧凑检测头）或 `replace_coco`（80 类空间内槽位替换） |
| `data.split` | `ratios` / `counts` / `provided` 划分方式；`split_by: capture_group` 按采集组隔离 |
| `model.input_hw` | 训练/导出分辨率 `[高, 宽]`，支持 320×320、192×320 等 32 的倍数 |
| `train.*` | 训练轮数、早停、batch、设备、优化器、学习率与增强；颜色任务固定 `hsv_h=0` |
| `export.*` | 固定 opset 17、batch=1、九输出、`reg_max=16`；支持独立指定导出尺寸 |
| `quantize.*` | XSlim 校准源、最多校准图片数、量化级别与 `max_map_drop` 验收阈值 |
| `evaluation.*` / `deploy.*` | AP 预筛选与部署置信度/NMS 参数，两者分开设置 |

注意事项：

- 切换 `fast`/`normal` 必须新建 `--run-id` 并从训练开始，checkpoint 不可跨方案复用。
- 校准图使用训练子集或独立采集目录，最终 test 不参与配方选择；`max_samples` 需在 10..1000 之间。
- 输入/配置/源码变化会使下游阶段缓存失效，可用 `--force` 归档旧阶段后重跑。

## 6. 部署包与 K1 对接

打包产物位于 `dist/<project>/<run-id>/`，包含：

| 文件 | 说明 |
| --- | --- |
| `model.q.onnx` | 静态 INT8 ONNX，float32 I/O，opset 17，九输出 |
| `labels.txt` / `class_map.json` | 类别名称与编号映射 |
| `inference.yaml` / `inference.json` | 输入尺寸、预处理参数、类别数、阈值与 EP 配置 |
| `evaluation.json` | 验证集 FP32/INT8 评估结果与精度门控状态 |
| `manifest.json` | 方案、架构、模型合同、数据/训练/量化元数据与文件哈希 |
| `run_k1.py` + `runtime/k1_yolo/` | 独立 N 类推理入口及预处理/后处理模块 |

K1 端要求：

- 使用配套的 SpacemiT ONNX Runtime 与 `SpaceMITExecutionProvider`；主机 CPU smoke 用于检查流程，K1 验收在板端完成。
- 网络输入为 RGB、letterbox 填充 114、`/255`、NCHW；外部执行 DFL 解码（`reg_max=16`）、类别内 NMS 与逆 letterbox。
- 当前上位机 `k1muse_perception` 的 `yolov8_dfl_9outputs` 九输出格式按 `labels.txt` 行数校验类别数，随仓 4 类 med4 模型即走此路径；`yolov8_raw_1x84xn` 单输出格式才要求 80 类。当前引擎只接受 320×320 或 416×416 方形输入，部署到现有节点的模型应按这两个尺寸之一导出，并保持 `labels.txt` 行顺序与仓库 `fetch.class_id`、`restock.yolo_drug_map` 的键一致。独立 `run_k1.py` 支持任意 N 类与导出尺寸。
- EP 初始化成功不等于所有算子均在 EP 执行，需结合子图 dump 与 profile 核查主要卷积分配。

## 7. 验证状态与边界

- 已在 x86_64 Linux/WSL2 完成训练 → 九输出导出 → 官方 XSlim 2.1.2 量化 → 评估 → 打包的主机端到端验证，`custom_only` 与 `replace_coco` 两种类别模式均通过；结构化结果见 [validation-summary.json](docs/validation-summary.json)，完整记录见 [验证记录](docs/validation.md)。
- 验证使用合成数据与小规模样本，覆盖流程、结构和接口合同；真实业务精度与 K1 实机性能需用业务数据和板端测试评估。
- `fast` 架构依据公开的 320×320 量化参考模型部署图近似重建，原始训练源码与浮点权重未公开；80 类导出图的 Conv 数量、权重形状与参数总量已与参考图完成静态核对，详见 [参考模型对照](docs/research/reference-yolov8-alignment.md)。
- 后续工作：真实业务数据集精度验收、K1 板端 EP 分图与延迟/内存实测、CUDA 路线实测。

## 8. 文档索引

| 文档 | 内容 |
| --- | --- |
| [使用、配置与故障处理](docs/usage.md) | 环境安装、方案选择、数据要求、量化评估、重跑与常见问题 |
| [完整流程示例](docs/workflow-walkthrough.md) | 200 train / 50 val / 500 calibration 场景的分步操作 |
| [工具架构与实现说明](docs/architecture.md) | 模块职责、方案解析、阶段流程、固定部署合同与限制 |
| [验证记录与限制](docs/validation.md) | 主机端验证结果、已修复问题与未验证项 |
| [参考模型对照](docs/research/reference-yolov8-alignment.md) | 公开 YOLOv8 示例、43-Conv 图审计与量化配方映射 |
| [K1 YOLO 与 XSlim 调研](docs/research/k1-xslim-notes.md) | 参考模型检查、K1 算子约束、XSlim 版本与源码核对 |
| [数据说明](data/README.md) / [模型说明](models/README.md) | 输入数据约定、权重下载与引用模型放置方式 |
| [THIRD_PARTY.md](THIRD_PARTY.md) | 依赖与模型来源、许可证 |
| [validation-summary.json](docs/validation-summary.json) / [reference-models.json](docs/research/reference-models.json) | 验证与模型结构检查的结构化数据 |

## 9. 许可证

本工具以 AGPL-3.0 分发，详见 [LICENSE](LICENSE)。Ultralytics、XSlim、PyTorch、ONNX Runtime 等第三方组件来源与许可说明见 [THIRD_PARTY.md](THIRD_PARTY.md)。
