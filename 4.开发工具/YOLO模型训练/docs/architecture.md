# 工具架构与实现说明

本工具把 YOLO 格式标注数据到 K1 可部署模型的流程拆分为可复现、可缓存的阶段：数据检查与划分 → 训练 → 九输出 ONNX 导出 → XSlim 静态 INT8 量化 → 评估 → 部署包打包。核心 Python 逻辑位于 `src/k1_yolo/`，`scripts/` 仅负责环境选择、路径定位和参数转发。

## 1. 目录与职责

| 路径 | 职责 |
| --- | --- |
| `config.example.yaml` | 完整配置模板，集中暴露类别、数据、训练、导出、量化、评估和部署参数 |
| `configs/` | fast / normal 方案示例、COCO 槽位替换示例与模型资产清单 |
| `scripts/` | 环境安装、预训练下载、数据准备、训练、导出、量化、评估、打包和流水线入口 |
| `src/k1_yolo/config.py` | 配置合并、`workflow.scheme` 解析、`workflow.profiles` 与合法性校验 |
| `src/k1_yolo/classes.py` | `custom_only` 与 `replace_coco` 类别映射 |
| `src/k1_yolo/data.py` | 图像/标签检查、采集组划分、校准清单、数据清单与哈希 |
| `src/k1_yolo/architectures.py` + `src/k1_yolo/models/yolov8n_k1_fast.yaml` | fast 方案（K1-fast 近似架构）的模型结构与 RepConv/LeakyReLU 注册 |
| `src/k1_yolo/training.py` | 权重迁移、训练、断点续训、验证与模型产物 |
| `src/k1_yolo/exporting.py` | 固定合同导出（opset 17、batch=1、九输出、RegMax=16）与结构/数值检查 |
| `src/k1_yolo/quantization.py` | 生成 XSlim JSON，调用官方 XSlim 进行静态 INT8 量化，保存校准与分析日志 |
| `src/k1_yolo/evaluation.py` / `postprocess.py` | FP32/INT8 统一九输出解码与 COCO-style 评估 |
| `src/k1_yolo/packaging.py` | 模型、标签、推理配置、manifest 与独立 N 类推理程序打包 |
| `src/k1_yolo/cli.py` | 阶段命令与流水线调度、运行目录和缓存失效判定 |
| `tools/inspect_models.py` | 只读 ONNX 图结构审计工具 |
| `tools/run_k1.py` | 部署包内的独立 N 类推理入口（模板源文件） |
| `tests/` | 关键行为合约测试与合成 smoke 数据生成器 |

所有相对路径按项目根目录解析；工作区可由 `.environments.json` 指定独立训练/量化虚拟环境，不依赖当前 shell 的激活状态。

## 2. 方案选择与网络结构

`workflow.scheme` 在 `fast`（默认）与 `normal` 间切换；`config.py` 将选定 profile 的架构名与 XSlim 参数解析到配置中，完整解析值随实验保存。

```text
workflow.scheme
├── fast   → architecture: yolov8n_k1_fast
│            backbone channels 16/32/64/96/128, RepConv → Conv 重参数化, LeakyReLU(0.1)
│            export: 43 Conv / 37 LeakyReLU / 9 outputs
│            XSlim profile: precision_level=0, finetune_level=3,
│                           calibration_type=minmax, max_percentile=0.9995
└── normal → architecture: yolov8n_standard
             Ultralytics YOLOv8n（C2f/SiLU），63 Conv
             XSlim profile: precision_level=1, finetune_level=2,
                            calibration_type=default, max_percentile=null
```

- fast 结构依据公开的 320×320 量化参考模型部署图近似重建：31 层 YAML 拓扑、RepConv 训练分支与部署重参数化、SPPF、PAN/FPN 三尺度解耦检测头；不直接复用另一方案的 checkpoint。
- 使用标准 `yolov8n.pt` 初始化 fast 时，仅迁移结构与通道匹配的输入 stem 和检测头张量；标准与 fast 的骨干/neck 权重不跨拓扑搬运。
- normal 用于标准 YOLOv8n 基线与兼容性对照，保留原 XSlim 配方。
- 切换方案必须新建 run-id 并从训练阶段开始。

## 3. 阶段流程与流水线

```text
setup_env → check_env → download_assets → prepare_data → train → export → quantize → evaluate → package
                                                        └──────── run_pipeline 全流程/指定起止阶段 ────────┘
```

| 阶段 | 主要工作 | 关键产物 |
| --- | --- | --- |
| 环境 | 检查 Linux/Python/驱动；建立独立训练/导出与量化 venv | `.environments.json`、resolved requirements、环境报告 |
| 资产 | 下载 Ultralytics 预训练权重 | `models/pretrained/yolov8n.pt`（含 SHA-256 校验） |
| 数据 | 标签/框/类别检查、组隔离划分、类别映射、校准清单 | `prepare/dataset.yaml`、`class_map.json`、清单与统计 |
| 训练 | 权重迁移、训练、早停、断点续训、验证选 best | `train/weights/best.pt`/`last.pt`、`args.yaml`、逐类指标 |
| 导出 | 固定输入尺寸、opset=17、九输出、PyTorch 数值对照 | FP32 ONNX 与 `export/contract.json` |
| 量化 | 生成 XSlim JSON 并调用官方 XSlim，保存校准清单与分析 | INT8 ONNX、XSlim JSON/日志、量化合同 |
| 评估 | 同一协议评估 FP32/INT8，支持独立 test | 逐类 AP/precision/recall 报告 |
| 打包 | 模型、标签、推理配置、manifest、独立 N 类推理脚本 | `dist/<project>/<run-id>/` 与 ZIP |

缓存与复现：

- 每阶段保存状态、解析配置、输入哈希、日志；输入（配置/数据清单/源码/上游产物）未变且阶段成功时复用结果。
- 数据/配置/源码变化会使相关下游阶段失效；`--force` 归档旧阶段后重跑，旧部署目录保留。
- 所有阶段在 `outputs/<project>/<run-id>/` 下运行；失败后可用同一 run-id 从失败阶段继续。

## 4. 类别模式

- `classes.mode: custom_only`：输出 N 类紧凑检测头，N 为 `custom_names` 长度；适合专用检测任务。
- `classes.mode: replace_coco`：保持 80 类编号空间，保留部分 COCO 类并替换指定槽位；需要原类 replay 数据与独立 retained_val 验证集，按 `replay_train_fraction` 混合训练。原类回放与保留类验证不得省略，否则不声称原类能力保留。

## 5. 固定部署合同

- 输入：RGB8 → letterbox（填充 114）→ NCHW float32，`scale=1/255`；默认 320×320，也支持 192×320 等 32 的倍数。
- 导出：opset 17、静态 batch=1、`reg_max=16`、九输出（三个 stride 尺度，各含 64-ch DFL 分布、N 类分数与 1-ch 分数汇总）。
- 量化：XSlim 显式传入 opset=17，输入必须为 FP32 ONNX；量化后再次核对 opset、IR、I/O 类型和九输出结构。
- 部署线程初值：ORT intra/inter 1/1、SpaceMIT EP 4/1；实际最优值需在 K1 实测。
- 板端：默认要求初始化 `SpaceMITExecutionProvider`，拒绝静默回退 CPU；EP 初始化成功不等于所有算子都在 EP 执行，需结合分图/profile 验证。

## 6. 边界与已知限制

- 量化工具为官方 XSlim 2.1.2；fast 的量化配方是对公开 `spacemit-demo` 示例的映射，不是与旧 Xquant 2.0.1 的二进制等价复现。
- 上位机常规 ros 解码器已支持 `yolov8_dfl_9outputs` 九输出的 N 类（按 `labels.txt` 数量校验，随仓 med4 为 4 类），但只接受 320 或 416 方形输入；其他尺寸或 `yolov8_raw_1x84xn`（固定 80 类）需部署前另行适配。
- 训练/量化在 x86_64 主机完成，K1 仅作为推理部署目标；主机 smoke 通过不等于 K1 实机性能或识别精度验收。
