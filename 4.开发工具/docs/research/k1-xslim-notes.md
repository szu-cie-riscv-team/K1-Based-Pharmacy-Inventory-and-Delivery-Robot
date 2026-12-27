# K1 YOLO 与 XSlim 调研

范围：参考模型静态检查、现有项目接口阅读、官方文档和源码核对，不包含本工具训练/量化或 K1 性能实测。完整结构证据见 [reference-models.json](reference-models.json)。

## 1. 参考模型检查

下表 H×W 来自 ONNX 输入张量，不按文件名猜测。

| 项目 | 高速 320×320 | 高速 192×320 | 官方 no_dfl |
|---|---|---|---|
| 文件 | `yolov8n_320x320.q.onnx` | `yolov8n_192x320.q.onnx` | `yolov8n_no_dfl.q.onnx` |
| 字节数 | 1,925,664 | 1,925,676 | 3,367,042 |
| 输入 | float32 [1,3,320,320] | float32 [1,3,192,320] | float32 [1,3,640,640] |
| opset / IR | 17 / 8 | 17 / 8 | 17 / 9 |
| Conv | 43 | 43 | 63 |
| LeakyReLU | 37，alpha=0.1 | 37，alpha=0.1 | 0 |
| Sigmoid / Mul | 3 / 0 | 3 / 0 | 60 / 57 |
| QuantizeLinear / DequantizeLinear | 93 / 136 | 93 / 136 | 220 / 283 |
| 输出数 | 9 | 9 | 9 |
| 原始 checker | PASS | PASS | FAIL：元数据键重复 |
| 工具元数据 | xquant 2.0.1 | xquant 2.0.1 | xslim 2.0.6 |

SHA-256：

```text
320×320  fcfd8d16a5e6a4b03c438d5b634c1c1f7d2449ab60eb3d328759aae4ae715b8e
192×320  d4bf61db2a0925a0126052212479ff5044b621b12c6793420e085d36ae6b5438
no_dfl   56fdce64c5e9d93d965b7fde95e58e5e75aa2b97fc8bd192a4cd2ff5aff63b5d
```

三者均为 float32 输入输出、内部 QDQ 量化；`.q.onnx` 扩展名不代表输入应为 int8。Resize 均为 nearest/asymmetric/floor，2 倍上采样。

九输出按 stride 8、16、32 排列，每个尺度为：

```text
box distribution: [1, 4*reg_max, H/stride, W/stride]，当前 reg_max=16
class score:      [1, C,         H/stride, W/stride]，当前 C=80
score summary:    [1, 1,         H/stride, W/stride]
```

框分布仍有 64 通道，三个模型图内都没有 Softmax。图外执行 DFL 解码，因此这里的 no_dfl 指图外解码，不是取消 DFL 训练损失。高速模型的 score summary 是类别求和后 Clip 到 [0,1]；官方模型没有该 Clip。该量不能直接当作独立训练的 objectness。

官方文件有 13 个元数据键各重复两次；仅在内存副本中去重后 checker 通过，原文件保持不变。本工具新导出模型应产生唯一元数据键。

## 2. 如何理解高速模型

高速模型 backbone/neck 明显不同于标准 YOLOv8n：卷积权重可见 16→32→64→96→128 等通道，多个节点含 `rbr_reparam`。这些证据提示其采用重参数化模块的部署结构，但仅凭节点命名不能断言训练源码、确切模型家族或完整训练配置。

因此工具提供两条路线：

1. **normal**：标准 YOLOv8n，使用可追溯的官方训练实现，导出九输出，建立精度与性能基线。
2. **fast**：继续定位其原始可训练结构/FP32 checkpoint；在公开参考模型无训练源码的情况下，依据部署图拓扑实现可训练近似结构（`yolov8n_k1_fast`），并验证 PyTorch→ONNX 数值一致性与训练/量化流程。详见 [参考模型对照](reference-yolov8-alignment.md)。

不能将标准模型的 SiLU 直接换为 LeakyReLU 就声称复现参考模型。量化 ONNX 也不包含优化器、原始浮点权重和训练期多分支，无法完整逆推出 epochs、学习率、增强和训练配方。

192×320 的输入像素数是 320×320 的 60%，有潜在速度收益；实际收益受拓扑、内存、EP 划分和前后处理影响，且对小目标精度影响需单独评估。

## 3. K1 算子与版本约束

官方快速入门使用 YOLOv8 ONNX opset 17；参考模型实物也都是 17，因此兼容路线选择 opset 17、静态 batch=1、固定 H/W，并在模型外做 DFL/NMS。[官方快速入门](https://github.com/spacemit-com/docs-ai/blob/main/zh/compute_stack/ai_compute_stack/quick_start.md)

算子名出现在支持表中只是必要线索，还需检查 domain、输入类型、属性、常量条件和 QDQ 位置；文档列出的 opset 数字不能机械解释为所有历史 runtime 的支持范围。[EP 算子说明](https://github.com/spacemit-com/docs-ai/blob/main/zh/compute_stack/ai_compute_stack/onnxruntime_ep_ops.md)

验收需要同时覆盖：

- 静态检查：opset/IR/domain、输入输出、类别数、Conv/Resize 属性、QDQ 和元数据。
- 数值检查：PyTorch 与 FP32 ONNX，以及 FP32 与量化模型的检测结果。
- 板端检查：实际 SpaceMIT EP 初始化、主要卷积进入 EP、子图划分及回退耗时。

CPU 负责外部后处理可以是预期设计；需要排查的是耗时网络主体意外回退。官方提供 `SPACEMIT_EP_DUMP_SUBGRAPHS` 和 `SPACEMIT_EP_DEBUG_PROFILE`，用于定位分图和计算耗时；诊断后关闭再测正常性能。[ORT 使用与诊断](https://github.com/spacemit-com/docs-ai/blob/main/zh/compute_stack/ai_compute_stack/onnxruntime.md)

板端环境示例：SpacemiT ORT 2.0.7、SpineRuntime 0.6.3；配套 ORT 头文件标记基础 ORT 为 `1.24.2+spacemit.a1`。厂商版本与基础 ORT 版本需分开记录，主机标准 onnxruntime 不等于 K1 加速 runtime。

## 4. XSlim：官方文档与实际源码

核对的官方源码提交：`831b561e0e5db454e163062f8139ba4f56658bc0`（2026-10-14），`VERSION_NUMBER=2.1.2`；PyPI 也提供 2.1.2。它作为本工具量化环境，训练/量化组合验证见 [验证记录](../validation.md)。[源码](https://github.com/spacemit-com/xslim/tree/831b561e0e5db454e163062f8139ba4f56658bc0)、[发布包](https://pypi.org/project/xslim/2.1.2/)

### 4.1 显式锁定 opset

当前配置文档表格描述未设置 opset 时保留原值，但核对源码发现 `MIN_ONNX_OPSET_VERSION=24`，`format_onnx_model()` 未收到显式目标时会将较低 opset 转到 24。因此必须设置 `model_parameters.opset=17`，量化之后再次检查；不得手工修改 `opset_import` 数字伪造兼容。[配置文档](https://github.com/spacemit-com/xslim/blob/831b561e0e5db454e163062f8139ba4f56658bc0/doc/configuration.md)、[转换逻辑](https://github.com/spacemit-com/xslim/blob/831b561e0e5db454e163062f8139ba4f56658bc0/src/xslim/onnx_graph_helper.py#L435)、[默认版本常量](https://github.com/spacemit-com/xslim/blob/831b561e0e5db454e163062f8139ba4f56658bc0/src/xslim/defs.py#L96)

源码还显示 `sim_en` 控制日志，但同函数中的 `optimize_onnx_model()` 调用未被其条件包围；不能仅凭 `skip_onnxsim` 假定所有优化/融合关闭，以最终图为准。[同一源码函数](https://github.com/spacemit-com/xslim/blob/831b561e0e5db454e163062f8139ba4f56658bc0/src/xslim/onnx_graph_helper.py#L473)

### 4.2 九输出与自动解码融合

新版 XSlim 可将匹配的完整 YOLO 解码子图融合为 `spacemit_functions.YoloDecode` 并附 FunctionProto。本工具直接导出九个原始分支，不在 ONNX 中嵌入完整解码/NMS，避免依赖该新融合路径。发现新增 domain 时应独立验证。`truncate_var_names` 只在确有需要时使用，不照抄其他模型的张量名。[官方 YOLO 示例](https://github.com/spacemit-com/xslim/blob/831b561e0e5db454e163062f8139ba4f56658bc0/doc/examples.md#6-yolo-detection-with-automatic-decode-fusion)

### 4.3 量化配方

以静态 INT8 PTQ 为主。官方检测示例建议 `precision_level=1, finetune_level=2`；本工具 normal 方案保留该候选，fast 方案映射公开 `spacemit-demo` YOLOv8 配方为 XSlim `p0/f3 + minmax + max_percentile=0.9995`，映射依据和边界见 [参考模型对照](reference-yolov8-alignment.md)。`precision_level` 越大不表示越快，`finetune_level` 也不是训练 epochs。[官方示例](https://github.com/spacemit-com/xslim/blob/831b561e0e5db454e163062f8139ba4f56658bc0/doc/examples.md)、[调优指南](https://github.com/spacemit-com/xslim/blob/831b561e0e5db454e163062f8139ba4f56658bc0/doc/accuracy_tuning.md)

校准取真实部署分布图片，batch=1，不足时如实记录数量；每个输入尺寸独立生成校准输入。校准必须使用与部署相同的 letterbox、RGB、114 padding、1/255 和 NCHW。官方支持自定义 `script.py:function` 返回 batched torch.Tensor，可复用同一预处理实现，不套用 ImageNet center crop。[自定义预处理接口](https://github.com/spacemit-com/xslim/blob/831b561e0e5db454e163062f8139ba4f56658bc0/doc/configuration.md#custom-preprocessing)

本工具采用训练子集或独立校准集，最终 test 保持独立用于选定方案的独立报告；保留 Graphwise report 并计算逐类 AP/召回，逐层数值误差不代替任务指标。

静态量化输入应为 FP32 ONNX，不可将已 QDQ 量化的参考文件再次静态量化。[XSlim 输入约束](https://github.com/spacemit-com/xslim/blob/831b561e0e5db454e163062f8139ba4f56658bc0/doc/configuration.md#static-quantization-input-requirements)

### 4.4 环境隔离

官方 2.1.2 的主机依赖包括 ONNX 1.21.x、onnxruntime 1.24.0–1.24.3、NumPy≥2、onnxslim=0.1.87。旧 XSlim 2.0.6 则要求 ONNX 1.16.x、onnxruntime 1.20.x；二者不能混装，检查工具使用的 ONNX 1.17.0 也不能充当正式量化环境。[2.1.2 依赖](https://github.com/spacemit-com/xslim/blob/831b561e0e5db454e163062f8139ba4f56658bc0/requirements.txt)、[2.0.6 发布元数据](https://pypi.org/pypi/xslim/2.0.6/json)

训练/导出、量化、K1 推理分别管理版本。Ultralytics 固定 8.3.200；PyTorch/CUDA/torchvision 按实际驱动选择并验证后锁定。

## 5. 类别迁移注意事项

保留 `[0-2][8-79]`、替换 `[3-7]` 时需区分：

1. 保留编号：生成一致的类别表、数据映射和模型元数据。
2. 保留初始化：对照 checkpoint 迁移保留类别的分类头行，重置替换类行。
3. 保留能力：混入原类回放数据并做独立回归评估。

只执行前两步仍可能遗忘。新类图中未标出的原类还可能被当作背景。Ultralytics 微调说明建议加入原类样本降低遗忘；冻结骨干只能作为辅助，不能作能力保证。[官方微调说明](https://docs.ultralytics.com/guides/finetuning-guide)

原 COCO JSON category_id 并非 0–79 连续编号，必须转换。`custom_only` 按类别表长度 N 建头，图像数量决定样本量而不决定类别数；训练仍可使用预训练骨干。[检测数据格式](https://docs.ultralytics.com/datasets/detect/)

## 6. 其他约束与待验证项

- 颜色分类关闭 hue 扰动；白平衡和真实光照变化需要采集覆盖。增强设置应在逐类验证后调整。[增强定义](https://docs.ultralytics.com/guides/yolo-data-augmentation)
- 按采集组划分 train/val/test，排除跨集重复/近重复，保留真实背景负样本。
- 长方形导出需固定形状导出、校准、解码和准确率验证；不能只改 YAML 尺寸或假设 `rect=True` 保证固定 192×320。
- 现有 ROS 解码器多处写死 80 类，N 类模型需配套适配引擎 shape 检查、分类循环、标签校验和部署配置。
- 下载文件须验证 HTTP 状态、体积、SHA-256 和实际解析；预训练权重、参考结构和数据来源随产物记录。
- 分别记录冷启动、预热后推理 P50/P95、端到端图像年龄、CPU/RSS；相机 FPS 上限不等于模型能力上限。
- 环境复用需干净 Linux 安装验证；CPU/CUDA 主机配置分别锁依赖并记录来源。
- 交付前核对各源码、预训练权重与数据集的许可，随下载清单记录来源和许可链接。[Ultralytics 许可入口](https://www.ultralytics.com/license)、[XSlim 许可](https://github.com/spacemit-com/xslim/blob/831b561e0e5db454e163062f8139ba4f56658bc0/LICENSE)

## 7. 结构检查工具

`tools/inspect_models.py` 可在只读模式下核查 ONNX 图的输入输出、Conv/LeakyReLU/QDQ 数量、权重形状与哈希；在临时 Linux Python 3.10 环境中运行 `scripts/setup_env.sh --profile inspect` 后可通过 `scripts/inspect_models.sh` 使用。该检查仅证明结构事实，不新增精度或 K1 性能结论。
