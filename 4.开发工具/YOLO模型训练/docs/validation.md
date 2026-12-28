# 验证记录与限制

本工具在 x86_64 Linux/WSL2 主机上完成训练、九输出导出、官方 XSlim 静态量化、FP32/INT8 评估与部署包打包的端到端验证。结构化结果见 [validation-summary.json](validation-summary.json)。本记录不包含真实业务识别精度或 K1 板端性能验收。

## 1. 主机端验证结果

| 内容 | 结果与范围 |
| --- | --- |
| 环境从零安装 | 独立 Python 3.11 训练/量化 venv 安装通过；`setup_env.sh` 选择 CPU profile |
| 固定依赖 | CPU 依赖锁定；两个环境 pip/uv 兼容性检查通过；重复安装通过 |
| 官方权重下载 | Ultralytics `v8.3.0/yolov8n.pt`，6,549,796 字节，SHA-256 与 `configs/assets.json` 一致 |
| 关键行为检查 | 12 项合约检查通过；Python 3.11.16 |
| `custom_only` | 合成单类数据完成划分、训练、导出与评估 |
| `replace_coco` | 保留 75 个原类、替换 5 类；回放与自定义图混合划分、导出与评估通过 |
| FP32 导出 | 两种模式均通过 ONNX checker、九输出 shape 检查、opset 17、参考算子/属性检查及 PyTorch 数值对照 |
| XSlim 量化 | `p1/f2 + minmax`、`p0/f0 + minmax` 与 `p0/f0 + default` 路径均跑通；保存 XSlim JSON、校准清单及分析报告 |
| 量化产物 | 保持 opset 17、IR 9、float32 I/O 与九输出，内部包含 QDQ |
| 评估 | FP32/INT8 使用同一解码与评估协议；记录逐类 AP/precision/recall；合成 smoke AP 为 0 不构成实物精度证据 |
| 部署包 | 生成模型、标签、class map、推理配置、manifest、评估摘要与独立 N 类推理脚本；ZIP CRC 与包内哈希校验通过 |
| 独立推理入口 | 打包后的 `run_k1.py --cpu` 在主机运行通过（非 K1 EP 验收） |
| 缓存与续训 | 相同输入复用各阶段结果；输入变化使缓存失效；缺少 test 时明确失败而非改用 val；中断后可恢复训练并重新导出 |

## 2. fast / normal 方案补充验证

- **fast 架构（`yolov8n_k1_fast`）**：合成 12 张 train / 4 张 val 训练 1 epoch → FP32 导出 → 12 张合成校准图 XSlim 量化 → 评估 → 打包全链通过；量化阶段约 2.4 s（小模型/小校准集条件）。
- 80 类随机初始化模型在 320×320 与 192×320 静态导出下均通过结构检查：43 Conv、37 LeakyReLU、三尺度九输出；网格尺寸分别为 40/20/10 与 24×40、12×20、6×10。
- 使用 15 张 train / 5 张 val 的小规模单类数据训练 `yolov8n_k1_fast` 200 epoch 并完成 XSlim 2.1.2 量化；导出/量化合同通过（FP32 IR 8、INT8 IR 9，43 Conv / 37 LeakyReLU / 320×320 九输出）。5 张验证图上的 mAP50-95 为 0.832，仅作为小样本训练诊断。初步 K1 推理对比显示 fast 量化模型速度接近公开参考模型，但当前没有留存可复核的逐项延迟数据。
- `workflow.scheme` 已支持 `fast|normal`：fast 默认使用 `yolov8n_k1_fast` 与 `p0/f3 + minmax + 0.9995`，normal 保留标准 YOLOv8n 与 `p1/f2 + default`；训练、导出和量化产物均记录方案名。

## 3. 实施中定位并修复的问题

- ONNX Runtime 1.24.3 没有 Python 3.10 的 Linux wheel，因此完整环境使用独立 Python 3.11/3.12，并在 Ubuntu 22.04 上通过 `uv` 自动准备。
- XSlim 导入 PyTorch cpp_extension 需要 setuptools，已显式固定并安装。
- C2f.chunk 原始导出包含 Shape/Gather/Slice 形状计算，已改为固定通道 `forward_split`；标准主网络为 63 Conv、57 Mul、60 Sigmoid，与官方参考结构对应。
- 新增 `yolov8n_k1_fast` 近似架构：导出融合后为 43 Conv、37 LeakyReLU、3 Sigmoid、3 个 ReduceSum+Clip 和参考九输出 shape；合成训练与 XSlim smoke 通过。
- 训练/验证数据最后执行固定高宽变换，标签与 `ratio_pad` 同步；验证禁用上游可变 batch padding，避免矩形输入再次缩小有效内容。
- 续训会覆盖 `last.pt`，缓存键记录实际消费的 checkpoint 哈希，不把续训完成后的 checkpoint 当作当时输入。

## 4. 未验证与明确限制

- 未证明真实业务数据集上的识别效果；合成 smoke 的 mAP 为 0。
- 没有 CUDA GPU 实测；脚本提供 cu126 路线并检查 CUDA 可用性，但不宣称已在此环境验证 GPU。
- 未在第二台独立主机复现；当前是在同一 WSL 主机上的干净环境安装验证。
- fast 模型的 K1 推理速度仅有初步对比，缺少可复核的逐项延迟；K1 EP 分图、相机接入、内存与长期运行未验证。
- 本次验证未改动 riscv ROS 代码；独立推理支持 N 类与任意导出尺寸，部署到现有 ROS 节点需使用 `yolov8_dfl_9outputs`、320×320 或 416×416 方形输入。
- `yolov8n_k1_fast` 是按公开参考部署图近似重建；小规模训练和量化通过不证明充分收敛或业务精度，原始训练源码与浮点 checkpoint 未公开。
- `replace_coco` 当前仅支持 provided 自定义划分，并需要原类回放与独立原类验证数据。
- AP 为 YOLO TXT 场景的 COCO-style 101 点协议，不包含 COCO crowd/ignore 元数据。
