# 开发工具

[仓库首页](../README.md) · [赛事佐证材料导航](../赛事佐证材料导航.md) · [实机演示时间轴](../6.演示视频/README.md)

本目录收纳 K1Muse 上位机开发过程中使用的两类离线工具，彼此独立、并列放置。

| 目录 | 用途 | 入口文档 |
| --- | --- | --- |
| [交叉编译](交叉编译/README.md) | 板端依赖/模型/前端安装、设备树与系统配置、sysroot 导出，以及 Windows WSL 搭建交叉编译环境与 `k1 build`；另附缺失的第三方 ROS 包（`extra_ros2/`） | [板端脚本](交叉编译/board/) · [WSL 脚本](交叉编译/wsl/) · [验证限制](交叉编译/docs/验证与已知限制.md) |
| [YOLO模型训练](YOLO模型训练/README.md) | YOLO 检测模型训练与量化工具：数据检查与划分、`fast`/`normal` 双方案训练、ONNX 导出、官方 XSlim 静态 INT8 量化、评估与部署包打包 | [完整流程](YOLO模型训练/docs/workflow-walkthrough.md) · [配置示例](YOLO模型训练/config.example.yaml) · [验证记录](YOLO模型训练/docs/validation.md) |

整机从零复刻与部署的完整顺序（含板端脚本、交叉编译与 YOLO 部署）见 [部署指南](../部署指南.md)。

使用约定：

- 依赖安装、板端配置与 sysroot 导出在 K1 上执行。交叉编译在 WSL 中执行，模型训练与量化在 x86_64 Linux 或 WSL2 Ubuntu 上执行。
- 交叉编译工具面向 `robo_k1` 仓库结构；YOLO 训练工具以自身目录为项目根，可独立复制使用。
- 运行环境、产物目录与忽略规则见各自目录内的 `.gitignore` 与 README，原始数据、模型权重与构建产物不入库。
