# 上位机板端配置

本目录整理 K1Muse 上位机在 MUSE Pi Pro（K1）板端的硬件连接、引脚定义、设备树、系统配置与运行配置。上位机运行 Bianbu 2.3.5（Linux 6.6.63、riscv64）、ROS 2 Humble；下位机为 STM32G474VCT6，负责底盘、升降与机械臂执行。

## 目录结构

| 路径 | 内容 |
| --- | --- |
| [接线与引脚.md](接线与引脚.md) | 整机连接总览、K1 串口/USB/引脚复用、STM32 引脚与执行器/传感器接线、电平与标定 |
| [设备树配置/README.md](设备树配置/README.md) | MUSE Pi Pro 当前设备树 DTS/DTB、UART4/UART5 使能与 PCIe 冲突处理、历史备份及核对方法 |
| [系统配置/README.md](系统配置/README.md) | udev 设备别名与权限、systemd 服务、IRQ 绑核脚本、蓝牙 SPP、内核启动参数与部署目录 |
| [运行配置/README.md](运行配置/README.md) | 脱敏后的板端运行 YAML 与地图文件说明；自训练视觉模型位于 `../源码文件/config/models/vision/med4/`，其余官方模型按 `README.md` 下载 |

## 硬件连接总览

```text
                         ┌─────────────────────────────────────────────┐
                         │        MUSE Pi Pro (K1 / Bianbu 2.3.5)      │
                         │  ROS 2 Humble：Manager / 感知 / 语音 / 网页  │
                         └───┬───────────┬──────────────┬──────────────┘
           UART4 /dev/mymcu │           │ UART5        │ USB3 / USB2
           115200 8N1       │           │ 230400 8N1   │
                    ┌──────┴─────┐ ┌───┴──────┐  ┌────┴─────────────────────┐
                    │ STM32G474  │ │ LD06     │  │ D435i 相机 / Y1076 麦克风 │
                    │ USART2     │ │ 激光雷达 │  │ CH340 USB IMU             │
                    └──┬───┬───┬─┘ └──────────┘  └──────────────────────────┘
          USART1 1 M   │   │   │ HRTIM1 + TIM1~5
                       │   │   └─────────────── 底盘四路电机 + 升降电机
                       │   └─────────────────── 3 路升降位置传感器 / 电池采样
                       └─────────────────────── SO-101 总线舵机（机械臂 + 夹爪）
```

主要接口摘要：

| 对象 | 连接 | 设备节点/别名 | 参数 |
| --- | --- | --- | --- |
| STM32 主控 | K1 UART4 ↔ STM32 USART2 | `/dev/ttyS4` → `/dev/mymcu` | 115200 8N1，A5 5A 帧 + CRC8 |
| LD06 激光雷达 | K1 UART5 ↔ LD06 | `/dev/ttyS5` → `/dev/mylidar` | 230400 8N1，`/scan` |
| USB IMU | USB CH340（1a86:7523） | `/dev/ttyUSB0` → `/dev/myimu` | 115200 8N1，原始帧 7E 23 ... |
| RealSense D435i | USB3.2（经 USB3 Hub） | `/k1muse/front_camera` | RGB 640×360@30、Depth 640×360@15 |
| USB 麦克风 | Yundea 1076（USB Audio） | `plughw:CARD=Y1076,DEV=0` | 16 kHz 单声道 S16_LE |
| 机械臂舵机 | STM32 USART1 → 总线舵机板 | SO-101 舵机 ID 1–6 | 1,000,000 bit/s |
| 底盘/升降电机 | STM32 HRTIM1 5 路 PWM + GPIO 方向 + TIM1–5 编码器 | — | 5 路有刷电机驱动（MP6612） |
| 升降三传感器 | STM32 PD14/PD8/PB13 | — | 输入上拉，遮挡=0、未遮挡=1 |
| 电池电压采样 | STM32 PB1（ADC3_IN1） | — | 3S 电压换算与滤波 |

## 板端系统概况

| 项目 | 当前配置 |
| --- | --- |
| 操作系统 | Bianbu 2.3.5（Noble / Debian 系），内核 `6.6.63` |
| 处理器/内存 | SpaceMIT X60 8 核（最高 1.6 GHz），约 16 GiB RAM |
| 启动引导 | `/boot/env_k1-x.txt` 指定 `vmlinuz-6.6.63`、`initrd.img-6.6.63`、`dtb_dir=spacemit/6.6.63` |
| 设备树 | `/boot/spacemit/6.6.63/k1-x_MUSE-Pi-Pro.dtb`（当前文件 SHA-256 `b2b2abec…`） |
| 串口设备别名 | udev 规则创建 `/dev/mymcu`、`/dev/mylidar`、`/dev/myimu`，权限 `root:dialout 0660` |
| 系统服务 | `k1-resource-affinity.service` 将关键设备 IRQ 固定到 CPU7 |
| AI 加速权限 | `99-spacemit-tcm.rules` 放开 `/dev/tcm` 与 `/dev/tcm_sync_mem` |
| 蓝牙兼容 | `bluetooth.service.d/k1muse-spp.conf` 以 `--compat` 启动并注册 SPP channel 1 |
| 板端部署目录 | `/home/bianbu/k1_install`（ROS 安装）、`/home/bianbu/k1muse_config`（运行配置）、`/home/bianbu/maps`（地图与仓库） |
| 启动脚本 | `/home/bianbu/start_robot.sh`（见 `系统配置/scripts/start_robot.sh`） |
| 网页服务端口 | HTTP 8080、Foxglove WebSocket 8765 |

## 使用与部署注意

- 设备树、udev、systemd 文件为板端当前实际配置备份；修改前先保留原文件，替换后按各自 README 的验证步骤核对，不要直接无确认覆盖。
- 运行配置中的模型、地图和脚本路径按仓库根相对路径组织；部署到实体板端时结合 `/home/bianbu/k1muse_config`、`/home/bianbu/k1_install`、`/home/bianbu/maps` 的实际路径使用。
- 串口线序遵循 TX↔RX 交叉、GND 共地（总线舵机适配板例外：按该板说明 RX↔RX、TX↔TX 同名连接，跳线置 A）；LD06 使用 5 V 供电。K1 UART4 排针位号（左十九 TX、右十六 RX、左二十 GND）与下位机核心板 U11（1 RX/PB4、2 TX/PB3、3 GND）的对应见 `接线与引脚.md`；除升降传感器与 LD06 外，线束颜色、电源支路分配等未记录项按实际线束核对，不凭猜测补写。
- 下方各子目录 README 给出详细表格、历史备份差异和核对命令。
