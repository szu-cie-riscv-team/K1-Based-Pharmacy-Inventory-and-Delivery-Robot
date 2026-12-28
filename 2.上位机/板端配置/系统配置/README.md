# 系统配置（板端）

本目录保存 K1 上位机板端的系统级配置：udev 设备别名与权限、systemd IRQ 绑核服务、蓝牙 SPP 兼容配置、内核启动参数与现场启动脚本。这些文件来自板端实际系统配置（已核对内容），用于说明设备节点如何稳定映射且便于重新部署。

## 目录与安装位置

| 本目录文件 | 板端目标路径 | 作用 |
| --- | --- | --- |
| `udev/99-ros2-communicate.rules` | `/etc/udev/rules.d/99-ros2-communicate.rules` | `ttyS4`（K1 UART4）→ `/dev/mymcu`，权限 `root:dialout 0660` |
| `udev/99-ros2-slam.rules` | `/etc/udev/rules.d/99-ros2-slam.rules` | `ttyS5` → `/dev/mylidar`；CH340 USB 串口（`1a86:7523`）→ `/dev/myimu`，权限 `root:dialout 0660` |
| `udev/99-spacemit-tcm.rules` | `/etc/udev/rules.d/99-spacemit-tcm.rules` | AI 推理 worker 所需的 `/dev/tcm`、`/dev/tcm_sync_mem` 权限 `0666` |
| `systemd/k1-resource-affinity.service` | `/etc/systemd/system/k1-resource-affinity.service` | 启动时执行一次 IRQ 绑核脚本 |
| `systemd/bluetooth/k1muse-spp.conf` | `/etc/systemd/system/bluetooth.service.d/k1muse-spp.conf` | 蓝牙服务以 `--compat` 启动并注册 SPP channel 1 |
| `scripts/k1-resource-affinity` | `/usr/local/sbin/k1-resource-affinity`（可执行） | 将指定 K1 设备中断绑定到 CPU7，支持检查与恢复 |
| `scripts/start_robot.sh` | `/home/bianbu/start_robot.sh` | 现场启动取送/盘点组合运行组（配置文件、地图、OCR 与语音入口）；与 `4.开发工具/交叉编译/board/02_configure_board.sh` 生成的默认脚本一致 |
| `kernel_cmdline.txt` | `/proc/cmdline`（只读采集） | 当前内核命令行快照 |

## 串口与设备别名（udev）

当前板端启动后设备映射如下：

```text
/dev/mymcu   -> /dev/ttyS4      K1 UART4 ↔ STM32 USART2（115200 8N1，主控协议帧）
/dev/mylidar -> /dev/ttyS5      K1 UART5 ↔ LD06 激光雷达（230400 8N1）
/dev/myimu   -> /dev/ttyUSB0    USB CH340（1a86:7523）↔ 独立 USB IMU（115200 8N1）
```

规则要点：

- 每个 udev 规则保持单条物理行，避免拆行导致 `MODE`/`SYMLINK` 误匹配其他 USB 设备。
- 设备权限统一为 `GROUP=dialout`、`MODE=0660`，普通用户需属于 `dialout` 组；系统蓝牙/调试串口 `ttyS2` 未被项目规则修改。
- 部署或修改规则后：

```bash
sudo install -m 644 99-ros2-communicate.rules 99-ros2-slam.rules 99-spacemit-tcm.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger --subsystem-match=tty
ls -l /dev/mymcu /dev/mylidar /dev/myimu
```

- 若同时插入多个相同 `1a86:7523` 的 USB 串口，`myimu` 别名可能被竞争分配；现场仅保留一个 USB IMU 时最稳定，必要时按 USB 拓扑唯一的 `KERNEL`/`SUBSYSTEMS` 属性细化规则。

## IRQ 绑核服务

`k1-resource-affinity.service` 是一次性系统服务（`Type=oneshot`），在 `systemd-udev-trigger.service` 之后运行 `/usr/local/sbin/k1-resource-affinity`，将下列设备的中断固定到 CPU7：

- `xhci-hcd`（USB）
- `UART*`（串口）
- `mmc*` 存储接口
- `pvrsrvkm`、`DPU_ONLINE`、`.hdmi` 等显示/GPU 相关中断

脚本行为：

- 仅筛选 SiFive PLIC 中断，读取当前 `smp_affinity_list` 并以设备 `actions` 身份为键记录原值到 `/var/lib/k1muse/irq-affinity-before.json`（权限 600），然后写入目标核心 `7`。
- 支持 `--check`（只读查询，不写状态文件）与 `--restore`（按记录恢复原值）。
- 不创建守护进程、不发送硬件命令、不做全局 CPU 隔离；若目标核心未生效会报错退出。

安装与核对：

```bash
sudo install -m 755 scripts/k1-resource-affinity /usr/local/sbin/k1-resource-affinity
sudo install -m 644 systemd/k1-resource-affinity.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now k1-resource-affinity.service
/usr/local/sbin/k1-resource-affinity --check
```

## 蓝牙 SPP 兼容配置

`bluetooth/k1muse-spp.conf` 作为 `bluetooth.service` 的 drop-in：

```ini
[Service]
ExecStart=
ExecStart=/usr/libexec/bluetooth/bluetoothd --compat
ExecStartPost=/usr/bin/sdptool add --channel=1 SP
```

- 清除默认 `ExecStart` 后改用 `--compat` 启动蓝牙守护进程。
- 启动后注册 SPP（Serial Port Profile）channel 1，供 STM32 USART3 侧 HC-05 蓝牙串口调试/通信使用。
- 板端当前已启用且处于 active 状态；如不需要蓝牙调试，可不安装该 drop-in，不影响主串口与 USB 功能。

## 内核启动参数与启动环境

- 内核命令行快照见 `kernel_cmdline.txt`（包含 `console=ttyS0,115200n8`、`swiotlb=65536`、`driver_async_probe=...` 等）。
- U-Boot 启动环境 `env_k1-x.txt` 位于 `../设备树配置/env_k1-x.txt`，指定 `vmlinuz-6.6.63`、`initrd.img-6.6.63`、`dtb_dir=spacemit/6.6.63`。
- 系统目标依赖目录（板端预装）：`/opt/k1muse-deps/sherpa-onnx`、`/opt/opencv-spacemit`、`/opt/eigen-spacemit`、`/opt/openblas-spacemit`、`/opt/ros` 等。

## 现场部署目录与启动脚本

| 板端路径 | 说明 |
| --- | --- |
| `/home/bianbu/k1_install` | ROS 2 工作空间安装结果（`setup.bash`、节点、共享配置与网页静态资源） |
| `/home/bianbu/k1muse_config` | 现场运行 YAML：取送/补货、盘点、检测、OCR、语音、网页与药物目录等；演示版脱敏配置见 `../运行配置/` |
| `/home/bianbu/maps` | 地图 PGM/YAML、标点、仓库 JSON 与库存快照 |
| `/home/bianbu/start_robot.sh` | 现场启动脚本（本目录 `scripts/start_robot.sh`）：加载 `/opt/ros/humble` 与 `k1_install`，传入统一 `config_dir`、各 YAML、仓库与地图路径并启动 `k1muse_web/robot.launch.py` |

`start_robot.sh` 以脚本所在目录 `$START_DIR` 为基准解析路径（默认布局为 `$HOME/start_robot.sh`、仓库 `$HOME/robo_k1`、配置 `$HOME/k1muse_config`、地图 `$HOME/maps`、安装前缀 `$HOME/k1_install`），可用 `K1_SOURCE_ROOT`、`K1_CONFIG_DIR`、`K1_MAPS_DIR`、`K1_INSTALL_PREFIX` 覆盖；启动前会 `cd` 到上位机源码根目录以解析相对模型路径，`warehouse_config_file` 使用仓库内的 `pharmacy.c9ec58cfa976.warehouse.json`。其他部署布局建议直接运行 `4.开发工具/交叉编译/board/02_configure_board.sh` 按实际目录重新生成该脚本。运行前需确认机器人在保存的建图起点、保持初始朝向、夹爪与左右载物台为空，脚本会重置底盘里程并可能执行 ARM/LIFT 准备动作。
