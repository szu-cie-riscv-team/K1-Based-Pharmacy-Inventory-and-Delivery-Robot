# 设备树配置（MUSE Pi Pro）

本目录保存 MUSE Pi Pro（SpaceMIT K1X）板端当前使用的设备树源文件、编译产物、启动环境文件及历史备份。设备树用于启用 K1 的 UART4/UART5 并处理与 PCIe 的引脚复用冲突，使板端能够获得 `/dev/ttyS4`（STM32 主控）与 `/dev/ttyS5`（LD06 激光雷达）设备节点。

## 文件清单

| 文件 | 说明 | SHA-256 |
| --- | --- | --- |
| `k1-x_MUSE-Pi-Pro.dts` | 当前设备树源文件（已反编译/校准的可读源） | `f4a535f770f75f174a736f3586e2a731ee5c668294c1d2da005ccadc5f472b04` |
| `k1-x_MUSE-Pi-Pro.dtb` | 当前实际运行设备树；与板端 `/boot/spacemit/6.6.63/k1-x_MUSE-Pi-Pro.dtb` 一致 | `b2b2abec951db9ed233869f18546a1e9b356f77a33426be654607de55992546b` |
| `env_k1-x.txt` | U-Boot 启动环境：选择内核/ramdisk/dtb 目录 | — |
| `history/k1-x_MUSE-Pi-Pro.dtb.pre-uart5-20260523-171432` | 早期备份（UART4/UART5 未启用，PCIe 端口 2 启用） | `f550c6a0fd1c26ad64373063060cef84444ee314dabfdcdc64abdd88839a248e` |
| `history/k1-x_MUSE-Pi-Pro.dtb.pre-uart4-uart5-current` | 原始基线备份（与板端 `pre-uart-restore-20260622-223603` 相同） | `f755c6ace1367180330dd59d0f7c7a5f984a6c42cb8f2a14e07b2e788ce410ae` |
| `history/k1-x_MUSE-Pi-Pro.dtb.pre-uart4-uart5-before-pcie-disable` | 已启用 UART4/UART5、尚未关闭 PCIe 端口 2 的中间版本 | `2dd36d3f2270b8a2f853dda7f7ab5ac23234d35d43ca714c835a74fc9478c500` |

启动环境文件内容：

```text
knl_name=vmlinuz-6.6.63
ramdisk_name=initrd.img-6.6.63
dtb_dir=spacemit/6.6.63
```

U-Boot 根据 `env_k1-x.txt` 从 `/boot/spacemit/6.6.63/` 加载对应的 `k1-x_MUSE-Pi-Pro.dtb`。

## 当前设备树改动说明

与原始基线相比，当前设备树包含三组关键改动：

### 1. 启用 UART4（对应 `/dev/ttyS4`，STM32 主控）

- 节点：`/soc/uart@d4017300`（别名 `serial4`，Linux `ttyS4`）
- 状态：`status = "okay"`
- 引脚复用：`pinctrl-0 = <&uart4_3_grp>`（phandle `0x92`）
- 引脚组 `uart4_3_grp`：

| 字段 | 值 |
| --- | --- |
| 控制器基址 | `0xd4017300`（pinctrl 基址 `0xd401e000`） |
| 复用寄存器偏移 | `0x88`、`0x8c`、`0x90`、`0x94`（对应 pin 34–37） |
| 复用功能值 | `0x02` |
| 运行确认 | 板端 `/proc/device-tree/soc/uart@d4017300` 的 `status=okay`，debugfs 显示 pin 34–37 归属 `uart4_3_grp` |

### 2. 启用 UART5（对应 `/dev/ttyS5`，LD06 激光雷达）

- 节点：`/soc/uart@d4017400`（别名 `serial5`，Linux `ttyS5`）
- 状态：`status = "okay"`
- 引脚复用：`pinctrl-0 = <&uart5_3_grp>`（phandle `0x91`）
- 引脚组 `uart5_3_grp`：

| 字段 | 值 |
| --- | --- |
| 控制器基址 | `0xd4017400`（pinctrl 基址 `0xd401e000`） |
| 复用寄存器偏移 | `0x11c`、`0x120`、`0x124`、`0x128`（对应 pin 71–74） |
| 复用功能值 | `0x04` |
| 运行确认 | 板端 `/proc/device-tree/soc/uart@d4017400` 的 `status=okay`，debugfs 显示 pin 71–74 归属 `uart5_3_grp` |

### 3. 关闭 PCIe 端口 2（`pcie@ca800000`，解决引脚冲突）

- `uart4_3_grp` 使用的复用寄存器 `0x90`、`0x94`（pin 36、37）与 PCIe 控制器 2 的引脚组 `pcie2_1_grp`（`0x90/0x94/0x98`）及 `pcie2_5_grp`（`0xfc/0x94/0x224`）重叠，无法同时启用。
- 因此将 `/soc/pcie@ca800000` 的 `status` 从 `okay` 改为 `disabled`，保留 PCIe 端口 1（`/soc/pcie@ca400000`，`status=okay`，连接 USB3 Hub 与 RealSense 相机）。
- 其余状态保持默认：串口控制台 `serial@d4017000`（`ttyS0`，引脚 `0x114/0x118`）为 `okay`；`uart@d4017200` 为 `disabled`；PCIe 端口 0（`pcie@ca000000`）为 `disabled`。

### 版本演进对照

| 阶段 | UART4 (`d4017300`) | UART5 (`d4017400`) | PCIe 端口 2 (`ca800000`) |
| --- | --- | --- | --- |
| 原始基线（`pre-uart4-uart5-current` / 板端 `pre-uart-restore-20260622-223603`） | disabled | disabled | okay |
| 启用双串口（`before-pcie-disable`） | okay + `uart4_3_grp` | okay + `uart5_3_grp` | okay（存在引脚冲突） |
| 当前版本（`k1-x_MUSE-Pi-Pro.dtb`） | okay + `uart4_3_grp` | okay + `uart5_3_grp` | disabled |

## 板端运行状态核对

以下命令只读，可用于确认当前板端确实加载了本目录设备树：

```bash
sha256sum /boot/spacemit/6.6.63/k1-x_MUSE-Pi-Pro.dtb
cat /boot/env_k1-x.txt
for n in d4017300 d4017400; do
  cat /proc/device-tree/soc/uart@$n/status; echo
done
cat /proc/device-tree/soc/pcie@ca800000/status; echo
ls -l /dev/ttyS4 /dev/ttyS5 /dev/mymcu /dev/mylidar
readlink -f /dev/mymcu /dev/mylidar
```

正常结果应为：DTB 哈希与本目录一致；`/boot/env_k1-x.txt` 指向 `vmlinuz-6.6.63` 与 `dtb_dir=spacemit/6.6.63`；两个 UART 节点状态 `okay`；PCIe 端口 2 为 `disabled`；`ttyS4/ttyS5` 存在且由 udev 别名指向 `mymcu/mylidar`。

## 变更与部署方法

1. **备份**：保留板端现有 `/boot/spacemit/6.6.63/k1-x_MUSE-Pi-Pro.dtb` 与 `/boot/env_k1-x.txt`，确认当前内核版本与板卡型号为 MUSE Pi Pro / 6.6.63。
2. **修改源文件**：编辑 `k1-x_MUSE-Pi-Pro.dts` 中的节点状态与 `pinctrl-0`；引脚冲突评估参考 `pcie2_*_grp`、`uart4_3_grp`、`uart5_3_grp` 的寄存器偏移。
3. **编译与替换**：使用 `dtc -I dts -O dts -o /dev/null k1-x_MUSE-Pi-Pro.dts` 做语法检查、`dtc -I dts -O dtb -o k1-x_MUSE-Pi-Pro.dtb k1-x_MUSE-Pi-Pro.dts` 生成二进制；将新 DTB 复制到 `/boot/spacemit/6.6.63/` 后重启，确认 `/dev/ttyS4`、`/dev/ttyS5` 出现且无 PCIe/USB3 异常。
4. **回退**：重新放回备份 DTB 并重启；若串口无法打开，先核对设备树与实际引脚（参见 `../接线与引脚.md`）；改动设备树时保持 `env_k1-x.txt` 的内核/目录字段不变。

> 说明：设备树与启动环境为板级维护资料，不随 ROS 代码包自动安装；替换前需确认板卡/内核/引脚版本一致。
