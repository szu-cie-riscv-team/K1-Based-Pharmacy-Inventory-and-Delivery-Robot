# 用电脑和串口助手测试抓取、平台存放及外部放置

本流程用电脑代替 K1 手动给出最终 TCP 和升降行程，测试当前串口协议及 STM32 动作链。无需启动深度相机、ROS 2 或 K1；不验证视觉识别和自动底盘/升降调位。

当前固件、脚本与正式单帧测试的结果统一维护在[验证状态](external_place_demo.md#验证状态)，本页维护发送步骤和判据。

## BT 直接发帧：先抓取，再选择放置

先烧录包含 0x0B～0x12 的新固件；示例蓝牙传出端口为 COM7（按实际端口替换），115200、8N1、HEX 单次发送，不追加换行。

本轮包含全部八条demo的HEX路径、SHA-256及烧录记录见[固件标识](./external_place_demo.md#本轮验证与固件)。源码或生成动作表变更后须重新构建/烧录。烧录前先托住并取下已夹物品，复位后等待回零、再读取实际升降行程。

以下帧按一次实测回包的 current_z=0.2406060547 m 生成，抓取点为 [0.310,0,-0.040] m。只有升降仍在该位置（误差≤2 mm）、已回零/静止/无故障时适用；位置改变后按实际行程重新生成。

1. 空夹时发送抓取保持（0x0B）：

```text
A5 5A 01 02 0B 21 10 52 B8 9E 3E 00 00 00 00 0A D7 23 BD 6F 61 76 3E 6E
```

2. 等对应 RESULT COMPLETED、DEMO holding=2，确认已持物且空闲，再二选一发送：

仅放左（0x0E，SEQ=0x27）：

```text
A5 5A 01 02 0E 27 04 6F 61 76 3E 5D
```

仅放右（0x0F，SEQ=0x28）：

```text
A5 5A 01 02 0F 28 04 6F 61 76 3E 12
```

两条仅放置各 10 步，释放前不会重新张爪/抓取；成功终态 holding=3、progress=1。仅放置 payload=4 字节高度，完整帧=12 字节。持物后改用仅放置命令 0x0E/0x0F；0x0C/0x0D 保留完整抓放语义，会在持物起点返回 BUSY。纯角度合爪只改变夹爪角度，持物确认以 GRIP 接触检测为准；空夹发送 0x0E/0x0F 会返回 PRECONDITION。

抓取前已明确目的地时，也可直接从空夹状态发送 0x0C 或 0x0D，自动完成整个抓放。所有正式流程没有人工检查点。expected_lift_z 只用于平台状态校验，不参与 arm_base IK，也不会驱动升降。

## 1. 固件与连接

先构建、烧录包含 ARM 0x0B～0x12、DEMO 0x83 和当前 90° 动作表的新固件。仅修改 JSON 或在 PC 脚本 reload 不会更新板上动作。

| 接法 | 串口助手打开的端口 | 生成参数 | 帧 SRC |
|---|---|---|---|
| PC USB-TTL → STM32 USART2 | USB-TTL 的 COM 口 | `--source host` | 0x02 |
| PC 蓝牙 → HC-05 → STM32 USART3 | 蓝牙传出 COM 口 | `--source bt` | 0x01 |

USB-TTL 的 TX 接 STM32 RX，RX 接 STM32 TX，共地，使用匹配板端的 TTL 电平。两种接法均设置 115200、8 数据位、1 停止位、无校验、无硬件流控。选择 HEX 发送和 HEX 接收，不附加换行，关闭自动/循环发送。使用 USART2 时停止 K1 对该口的发送；关闭占用同一 COM 口的 PC 调试程序。

上电的 ARM/LIFT 自动回零结束后，检查回包：ARM 空闲无故障，LIFT `is_homed=1,is_busy=0,has_fault=0`，底盘 IDLE 且无堵转。LIFT `current_z` 是实际行程，不是离地高度，也不一定为零。

## 2. 读取实际升降行程

周期接收帧中，`A5 5A 10 03 80 ... 0C ...` 是 LIFT STATUS（payload 12 字节）。复制完整 HEX 帧到工具解析：

```powershell
python -B Tools/arm_debug/serial_frames.py decode "完整接收HEX"
```

也可保存不含时间戳、标签或 ASCII 栏的纯 HEX 接收内容，再用 `decode --file`。临时接收文件放系统临时目录。工具校验 CRC 并解析粘连帧，显示 LIFT `current_z`、回零/忙/故障状态；也解析 ARM STATUS、RESULT 和 DEMO。

## 3. 生成待发 HEX

在 STM32 项目根目录执行；以下 **0.200 仅为示例，必须换成刚读到的实际 current_z**：

```powershell
python -B Tools/arm_debug/serial_frames.py generate --source host --lift-z 0.200
```

蓝牙使用：

```powershell
python -B Tools/arm_debug/serial_frames.py generate --source bt --lift-z 0.200
```

该工具只打印 HEX，不打开串口、不发送命令。顶抓默认 TCP 读取当前 profiles.json，为 `[0.310,0,-0.040]` m（arm_base）；接近/抓取/抬升 Pitch 均为 pi/2。需要其他实际 TCP 时加 `--target X Y Z`；新一轮测试可加 `--seq 0x31` 使用新序号。抓取点须与实际测试物的位置对应，需由相机原始表面点换算后填入。

当前默认输出包括三条顶抓、两条车载平台存放、三条顶放、三条正抓、三条正放，以及 ARM_STOP、GRIPPER_OPEN 和 CHASSIS_STOP，每条已含正确 SRC、参数、小端 float32 和 CRC。`--release-target X Y Z` 独立指定外部释放TCP，默认读取 profiles.release；`--target` 仍只影响原抓取TCP。GRIPPER_OPEN角度读取同一配置中的actions.open，不另维护固定角度。改变 SRC、坐标、升降行程、张爪角度或 SEQ 后必须重新生成，不手工沿用旧 CRC。

正抓与正放分别读取 `profiles.front_pick` 和 `profiles.front_place`，当前均为 `[0.358,0,0.092]` m。用 `--front-pick-target X Y Z`、`--front-place-target X Y Z` 分别覆盖本次目标。旧版正抓配置无默认目标时，省略正抓参数就不生成那三帧。生成的帧数据需在实机上确认固件支持；下文八条旧命令的记录对应旧命令，0x13～0x18 另行测试。

仅当接 USART2、实际行程为 0.200 m、TCP 为 `[0.310,0,-0.040]` m 时，以下示例可直接复制：

抓取夹持，CMD=0x0B，SEQ=0x21：

```text
A5 5A 02 02 0B 21 10 52 B8 9E 3E 00 00 00 00 0A D7 23 BD CD CC 4C 3E 54
```

抓取放左，CMD=0x0C，SEQ=0x22：

```text
A5 5A 02 02 0C 22 10 52 B8 9E 3E 00 00 00 00 0A D7 23 BD CD CC 4C 3E 06
```

抓取放右，CMD=0x0D，SEQ=0x23：

```text
A5 5A 02 02 0D 23 10 52 B8 9E 3E 00 00 00 00 0A D7 23 BD CD CC 4C 3E FA
```

机械臂停止，SEQ=0x24：

```text
A5 5A 02 02 00 24 00 12
```

`expected_lift_z` 只用于检查升降位置，不会移动升降；与 current_z 相差超过 0.002 m 时拒绝请求。

## 4. 按独立场景逐条测试

1. 摆放与当前 TCP 对应的测试物，给当前动作路径和放置平台留出空间。
2. 单次发送 TOP_PICK_HOLD，等待匹配请求的最终结果。成功结束于 safe 并保持夹持。
3. 给已夹物品提供支撑，再发送工具生成的 GRIPPER_OPEN；收到该命令 COMPLETED 和新鲜空闲状态后取下/重新摆放测试物。固件仍锁存 GRIP 成功时，直接发下一条 demo 会 BUSY。
4. 分别测试 TOP_PICK_PLACE_LEFT、TOP_PICK_PLACE_RIGHT。两条均包含完整抓取，属组合命令；每次重新摆放测试物并清空对应托盘，三条 HEX 逐条发送。
5. 执行中可单次发 ARM_STOP，原 demo 应 ABORTED，STOP 自身 COMPLETED；它停止 ARM，已确认的夹持保持。中断后从实际姿态重新评估，再开始新测试。

无物测试通常在 GRIP 阶段以 FAILED/GRIP_EMPTY 结束，验证的是链路和前半段；不会继续进入左右放置。完整放置链测试需要实际夹取成功。

## 5. 判断回包

复制完整 RX HEX 到 `serial_frames.py decode`，检查 RESULT 中的 `request_source/request_command/request_sequence`，不是 MCU 外层帧 SEQ。工具 JSON 数值是十进制，例如 33=0x21。

| 回包 | 预期 |
|---|---|
| ARM RESULT 0x81，code=1 | ACCEPTED，已受理，尚未完成 |
| ARM DEMO 0x83，state=1 | 正在执行；step 为 0 起始步骤，顶抓为 7/16/16 步，平台存放为 10 步，顶放为 8/17/17 步，正抓为 7/17/17 步，正放为 8/18/18 步 |
| ARM RESULT，code=3 | 整个 demo COMPLETED |
| 抓取保持完成的 DEMO | state=2、holding=2、progress=1 |
| 存放或对外释放完成的 DEMO | state=2、holding=3、progress=1 |
| ARM RESULT，code=2 | REJECTED，查看 reason |
| ARM RESULT，code=4 | ABORTED，被 STOP 等中断 |
| ARM RESULT，code=5 | FAILED，查看 reason 和 fault_source |

常见 reason：1 BUSY；3 IN_FAULT；4 TORQUE_DISABLED；7 IK_UNREACHABLE；9 GRIP_EMPTY；14 FEEDBACK_STALE；16 PRECONDITION。PRECONDITION 先核对实际升降行程、已回零/空闲/无故障、底盘 IDLE。周期状态帧持续到达时，请求是否受理以匹配的 `RESULT` 为准。

测试记录建议保留接法/SRC、所发整帧、TCP、发送时 LIFT current_z、匹配的 RESULT 和终态 DEMO。临时日志放系统临时目录。正式协议无人工检查点，左右平台点仍须按当前实机验证。

## 外部放置与从左右平台取出

0x10 TOP_PLACE_FROM_HOLD、0x11 TOP_PLACE_FROM_LEFT、0x12 TOP_PLACE_FROM_RIGHT 均携带外部释放TCP XYZ+expected_lift_z（16字节），分别8/17/17步，成功holding=3。0x10要求已确认持物；0x11/0x12要求空夹并提前备好对应平台物品。三条都将物品放到外部目标，方向与原0x0E/0x0F向车载平台存放相反。

以下示例只适用于示例蓝牙端口 COM7、实际升降仍为0.2406060547 m、释放TCP=[0.310,0,-0.040]；先读取新鲜状态，行程不同时必须重新生成：

TOP_PLACE_FROM_HOLD：

```text
A5 5A 01 02 10 29 10 52 B8 9E 3E 00 00 00 00 0A D7 23 BD 6F 61 76 3E A5
```

TOP_PLACE_FROM_LEFT：

```text
A5 5A 01 02 11 2A 10 52 B8 9E 3E 00 00 00 00 0A D7 23 BD 6F 61 76 3E 0D
```

TOP_PLACE_FROM_RIGHT：

```text
A5 5A 01 02 12 2B 10 52 B8 9E 3E 00 00 00 00 0A D7 23 BD 6F 61 76 3E 5A
```

每次只发送一组对应命令，等待匹配的整链 RESULT 结束；每组完成后再准备下一组。脚本逐步调试、完整前提和点位说明见[外部放置三组](external_place_demo.md)。

三组协议验收可以按以下顺序准备起点，所有步骤均等待对应RESULT=COMPLETED后再继续：先0x0B抓取保持，再0x10外放；随后0x0C抓取存左，再0x11从左取出外放；最后0x0D抓取存右，再0x12从右取出外放。每次前方物品、TCP与平台状态都须对应当前场景，三条新命令分别从各自起点测试。

PC回包解码已补齐0x10～0x12的DEMO命令白名单，并增加全部八条DEMO报告及非法step的回归检查；使用本仓库当前serial_frames.py解析，旧版工具会把新组的有效DEMO误报为invalid ARM DEMO status。此修复不改变帧格式或固件。
