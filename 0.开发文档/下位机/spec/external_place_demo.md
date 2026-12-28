# 外部放置三组 Demo：脚本调试与正式协议

本文维护三组动作的调试方法、协议用法、固件标识及[验证状态](#验证状态)。其他文档引用本页的验证记录，不另行维护一份测试结论。

## 三组动作

| 起始状态 | PC 路线 | ARM CMD / ArmCommand | 正式步数 |
|---|---|---|---:|
| 已确认夹持物品 | `release` | `0x10 TOP_PLACE_FROM_HOLD` / 16 | 8 |
| 空夹，物品位于左平台 | `release-left` | `0x11 TOP_PLACE_FROM_LEFT` / 17 | 17 |
| 空夹，物品位于右平台 | `release-right` | `0x12 TOP_PLACE_FROM_RIGHT` / 18 | 17 |

三者最终均将物品放到前方外部目标，空夹回 `top.safe`。原 `0x0E/0x0F PLACE_LEFT/RIGHT` 继续表示**把手中物品存放到车载左/右平台**，payload 仍只有 4 字节升降行程。

公共外部放置段：持物回 safe → 释放点上方 50 mm → 释放点上方 5 mm → 慢降最后 5 mm → 张爪 → 等待 300 ms → 竖直退出 → 空夹回 safe。

平台取物段：空夹回 safe → 张爪 → 高位转 J1 → 平台悬停 → 夹取点上方 5 mm → 慢降最后 5 mm → GRIP → 竖直抬升 → 沿高位通道回 safe。随后进入公共外部放置段，衔接处的 safe 不重复执行。只有接触式 GRIP 成功后才搬运；空夹、夹取超时或反馈故障均中止，不自动重试或继续放置。

接近、下降、平台夹取/抬升和外部释放/退出的 Pitch 均为 `pi/2 = 1.5707963267948966 rad`；safe 和高位过渡沿用已验证的 Pitch=0 通道。正式协议自动推进，PC 的 checkpoint 只保留为标定说明；300 ms 释放等待和各段反馈到位判定仍保留，跨段速度未做融合。

## 先用串口调试脚本（示例 COM7）

退出旧 Python 会话后重新启动；`reload` 只重新加载 JSON，Python 程序需重启更新。

脚本仍组合现有 MOVE_POSE/MOVE_LINEAR/MOVE_J1/GRIP/GRIPPER 基础命令，可先用已经支持这些命令及MOTION反馈的固件调试；直接发送新的0x10～0x12才需要烧录本次新固件。

```powershell
python Tools/arm_debug/arm_debug.py --port COM7  # 按实际蓝牙传出端口替换
```

在 `arm>` 依次查看 `status`、`motion`、`lift status`，确认载物、姿态和路径净空后，按起点只选一条。

- 手中已可靠夹持时用 `preview release`。
- 空夹、物品在左或右平台时用 `preview release-left` 或 `preview release-right`。

预览不运动，新选择会替换原计划。逐次输入 `step`，每步前人工检查夹取净空和支撑。`run` 一次执行剩余步骤，不在 checkpoint 暂停。PC 不做整链 IK 或碰撞预检。每组完成后需重新准备起点。正常调试可省略 `cargo`，操作者负责确认实物。

**`cancel` 只清除选择，`q` 退出，Ctrl+C 打断 PC 等待。以上操作和超时均不自动发送 STOP。** 机械臂与升降分别使用 `stop` 和 `lift stop`。未决结果确认后再继续运动。异常后按提示核实载物并更新记录，重新评估现场姿态。

开始时读取新鲜反馈，要求升降已回零、静止、无故障且行程在范围内，底盘 IDLE、无堵转。PC 在执行、步间暂停和等待期间监测平台，升降偏离参考超过 2 mm 时中止后续步骤。工具不自动调位，操作时确认其他控制端已停止发送。

## 点位与调参

唯一配置为 `Tools/arm_debug/profiles.json`。现场确认外部释放 TCP 暂采用 `[0.310,0,-0.040]` m；悬停/退出 Z=0.010，慢降前 Z=-0.035。该 TCP 是物品获得支撑时的夹爪工具参考点，不是地面、承物面或相机表面点。

左右夹取初值分别为 `[0.02308, ±0.09280, -0.0215]` m，沿用现有平台放置 TCP 作为试调初值；放置成功不意味着反向夹取深度合适，反向夹取需单独标定。悬停/抬升 Z=0.045，慢降前 Z=-0.0165，Roll 左=-0.169430、右=0.166916。四点分别保存为 `top.retrieve_left_*`、`top.retrieve_right_*`，与原 `top.place_left/right_*` 独立。

临时调试使用 `preview release X Y Z`，也可选 `release-left` 或 `release-right`。仅 `release.*` 相对点随目标平移。查看单点用 `preview point release.approach` 或 `preview point top.retrieve_left_hover`。去掉 `preview` 的 `point` 会直接运动，不自动补齐前置步骤。

持久调整请编辑 `profiles.json` 后 `reload`。修改 `profiles.release.target_xyz` 时同步平移 `actions` 下的 `release.approach/pre_down/down/retreat`。单独标定平台夹取时，同侧 hover/pre_down/down/lift 须保持 XY、Roll、Pitch 一致，hover > pre_down > down，lift > down，Pitch=π/2。修改目标或已执行步骤前先 `cancel`，重载后重新预览。详见[步间调参](arm_debug_workbench.md#步间调参)。

## 正式帧与上位机分工

三条新命令复用 16 字节 packed payload：`float32 x, y, z, expected_lift_z`，均小端；完整帧 24 字节。XYZ 是 `arm_base` 下**最终外部释放 TCP**。沿用 `A5 5A SRC 02 CMD SEQ 10 PAYLOAD CRC8`，CRC-8/ATM 覆盖 SRC 至 payload；BT SRC=0x01，HOST SRC=0x02。115200、8N1，串口助手使用 HEX 单次发送，不追加换行。

`0x10` 要求 GRIP_SUCCESS，普通角度合爪不满足该要求；`0x11/0x12` 与完整抓取命令一样，在已有持物确认时以 BUSY 拒绝，平台是否有物由上位机/人员准备并由 GRIP 反馈确认。三条都要求 ARM 空闲、完整新鲜反馈、LIFT 已回零/静止/无故障、CHASSIS 新鲜 IDLE/无堵转，行程与 expected_lift_z 误差≤2 mm。受理前断开硬件回调，用生产规划器预检**整条平台取物及外部放置路径**；不可达时零动作拒绝。执行中平台变化或故障中止；STOP 在释放前保留已确认夹持。

状态格式不变：STATUS=48、RESULT=60、MOTION=64、DEMO=16 字节。DEMO 的 step_count 为 8/17/17，step 从 0 开始；成功 progress=1、holding=3，表示张爪已完成，不表示外部传感器已经验证物品落稳。RESULT 与 DEMO 必须匹配 request_source/cmd/seq，最终整链 RESULT 才代表命令完成。

K1 使用 `/k1muse/arm/command`，command=16/17/18，填写 x/y/z 和 expected_lift_z_m。communication 调用既有 `make_arm_demo` 编码，不新增 ROS 字段。业务层先选择取物来源、确定外部支撑位置并换算释放 TCP，按工作空间调位、停稳，再使用新鲜坐标发送命令；涉及视觉时移动后须重新观测。深度相机给出的支撑表面点需结合物体尺寸/夹持偏移换算为释放 TCP。STM32 不识别物品、不导航，也不会根据 expected_lift_z 驱动升降。

当前 FetchDrug 仍仅执行已有的抓取 hold/left/right；新三组通过低层 ArmCommand 调用，尚未增加自动送出业务入口。相机/机械臂同升降时仍使用既有 camera→arm_base 变换，不额外叠加行程高度。

## 串口助手生成帧

用刚读取的实际 current_z 替换下面的 `0.200`：

```powershell
python -B Tools/arm_debug/serial_frames.py generate --source bt --lift-z 0.200 --release-target 0.310 0 -0.040
```

`--target` 仍只指定前三条完整抓取的抓取 TCP，`--release-target` 指定三条新命令的外部释放 TCP；省略时分别读取 profiles.top/release。每次只选对应命令的 HEX 行发送，不连发动作集合。行程、坐标、SRC 或 SEQ 改变后重新生成 CRC。

PC 调参时 `reload` 不更新板上动作表。标定完成并另获授权后才导出、构建和烧录。K1 需重新生成接口并共同部署 communication 及消费者。完整协议和原命令测试见[总协议](protocol.md)、[串口助手测试](serial_test.md)。

> 说明：本文记录 2026-10-30 前后的三组顶放/平台取物验证；当前活动动作表（`mdl_arm_carry_config.h`）已统一公共 Carry，步数与请求窗口见 [通信协议](protocol.md#当前活动动作表与步数)。本文的验证结论仅覆盖当时对应的固件、点位与场景。

## 验证状态

2026-10-30，依据当前会话记录：

| 范围 | 当前证据与状态 |
|---|---|
| 当前新 HEX | 现场确认已烧录本页列出的新固件 |
| 原 0x0B～0x0F 正常 BT 操作 | 此前现场确认动作正常 |
| 三组新增调试脚本 | 现场确认脚本动作测试正常 |
| 0x11：左平台取物后向外放置 | 在新固件、左平台有物且空夹的起点完成单帧测试，反馈动作正常 |
| 0x10 / 0x12 正式单帧 | 已有离线验证，单条实机结果待补 |
| 本次 0x11 的 RESULT / DEMO | 原始 RX 未提供，request_source/cmd/seq、终态与进度字段待复核 |
| 完整 ROS 2 构建、K1 部署、自动视觉与调位业务 | 未完成本轮整链验收 |

本次“动作正常”记录对应紧接着测试的0x11，不扩展成三条新命令全部完成协议验收。更换物品、托盘、软垫或夹持位置后，仍按本页调参流程核对相关点位。

## 维护与职责边界

- 协议常量和布局以 `mdl_control_protocol.h` 为准，K1/PC通过同步检查核对；本页不生成新的协议编号。
- 点位唯一来源是 `profiles.json`。PC 脚本逐条执行基础动作，由操作者用 `step` 控制暂停，导出器生成MCU动作表；正式执行复用MCU现有demo状态机和生产规划器。平台夹取点与平台放置点分别可调，初值相同也分别保存。
- `serial_frames.py` 用同一份demo清单生成命令并校验DEMO回包；抓取/释放目标和张爪角度读取同一次配置快照。它只生成/解析帧，不连接机器人。
- K1 communication只负责编解码、派发及反馈关联；业务层决定来源、目标、视觉/调位与恢复。当前FetchDrug仍保留既有抓取入口，新三组使用低层ArmCommand。
- 总协议（`spec/protocol.md`）、串口测试（`spec/serial_test.md`）与本文构成动作调试与验证记录；协议常量以 `Application/Module/mdl_control_protocol.h` 为准，点位以 `Tools/arm_debug/profiles.json` 为准。上位机侧接口与部署见 `2.上位机/` 与 `0.开发文档/上位机/`。

## 本轮验证与固件

三组默认路径及一个平移释放目标共六条路径通过当前生产FK/IK/规划器的离线检查；脚本取消、升降异常、目标隔离/联动保存和GRIP_EMPTY中止通过。实际MCU状态机/分发的八条demo完成回归、持物前提、不可达预检、STOP保持、平台变化和错误长度检查通过。K1纯C++与Python八条帧的交叉编码、CRC恢复和DEMO解码通过。以上使用理想端点及模拟夹取结果，不驱动硬件；完整 ROS 2 构建、GTest 与 K1 部署待验证。

当时构建产物：`MDK-ARM/EmbodiedAI_Robot/EmbodiedAI_Robot.hex`（构建生成，不入库），全量构建0错误0警告，现场确认已烧录。SHA-256：`58595e12b204e9ca2cd8be95cdcf5d1269cbf22209639549e6a0b296535374d8`。Code=113972、RO=6308、RW=1556、ZI=34228字节。Intel HEX记录校验通过，闪存数据120624字节，范围0x08000000～0x0801D72F。`MDK-ARM/out`仍是旧产物。
