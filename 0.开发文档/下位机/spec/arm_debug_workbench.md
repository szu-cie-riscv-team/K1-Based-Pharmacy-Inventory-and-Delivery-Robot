# SO101 机械臂与升降调试台使用说明

> 本文原为固件工程 `Tools/arm_debug/README.md`；文中命令均以固件工程根目录（`3.下位机/EmbodiedAI_Robot`）为当前目录执行，代码与配置路径相对该根目录。

双击 `start_debug.bat` 或直接运行 `python -B arm_debug.py` 默认启用公共 Carry，无需 `--config`。PC 从一份 `profiles.json` 展开动作，每步发送一条基础命令，等匹配的完成结果和新鲜反馈后再继续。等待步骤由 PC 计时，不发运动帧。调参过程中使用已支持这些基础命令的固件，无需为每次改点位重新烧录。

**旧命令有变化。** 以前的 `top-pick`、`run top-pick` 等直接入口已停用。新版用 `preview top-pick` 选择，再输入 `step` 或 `run`。只有显式 `fw top-pick` 会直接向 STM32 发送单帧组合命令。旧版的 `run 动作名` 会立即运动，换电脑时先核对代码版本。

## 启动与离线预览

需要 Python 3.10+。保留完整的 EmbodiedAI_Robot 仓库，工具启动要读取 Application 下的协议与限位头文件。两台 Windows 电脑均可使用下列目录约定。首次安装时从仓库根目录运行。

```powershell
python -m venv ..\.venv-arm-debug
..\.venv-arm-debug\Scripts\python.exe -m pip install -r Tools/arm_debug/requirements.txt
```

双击 `Tools/arm_debug/start_debug.bat`，优先使用上述环境，找不到时使用 PATH 中的 Python。也可以在 `Tools/arm_debug` 目录用已激活的 Python 环境执行下列命令。

```powershell
python -B arm_debug.py list
python -B arm_debug.py list points
python -B arm_debug.py preview top-pick
python -B arm_debug.py preview front-pick
python -B arm_debug.py preview front-release-left
python -B arm_debug.py preview front-release 0.430 0.012 0.042
python -B arm_debug.py preview point common.carry
```

以上命令无需连接设备。实机端运行 `python -B arm_debug.py`，选蓝牙传出端口，收到 ARM STATUS 后进入 `arm>`。连接不自动回零、移臂或升降。启动和 `status` 显示的短版本号来自已加载的配置文件，仅反映配置版本，板上固件版本需另行确认。

## 调试时常用的命令

| 用途 | 在 `arm>` 输入 |
| --- | --- |
| 机械臂 | `home` 复位、`ready` 到准备位、`carry` 持物运输、`stop` 停机械臂 |
| 夹爪 | `open` 张开、`close` 到 close_angle、`gripper 0.4` 按弧度定位、`grip` 接触夹持。只有 GRIP 成功才确认夹持 |
| 升降 | `lift home` 回零、`lift 0.20` 或 `lift z 0.20` 到绝对行程（米）、`lift status`、`lift stop`、`lift clear-fault` |
| 查看 | `status`、`motion`、`monitor 5`、`cargo`、`list` 列路线、`list points` 列单点、`help`、`exit` |
| 单点 | `preview point 点位名 [X Y Z]` 仅查看，`point 点位名 [X Y Z]` 直接运动。固定点不接受 XYZ |
| 序列 | `preview 动作名 [X Y Z]` 选中并预览，`step` 只走一步，`run` 从当前位置执行到末尾一次，`cancel` 清除选择，`reload` 重读文件 |
| 高级手动 | `j1` 只读，`j1 30`、`joints J1 J2 J3 J4 J5` 默认度，可加 `--rad`。另有 `xyz X Y Z`、`pose X Y Z R P`、`movel X Y Z R P`，单位 m / rad |

**实机前提**　先确认载物、起始姿态和整条路径净空，确保底盘、升降静止、其他控制端停发、独立急停可用。PC 模式没有固件组合请求的整链 IK 预检和整链独占。后面的运动段仍可能被拒绝。PC 采样可能漏掉瞬态，预览也不做碰撞检测。

**中断**　执行时控制台同步等待。Ctrl+C 打断 PC 等待，返回提示符后才可输入下一条命令。Ctrl+C、超时、`cancel`、退出都不会自动发 STOP，在途动作可能仍在继续。`stop` 只作用于机械臂，`lift stop` 只作用于升降。结果确认后再继续运动；`cargo` 和 `reload` 不会清除未决指令，工具也不会自动重发、回零或松爪。

**过温**　首次收到舵机过温位（0x1）即预警，`status` 保留原始故障位。PC 按 ARM STATUS 的 MCU 时间戳跨步骤计时，连续达到固件头文件定义的 `SO101_ARM_OVER_TEMP_CONFIRM_MS`（当前 5000 ms）才触发过温互锁。收到过温位清零的反馈后重新计时。板端已确认故障、其他故障位和反馈过期仍立即触发原有互锁。PC 按收到的采样计时，两帧之间的温度变化不在记录范围内。中断后不会自动续跑或发送 STOP。

## 步间调参

1. 在 `arm>` 依次查看 `status`、`motion`、`lift status`，现场确认夹爪和平台载物、姿态、升降与净空。用 `preview front-pick` 选择默认目标并核对计划。预览不发运动帧，正常调试可省略 `cargo`。
2. 每次输入 `step` 完成一个编号步骤。完成第 3 步后，可以调整尚未执行的 `carry.distances_m.clearance.pick_in` 并保存文件。活动序列中没有后台自动加载。
3. 输入 `reload`。工具只在无在途或未决请求时切换配置，核对整份配置、已执行的指令和参数、选定 TCP、对应配置基准与标定范围、原升降参考、当前反馈和互锁。它列出变化并停在第 4 步前。输入 `step` 走第 4 步，或 `run` 完成剩余动作。
4. 重载失败会保留上次配置和进度，锁住序列及依赖配置的动作。修正后再次 `reload`。要改已执行的步骤、目标或全局安全参数，先 `cancel`，再 `reload`，核实实物并重新预览。重新选择从第一步开始，不自动恢复姿态。

查询和更新 `cargo` 记录都不改变进度。手动移动、升降、夹爪、停止和固件动作会清除已选序列。命令失败或运动中断后按实际情况核实持物和平台占用。真实抓放前可单步检查 `test-left` 或 `test-right`，这两条为空载试走，含张爪、慢降和落稳等待，不发 GRIP。

### 公共 Carry 与共用标定

- `profiles.json` 版本 3 保存本轮 PC 参数和现场标定。`reload` 只读这一个文件。启动时应看到“PC 公共 Carry 已启用”。用 `preview ready` 核对 `common.carry`，该预览不选择路线。直接输入 `ready` 或 `carry` 会立即移动到同一姿态，均不操作夹爪。
- `carry.carry_xz` 默认 [0.165, 0.060] m，Y 和 Roll 为 0，Pitch 为 π/2。`carry.bridge` 默认 [0.290, 0, 0.090, 0.80, 0.55]，单位为 m 和 rad。侧转沿用左右平台的 J1 转角，平台取物后保持夹爪向下回正。
- `settings` 管超时和反馈容差，`profiles` 保存顶抓顶放参考点，`actions` 保存共用的爪角、等待、平台独立抓放点及顶抓顶放动作。顶抓顶放的目标应与 `top.pick_down`、`release.down` 对应。修改共用标定会影响 PC 规划及旧固件的离线对照。
- PC 的 14 条组合路线和 2 条空载路线由 `arm_debugger/carry.py` 拼接。旧固件专用的目标、动作和序列隔离在 `firmware` 内。调整 PC 正抓正放使用 `carry` 区，`firmware` 区仅对应旧固件。正抓要求旧标定启用，PC 试验配置不直接导出为固件表。
- 首次验证使用 `preview` 和逐次 `step`。PC 预览不做碰撞检测或整链逆解预检。空载确认底座、手指及平台净空后再带物，特别留意左侧 J1 限位。平台互锁贯穿整条 PC 序列及暂停期间。

## 载物记录

`cargo` 查询当前会话，初始手、左平台、右平台均为 `?`（未知）。手动记录仅供显示，不判断路线或平台占用，异常后也无需补填。操作者负责逐次核实实物。按 **手、左、右** 顺序记录现场情况。手可用 `empty`、`held`、`?`，平台可用 `empty`、`loaded`、`?`。

- `cargo empty` 表示三处全空。只确认手和右侧为空可用 `cargo empty ? empty`。
- `cargo empty empty loaded` 表示手空、左空、右侧有物。
- `cargo held empty empty` 表示手中有物且两侧空。声明只更新 PC 记录，固件仍会检查真实夹持状态。

人工记录只作备注，不改变持物状态。`close` 和 `gripper` 只控角度。PC 等待匹配的 GRIP 成功结果和新鲜反馈，固件整链还要核对终态 DEMO。抓空立即中止，不继续搬运。松爪后涉及的平台记为 `?`，落稳情况须现场确认。

本次会话已通过反馈确认持物时，只能选择从手中放置的路线；重新抓取、平台取出、空载试走、复位、关扭矩、任意爪角和单点张爪均被阻止。手动释放前先托稳物品，再输入 `open`。切换控制端或重启后需重新确认夹持状态。

动作异常后核实设备和物品位置，先处理故障与未决请求。中断的路线不会自动恢复，重新选择前检查起始姿态和路径。手动记录不能清除真实持物保护、故障或未决请求。

## 路线名与固件命令对照

表内名称供 `preview 名称` 和 `fw 名称` 使用。前者选择 PC 序列，后者立即请求板端整链。

| 命令 | 动作 | 固件命令 | 可选 XYZ |
| --- | --- | --- | --- |
| `top-pick` | 前方顶抓，提起持物 | 0x0B | 抓取点 |
| `top-left` / `top-right` | 前方顶抓后放入左 / 右平台 | 0x0C / 0x0D | 抓取点 |
| `place-left` / `place-right` | 将已夹持的物品放入左 / 右平台 | 0x0E / 0x0F | 无 |
| `release` | 将手中物品放回前方 | 0x10 | 释放点 |
| `release-left` / `release-right` | 从左 / 右平台抓起，顶放 | 0x11 / 0x12 | 顶放释放点 |
| `front-release` | 手持正放 | 0x13 | 正放释放点 |
| `front-release-left` / `front-release-right` | 从左 / 右平台抓起，正放 | 0x14 / 0x15 | 正放释放点 |
| `front-pick` | 正抓持有 | 0x16 | 正抓抓取点 |
| `front-left` / `front-right` | 正抓后存入左 / 右平台 | 0x17 / 0x18 | 正抓抓取点 |

每条 `fw` 动作仅发送一帧组合请求，固件执行内部步骤。PC 核对来源、命令、序号、时间戳、RESULT、DEMO 终态和后续反馈。脚本不调度底盘、不自动选高、不循环执行任务。发送时使用最新升降实测行程 `current_z`，不用升降目标值。

`top-pick` 使用 `profiles.json` 的 `profiles.top.target_xyz`，`release` 系列使用 `profiles.release.target_xyz`。当前两者都是 `0.310 0 -0.040`。坐标为当前升降位置下的 `arm_base` 末端 TCP，单位米。临时输入如 `preview top-pick 0.300 0 -0.040`，只对本次生效。PC 使用本次加载的点位，`fw` 使用板上固化点位。要使用其他 PC 配置，在启动时加 `--config 文件路径`。

### 正抓与正放

> 版本提示：PC 公共 Carry 试验配置默认 `carry.front_pick`/`carry.front_place` 为 `[0.430, 0, 0.040]` m；当前固件活动动作表请求窗口为 X 425～435 mm、Y ±15 mm、Z 35～45 mm，默认参考点同为 `[0.430, 0, 0.040]` m。冻结旧表 `mdl_arm_demo_config.h` 与 `firmware.profiles` 仍保留 `[0.358, 0, 0.092]` m，仅用于旧表对照。PC 试验配置经确认后再导出到固件。

- `carry.front_pick` 和 `carry.front_place` 是独立 TCP，默认均为 [0.430, 0, 0.040] m，Roll=π/2、Pitch=0。PC 仅接受 X 425～435、Y −15～15、Z 35～45 mm。输入最终 TCP，勿重复补偿药盒表面偏移。每次只处理一个 50 mm 药盒，允许翻面，间距现场调整。
- `preview front-pick 0.430 0.012 0.042` 只平移本次相对点。固定点与平台点不变，省略 XYZ 恢复默认值。用 `preview point front_pick.approach` 查看单点，去掉 preview 会立即运动。
- `carry.distance_set` 默认为 `clearance`，正抓抓进 60 mm，其余进退 70 mm。`standard` 四项均为 60 mm。距离在 `carry.distances_m` 内按米配置。正抓在 GRIP 成功后先按 `carry.pick_lift_m` 提离 5 mm，再后撤、翻腕、收臂。撤离前核实药盒确实离开承物面。
- 正放送入后以 0.2 倍速慢降最后 5 mm，使用 `front_place.open` 张开至 1.1 rad，等待 0.3 s 再退出。单独正抓或正放各 10 步，带平台各 19 步。抓空、互锁失败或超时均不自动重试。
- `fw` 请求板端旧链，适用于旧固件验证。旧正抓正放目标由 `firmware.profiles` 提供，不使用 PC 的新 TCP。`serial_frames.py` 用于旧固件帧对照。`export_demo_profile.py --check` 只读对照旧表，可能提示过期，不覆盖活动表。

## 固件整链异常排查

出现 `reason=16` 表示固件的前置条件检查失败。保留完整中断输出、`status` 和 `motion`。重点查看请求序号、DEMO 阶段、夹持状态、升降参考值和最大偏移、底盘状态及堵转位。

- 刚发出就被拒绝时，核对持物要求、升降回零及平台状态。正抓还要核对固件的 `ARM_DEMO_FRONT_PICK_ENABLED`。
- 已执行到下放后，先核对升降行程是否偏离请求值超过 2 mm，升降是否在动或故障，底盘是否空闲、有无堵转。固件还检查底盘内部状态是否超过 100 ms 未更新。PC 接收间隔与固件内部时龄不同，PC 采样可能漏掉瞬态。
- `place-right` 的张爪、等待落稳、竖直退出分别为 step 5、6、7。`top-right` 对应 step 11、12、13。步骤从 0 开始。

PC 调试台编号从 1 开始，固件 DEMO 步号从 0 开始。

## 离线检查

开发检查使用 `python -B -m unittest discover -s tests` 和 `python -B export_demo_profile.py --check`。后者核对仓库里的固件动作表，实机烧录版本另行核对。

在 `Tools/arm_debug` 目录运行 `python -B ../check_protocol_sync.py` 可同时核对 MCU、PC 调试台与 `robo_k1` 上位机的组合命令接口；`--mcu-only` 只检查 MCU/PC，`--require-front` 要求上位机具备正抓/正放接口，`--host` 可指定其他上位机源码目录。离线测试使用模拟目标验证偏移、指令和帧内容；现场净空与抓取效果在实机上确认。
