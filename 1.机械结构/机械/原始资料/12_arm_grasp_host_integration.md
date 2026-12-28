# 机械臂抓取系统交接文档

## 1. 文档用途

本文档说明当前工程中机械臂抓取相关的系统边界、坐标约定、通信接口、Top/Side 动作链、固件运动策略、上位机职责、调试方法和验收要求，面向下位机、上位机、视觉和任务规划开发人员。

工程目标平台为 STM32G474VCT6。本文档描述的是仓库当前实现；正式交接时应同时记录固件提交号、机械结构版本、舵机标定版本和业务配置文件版本。

### 1.1 事实来源

| 内容 | 文件 | 作用 |
|---|---|---|
| ARM 通信协议 | [Comunicate_Protocol.md](Comunicate_Protocol.md) | 帧格式、命令、STATUS、RESULT 和仲裁规则 |
| ARM 模块接口 | [mdl_so101_arm.h](../Application/Module/SO101ARM/mdl_so101_arm.h) | 机械臂公共类型、状态和控制接口 |
| ARM 参数 | [mdl_so101_arm_config.h](../Application/Module/SO101ARM/mdl_so101_arm_config.h) | 工作空间、运动门限、关节和夹爪参数 |
| ARM 运动实现 | [mdl_so101_arm.c](../Application/Module/SO101ARM/mdl_so101_arm.c) | IK、PTP、水平连续轨迹和故障处理 |
| 舵机通信 | [dev_sts_servo.c](../Application/Device/dev_sts_servo.c) | STS 同步读写、普通位置命令和位置流 |
| 抓取业务配置 | [demo_tuning_profile.json](../Tools/demo_tuning_profile.json) | Top/Side 位姿和夹爪张开角度 |
| 抓取规划 | [grasp_plan.py](../Tools/demo_support/grasp_plan.py) | 生成与传输无关的 ARM/夹爪动作计划 |
| 抓取执行 | [grasp.py](../Tools/demo_support/grasp.py) | 预检、执行和 Demo 空夹重试 |
| 调试入口 | [demo_console.py](../Tools/demo_console.py) | 单命令、抓取链、监控和工作空间测试 |

参数以源码和 `demo_tuning_profile.json` 为准。上位机不应维护一份脱离工程版本的下位机参数副本。

## 2. 系统能力与责任边界

### 2.1 能力矩阵

| 模块 | 当前能力 | 责任边界 |
|---|---|---|
| ARM 固件 | HOME、STOP、精确 XYZ/位姿目标、夹爪角度、自主夹取、清故障、关闭扭矩 | 负责目标校验、IK、关节控制、舵机反馈和命令结果，不负责视觉、底盘定位或业务重试 |
| 抓取规划 | Top、Side、固定基准位姿、动态抓取目标、接近/夹取/退离计划 | 只生成 ARM 和夹爪步骤，不生成底盘或升降动作 |
| 抓取执行器 | 状态预检、逐命令 SEQ 关联、RESULT 等待、Demo 限次空夹重试 | 是蓝牙/Python 参考实现，不是 ROS2 包 |
| LIFT 固件 | HOME、绝对高度移动、STOP、清故障、状态与结果上报 | 抓取计划不直接控制升降；升降由任务总状态机定位并验收 |
| CHASSIS 固件 | 速度控制、STOP、里程计与状态上报 | 正式抓取定位由上位机闭环完成 |
| 视觉/上位机 | 选择 Top/Side、坐标变换、底盘与升降定位、二次识别、动态目标、业务重试 | 必须保证目标时效、坐标系、单位、动作顺序和失败收敛 |

### 2.2 抓取模块明确不承担的能力

- 不接收物品类别，也不按箱子、瓶子、雨伞等类别选择夹爪角度或检测阈值。
- 不自动控制底盘和升降；`expected_lift_z_m` 只用于确认升降已在预期位置。
- 不提供通用碰撞规划、障碍物地图或全程笛卡尔直线保证。
- 不在下位机保存业务重试次数，不负责重新识别或生成下一次抓取目标。
- 不可靠检测“夹爪角度不变但物体已滑落”的事件；搬运过程掉落检测需要视觉或额外传感器。

## 3. 坐标、单位与安装关系

### 3.1 ARM 坐标系

ARM 命令使用机械臂基座坐标系 `arm_base`：

- `+X`：底盘前方。
- `+Y`：底盘左侧。
- `+Z`：竖直向上。
- 长度单位：m。
- 角度单位：rad。
- 位姿顺序：`[x, y, z, roll, pitch]`。

ARM 的 XYZ 表示 `arm_base` 下的末端工具坐标，不是相机原始坐标、物体中心或绝对离地坐标。

### 3.2 ARM、LIFT 与底盘关系

当前安装参数：

| 参数 | 数值 |
|---|---:|
| ARM 基座相对底盘 X | 0.030406 m |
| ARM 基座相对底盘 Y | 0 m |
| LIFT 零位时 ARM 基座 Z | 0.222 m |
| ARM 基座相对底盘 yaw | 0 rad |

当升降高度为 `z_lift`，ARM 末端位置为 `(x_a, y_a, z_a)` 时：

```text
x_chassis = 0.030406 + x_a
y_chassis = y_a
z_chassis = 0.222 + z_lift + z_a
```

视觉变换必须使用目标观测时刻对应的 `LIFT.current_z`。相机若安装在升降机构上，还必须使用同一时刻的动态相机 TF。

### 3.3 配置与计划数据版本

- `demo_tuning_profile.json` 的 `schema_version` 为 `2`。
- `coordinate_frame` 必须为 `arm_base`。
- 配置单位必须为 `m`、`rad`、`ms`。
- `grasp_plan.py` 输出的计划 `schema_version` 为 `5`。
- 计划固定声明 `positioning_owner="caller"` 和 `controls=["arm","gripper"]`。
- 正式抓取步骤只使用 `arm_pose`、`gripper` 和 `grip`。

## 4. ARM 通信接口

完整帧格式和字段定义见 [Comunicate_Protocol.md](Comunicate_Protocol.md)。抓取集成需要使用以下命令：

| 命令 | CMD | Payload | 当前语义 |
|---|---:|---|---|
| `STOP` | `0x00` | 无 | 停止当前目标、保持当前姿态并释放控制来源 |
| `HOME` | `0x01` | 无 | 回到配置的 5 关节和夹爪 HOME 目标 |
| `MOVE_XYZ` | `0x02` | `float x,y,z` | 精确位置目标，不改变夹爪目标 |
| `MOVE_POSE` | `0x03` | `float x,y,z,roll,pitch` | 精确末端位姿目标，不改变夹爪目标 |
| `GRIPPER` | `0x04` | `float gripper_rad` | 设置夹爪角度，不改变 ARM 目标 |
| `CLEAR_FAULT` | `0x05` | 无 | 从故障或扭矩关闭状态进入恢复和 HOME 流程 |
| `DISABLE_TORQUE` | `0x06` | 无 | 关闭舵机扭矩并释放控制来源 |
| `GRIP` | `0x07` | 无 | 基于反馈自主闭合、接触确认和稳定保持 |

### 4.1 精确目标契约

`MOVE_XYZ` 和 `MOVE_POSE` 只有在目标通过工作空间、IK 误差和关节硬余量检查后才会被接受。接受时 `RESULT.accepted_x/y/z` 应与 `requested_x/y/z` 一致；拒绝时保持原目标，不进行径向回退或目标改写。

粗工作空间边界为：

| 项目 | 范围 |
|---|---:|
| X | -0.550～+0.550 m |
| Y | -0.550～+0.550 m |
| Z | -0.550～+0.600 m |
| `R=sqrt(X²+Y²)` | 0～0.550 m |

粗边界只用于排除明显非法请求。目标仍需满足 IK 位置误差不超过 0.005 m，且关节解距离硬限位至少保留 0.02 rad。X、Y、Z、Roll、Pitch 和当前关节构型共同决定可达性，不能把各轴极值组合成保证可达的矩形空间。

### 4.2 控制来源与命令覆盖

- `BT` 和 `HOST` 都可以控制 ARM，但运动命令需要通过来源仲裁。
- 同一来源的新合法运动目标可以覆盖当前运动目标；旧命令上报 `SUPERSEDED`。
- 新目标不可达时，旧目标仍被废弃，ARM 保持当前姿态并等待新目标。
- 目标完成后释放控制来源。
- 当前控制来源 10000 ms 未刷新时，ARM 自动 STOP 并释放控制来源。
- `STOP` 和 `DISABLE_TORQUE` 允许任何来源执行。

### 4.3 STATUS 与 RESULT

ARM 任务周期为 10 ms，STATUS 周期为 50 ms。STATUS 是状态快照，RESULT 是单条命令的生命周期结果；调度必须使用 `RESULT.request_seq` 和原请求关联。

| RESULT | 含义 | 上位机处理 |
|---|---|---|
| `ACCEPTED (1)` | 命令已受理 | 校验请求和接受目标一致，继续等待同 SEQ 终态 |
| `REJECTED (2)` | 命令未执行 | 停止当前动作链，根据原因重新定位或规划 |
| `COMPLETED (3)` | 命令按自身语义完成 | 校验 `request_cmd` 后进入下一步 |
| `ABORTED (4)` | 命令已停止 | 不得视为完成 |
| `FAILED (5)` | 执行过程中失败 | 结合原因、故障源、STATUS 和诊断码处理 |
| `SUPERSEDED (6)` | 命令被新目标替代 | 停止等待旧命令 |

主要拒绝/失败原因：

| 数值 | 原因 | 推荐处理 |
|---:|---|---|
| 1 | `BUSY` | 等待当前命令终态，或确认安全后 STOP |
| 2 | `OWNER` | 检查控制来源和命令超时 |
| 3 | `IN_FAULT` | 人工确认原因后进入故障恢复 |
| 4 | `TORQUE_DISABLED` | 确认机械环境安全后恢复 |
| 5 | `PARAM` | 修正 payload、有限值、长度或单位 |
| 6 | `TARGET_OUT_OF_RANGE` | 重新生成目标或重新定位 |
| 7 | `IK_UNREACHABLE` | 改变位置或姿态，不得强行执行 |
| 8 | `UNKNOWN_CMD` | 检查协议版本 |
| 9 | `GRIP_EMPTY` | 退回、重新识别并执行限次重试 |
| 10 | `GRIP_TIMEOUT` | 停止任务并检查夹爪执行状态 |
| 11 | `GRIP_FEEDBACK` | 停止自动重试并检查舵机反馈链路 |

## 5. 固件运动策略

### 5.1 MOVE_POSE 路径选择

固件根据当前姿态和目标姿态选择执行方式。满足全部条件时使用水平连续笛卡尔轨迹，否则使用关节 PTP：

| 条件 | 门限 |
|---|---:|
| 起点 | 上一个位姿目标有效且已经到达 |
| 水平位移 | ≥ 0.020 m |
| 总位移 | ≤ 0.100 m |
| 垂直位移 | ≤ 水平位移的 50% |
| Roll 变化 | ≤ 0.020 rad |
| Pitch 变化 | ≤ 0.020 rad |

关节 PTP 只保证到达最终关节解，不保证末端沿两姿态之间的笛卡尔直线运动。Top 的垂直抓取段属于关节 PTP；实际设备需要为可能的前摆、侧摆和结构包络保留碰撞余量。

### 5.2 水平连续轨迹

水平连续轨迹用于短距离、姿态基本不变的水平接近或退离：

1. 接受命令前按不大于 0.005 m 的路径间距检查整条轨迹，且预检样本数不少于 10。
2. 预检选择并锁定同一 IK 肘型分支，拒绝不可达、跨分支或关节动态不满足的路径。
3. 运行时使用五次时间缩放，按 10 ms 周期生成关节目标。
4. 轨迹时长同时受 0.050 m/s 笛卡尔速度、0.150 m/s² 笛卡尔加速度和关节动态约束，最短 0.250 s。
5. J1～J5 在水平轨迹和终点 settling 阶段使用位置流；只有量化后的编码器目标变化时才同步写目标位置寄存器。
6. 位置流不在每个轨迹点重复写入 ACC、time 和 speed。普通 PTP、Top 和夹爪继续使用标准舵机命令格式。
7. 切换到普通关节目标、HOME、夹爪命令、STOP、取消轨迹或进入致命故障时关闭位置流。

该策略不需要上位机发送中间点，也不增加通信协议。上位机对每个业务位姿只发送一条 `MOVE_POSE`。

### 5.3 自主夹取

自动抓取使用无参数 `GRIP`：

- 闭合目标：`-0.06 rad`。
- 闭合速度：`180`。
- 闭合加速度：`10`。
- 空夹位置容差：`0.02 rad`。
- 夹取超时：5000 ms。
- 反馈超时：250 ms。
- 接触确认使用位置停滞、速度、电流和负载变化。
- 接触成立后锁定当前反馈角度，逐步恢复保持扭矩并确认位置稳定。

`GRIPPER(1.3 rad)` 的 `COMPLETED` 只表示夹爪张开角度完成；`GRIP` 的 `COMPLETED` 才表示检测到物体并完成稳定保持。

## 6. Top 与 Side 抓取能力对照

### 6.1 基准位姿

Top：

| 名称 | X | Y | Z | Roll | Pitch |
|---|---:|---:|---:|---:|---:|
| `safe` | 0.240 | 0 | 0.180 | 0 | 0 |
| `pick_approach` | 0.240 | 0 | 0.040 | 0 | 1.500 |
| `pick_down` | 0.240 | 0 | -0.010 | 0 | 1.500 |
| `pick_lift` | 0.240 | 0 | 0.040 | 0 | 1.500 |

Side：

| 名称 | X | Y | Z | Roll | Pitch |
|---|---:|---:|---:|---:|---:|
| `safe` | 0.240 | 0 | 0.180 | π/2 | 0 |
| `pick_approach` | 0.350 | 0 | 0.130 | π/2 | 0 |
| `pick_insert` | 0.430 | 0 | 0.130 | π/2 | 0 |
| `carry_safe` | 0.240 | 0 | 0.180 | π/2 | 0 |

### 6.2 动作链与运动类型

| 阶段 | Top | Side |
|---|---|---|
| 初始安全位 | `top.safe`，PTP | `side.safe`，PTP |
| 张开夹爪 | 动作链首步，`GRIPPER(open_rad)` | 到达 safe 后，`GRIPPER(open_rad)` |
| 接近 | `top.pick_approach`，PTP | `side.pick_approach`，PTP |
| 到抓取位 | `top.pick_down`，垂直主导，PTP | `side.pick_insert`，80 mm 水平连续轨迹 |
| 夹取 | `GRIP` | `GRIP` |
| 退离 | `top.pick_lift`，垂直主导，PTP | 返回动态 `side.pick_approach`，水平连续轨迹 |
| 结束安全位 | `top.safe`，保持夹持 | `side.carry_safe`，保持夹持 |

完整顺序：

```text
Top:
gripper.open -> top.safe -> top.pick_approach -> top.pick_down
-> gripper.grip -> top.pick_lift -> top.safe

Side:
side.safe -> gripper.open -> side.pick_approach -> side.pick_insert
-> gripper.grip -> side.pick_retreat -> side.carry_safe
```

两条动作链结束后都保持夹持，不自动放置、回 HOME、移动底盘或改变升降高度。

### 6.3 动态抓取目标

调用方可以传入二次识别得到的最终 `target_xyz_arm_base`：

- Top 以 `pick_down` 为锚点，变换 `pick_approach`、`pick_down` 和 `pick_lift`。
- Side 以 `pick_insert` 为锚点，变换 `pick_approach` 和 `pick_insert`；退离反向复用动态 `pick_approach`。
- 径向距离和方向绕固件 J1 轴心计算，不绕 `arm_base (0,0)` 计算。
- 最终 `pick_down` 或 `pick_insert` 的 XYZ 严格等于调用方目标。
- `safe` 和 `carry_safe` 使用固定配置，不随目标变换。
- 变换后的每个目标仍须通过下位机精确 IK。

### 6.4 配置字段使用范围

| 配置字段 | 当前使用者 |
|---|---|
| `top.safe/pick_approach/pick_down/pick_lift` | Top 正式抓取计划 |
| `side.safe/pick_approach/pick_insert/carry_safe` | Side 正式抓取计划 |
| `gripper.open_rad` | Top/Side 张开夹爪，当前为 1.3 rad |
| `top.place_approach/place_down/place_lift` | `static-seq` 定时放置演示 |
| `tolerance.top_lift_z` | `static-seq` Top 放置段 Z 容差 |
| `side.place_*`、`side.retreat_safe` | 已纳入配置校验和调试位姿，目前不属于正式抓取计划 |

## 7. 上位机接入契约

### 7.1 正式业务流程

```text
导航到任务点
-> 识别目标并选择 top/side
-> 计算底盘和升降定位量
-> 底盘、升降闭环到位并停止
-> 重新识别
-> 生成 target_xyz_arm_base
-> 执行 ARM/夹爪抓取计划
-> 根据 GRIP RESULT 继续搬运或进入重试/故障流程
```

第一次识别用于整体定位。底盘和升降停止后必须重新识别，再生成最终 ARM 抓取目标。

### 7.2 抓取请求字段

| 字段 | 要求 |
|---|---|
| `variant` | `top` 或 `side`，由目标抓取姿态决定 |
| `target_xyz_arm_base` | 二次识别后的精确抓取点，单位 m |
| `expected_lift_z_m` | 定位完成后的升降绝对高度 |
| `request_id` | 上位机内部关联识别、定位、命令和业务结果；不写入当前下位机协议 |

物品名称和识别标签可以作为上位机业务元数据保存，但不进入抓取规划接口。

### 7.3 动作前预检

真实设备连接下，参考执行器在发送首条执行器命令前检查：

1. ARM 和 LIFT 均已收到新鲜 STATUS。
2. ARM 无故障且不忙。
3. LIFT 无故障且不忙。
4. LIFT 已 HOME。
5. `grasp-exec` 的 `expected_lift_z_m` 位于工程范围内。
6. `abs(LIFT.current_z - expected_lift_z_m) <= 0.002 m`。

预检失败时零动作退出，不自动 HOME、不自动清故障，也不发送新的 ARM 目标。

### 7.4 命令执行规则

1. 每条 ARM/夹爪命令使用新的 SEQ。
2. 每步等待相同 `request_seq` 的终态后再进入下一步。
3. ARM 位姿命令必须 `COMPLETED`、无故障且位置误差合格。
4. 自动张开使用全局 `gripper.open_rad`；参考执行器张开容差为 0.12 rad。
5. `GRIP` 只有收到对应的 `COMPLETED` 才表示抓取成功。
6. 任意 `REJECTED`、非空夹 `FAILED`、`ABORTED`、`SUPERSEDED` 或超时都终止本次动作链。
7. 上位机不得在接近位和抓取位之间自行生成密集轨迹点。

抓取位姿的上位机业务位置容差建议不大于 0.010 m；最终判定仍以对应命令的 RESULT、故障状态和业务容差共同决定。

### 7.5 空夹重试

正式上位机应按一次业务请求管理重试次数：

1. 第一次收到 `GRIP FAILED + GRIP_EMPTY + fault_source=NONE` 后，停止后续搬运。
2. 张开夹爪并退回该变体安全位。
3. 重新获取视觉目标并重新计算 `target_xyz_arm_base`。
4. 使用全新的命令 SEQ 执行第二次完整抓取链。
5. 第二次仍为空夹时结束该业务请求。

`GRIP_TIMEOUT`、`GRIP_FEEDBACK` 或非零 `fault_source` 属于执行器或通信异常，不进入普通空夹自动重试。

`top-pick` 和 `side-pick` 调试入口会对确认的空夹自动重试一次，但由于脚本没有视觉输入，重试会复用同一目标。`grasp-exec` 执行单次计划，不自动重试，适合作为正式上位机接入参考。

## 8. 升降与定位要求

- `MOVE_Z` 有效范围为 0.020～0.500 m。
- LIFT 未 HOME 时拒绝 `MOVE_Z`。
- 调用方必须等待匹配 `request_seq` 的 `COMPLETED`，并检查 `STATUS.current_z`。
- 升降运动前应将 ARM 收到 `top.safe` 或经过验证的等价安全位姿。
- 升降改变 ARM 基座在底盘坐标系下的高度，不改变同一 ARM 局部业务位姿。
- 底盘应使用里程计或视觉闭环定位，到位后发送 STOP；固定速度乘固定时间只能用于演示，不能作为正式定位方案。
- 小量底盘残差应通过二次识别转换为动态 ARM 目标；超出验证范围时应重新定位，不得静默调整抓取点。

## 9. 调试入口

### 9.1 REPL

```powershell
cd D:\EDC_work\2026EmbedGameYYC\EmbodiedAI_Robot\Tools
python demo_console.py --port COM13 repl
```

常用命令：

```text
arm home
arm stop
arm clear-fault
arm xyz <x> <y> <z>
arm pose <x> <y> <z> <roll> <pitch>
gripper <rad>
grip
lift home
lift stop
lift z <z>
top <pose_name>
side <pose_name>
top-pick [target <x> <y> <z>]
side-pick [target <x> <y> <z>]
grasp-exec <top|side> target <x> <y> <z> lift <z>
monitor <seconds>
```

定位与抓取解耦示例：

```text
lift home
lift z 0.208
grasp-exec top target 0.238 0.006 -0.012 lift 0.208
```

示例坐标只说明接口格式，实际目标必须来自本次定位后的重新观测。

### 9.2 命令行模式

```powershell
python Tools/demo_console.py --port COM13 --confirmed arm home
python Tools/demo_console.py --port COM13 top-pick --target 0.240 0.000 -0.010
python Tools/demo_console.py --port COM13 side-pick --target 0.430 0.000 0.130
python Tools/demo_console.py --port COM13 grasp-exec --variant side --target 0.430 0.000 0.130 --expected-lift 0.208
python Tools/demo_console.py --port COM13 --monitor 5 monitor
```

可使用 `--dry-run` 查看发送帧而不打开串口。默认串口为 COM13，波特率为 115200，默认协议来源为 `bt`。

### 9.3 纯规划接口

```python
from demo_support import build_grasp_plan

plan = build_grasp_plan(
    profile=profile,
    variant="side",
    target_xyz=(0.430, -0.040, 0.130),
)
portable_data = plan.to_dict()
```

该接口不打开串口、不移动执行器，适合上位机移植和动作链静态检查。

### 9.4 辅助测试入口

| 入口 | 用途 | 使用限制 |
|---|---|---|
| `static-seq` | Top 抓取、定时底盘移动和放置演示 | 不控制升降，不作为正式定位方案 |
| `workspace-scan` | 扫描配置的前方工作空间 | 需要空载、清场并持续监护 |
| `safety-soak` | 越界拒绝、边界和长时间运动测试 | 需要明确测试范围和现场急停能力 |
| `monitor` | 只读取状态和结果 | 不发送运动命令 |

## 10. 联调与验收

### 10.1 软件检查

每次 ARM、舵机驱动、协议或抓取配置变更后至少执行：

1. C 源码格式检查。
2. ARMClang 静态语法和警告检查；无需在该步骤生成固件。
3. `demo_tuning_profile.json` 加载与字段校验。
4. Top/Side 抓取计划结构回归。
5. Top/Side 运动策略门限回归，确认 Top 垂直段为 PTP、Side 插入/退离为水平连续轨迹。
6. 协议帧 dry-run，确认每个业务位姿只生成一条 `MOVE_POSE`。

### 10.2 实机验收顺序

1. 清空机械臂工作区，确认急停和断电手段有效。
2. 空载执行 HOME、STOP、Top 各命名位姿和 Side 各命名位姿。
3. 空载执行完整 `top-pick`，测量抓取下降/抬升过程的最大水平偏移和结构包络。
4. 空载执行完整 `side-pick`，测量插入/退离的最大 Z 偏移、抖动和末端轨迹误差。
5. 使用目标物分别完成 Top 和 Side 抓取，验证 `GRIP COMPLETED` 后的保持稳定性。
6. 人为空夹，验证第一次重定位重试和第二次失败收敛。
7. 验证 LIFT 未 HOME、高度不匹配、目标不可达、ARM BUSY、GRIP_TIMEOUT、GRIP_FEEDBACK 和舵机故障路径。
8. 盒子 Top、盒子 Side、伞 Top、瓶子 Side 各完成一次完整业务链。
9. 三种物品分别执行建议不少于 20 次连续抓取统计，并关联上下位机版本。

### 10.3 已记录的能力数据

以下数据用于制定测试起点，不构成其他姿态或组合坐标的可达保证：

| 项目 | 条件 | 记录结果 |
|---|---|---:|
| ARM 专项位置误差 | Top/Side 测试 | 最大 3.7 mm |
| LIFT 专项位置误差 | 升降测试 | 最大 1.5 mm |
| Top 单姿态前向 | `Y=0,Z=0.050,Roll=0,Pitch=1.500` | `X_max≈0.3052 m` |
| Top 完整链绕 J1 | `R_J1=0.201165,Z=-0.010,Roll=0,Pitch=1.500` | `θ_J1=-90°～+90°` |
| Side 前向 | `Y=0,Z=0.180,Roll=π/2,Pitch=0` | `X_max≈0.4713 m` |
| Side 左右 | `X=0.430,Z=0.180,Roll=π/2,Pitch=0` | `Y≈-0.1884～+0.1884 m` |

通用精确模式扫描记录：

| ARM Z | 观测径向边界范围 | 基准点结果 | 最大位置误差 |
|---:|---:|---:|---:|
| 0.020 m | 0.281～0.435 m | exact 10 / rejected 50 | 0.0168 m |
| 0.180 m | 0.327～0.471 m | exact 20 / rejected 40 | 0.0181 m |
| 0.340 m | 0.301～0.408 m | exact 20 / rejected 40 | 0.0170 m |

扫描共包含 180 个基准点，其中 50 个精确接受、130 个安全拒绝。二分测界是上位机测试方法，不属于固件运动策略。

### 10.4 当前实机关注项

- Top PTP 不约束两姿态之间的笛卡尔路径，需要持续记录下降和抬升时的最大前摆量。
- Side 水平连续轨迹需要在实际负载和供电条件下统计最大 Z 偏移、抖动幅度和碰撞余量。
- J1 后方 `|azimuth|>90°` 不属于当前业务工作区扫描范围。
- STATUS/RESULT 不回传末端 Roll/Pitch 实测值。
- 极限边界连续高频运行可能触发热保护；边界扫描记录中出现过瞬时过温标志 `0x00000001`。

## 11. 常见问题处理

| 现象 | 判断 | 处理 |
|---|---|---|
| `grasp preflight: arm busy state=4 active_cmd=0x03` | ARM 正在执行 `MOVE_POSE` | 等待该 SEQ 终态；若需中止，确认安全后执行 `arm stop`，不要使用 clear-fault 代替 STOP |
| `IK_UNREACHABLE` | 完整位姿或路径预检不可达 | 调整底盘、升降、目标位置或姿态，保留原始失败记录 |
| Top 下探出现前摆 | 当前段使用关节 PTP | 增大周边净空、调整安全位或目标姿态；单终点 PTP 不提供直线约束 |
| Side 没有进入连续轨迹 | 起点未到达或门限条件不满足 | 检查上一目标是否完成、位移、Z 差和 Roll/Pitch 差值 |
| Side 连续段抖动 | 可能涉及目标量化、舵机跟随、机械间隙、供电或负载 | 确认固件为位置流实现，检查总线错误和反馈，记录各关节曲线后再调速度/加速度 |
| `GRIP_EMPTY` | 到闭合边界仍无有效接触 | 安全退回、重新识别、限次重试 |
| `GRIP_TIMEOUT` | 夹取未在时限内结束 | 停止自动流程并检查夹爪执行状态 |
| `GRIP_FEEDBACK` | 夹爪反馈缺失或不可信 | 检查舵机供电、总线和反馈新鲜度，不自动重试 |
| LIFT mismatch | 当前升降高度与请求预期不一致 | 禁止执行 ARM 链，重新定位或更新正确请求 |

## 12. 维护与交接清单

### 12.1 必须同步的内容

- ARM、舵机、协议和任务源码。
- `Tools/demo_support/` 完整目录。
- `Tools/demo_console.py`。
- `Tools/demo_tuning_profile.json`。
- 本文档和通信协议文档。
- 固件提交号、上位机提交号、机械结构版本和舵机零位/限位记录。
- 最近一次 Top/Side 空载轨迹和带载抓取验收结果。

### 12.2 需要重新验收的变化

以下任一项目变化后，都应重新执行第 10 节相关测试并更新配置和文档：

- 舵机零位、方向、软限位或型号。
- 连杆、末端工具、夹爪或机械臂安装位置。
- ARM/LIFT/相机坐标变换。
- IK、关节分支、目标接受策略或轨迹门限。
- Top/Side 位姿和动态目标变换规则。
- 夹爪接触、空夹、保持扭矩、速度或超时参数。
- 升降范围和到位容差。
- 底盘、外壳、货架或周边障碍物布局。
- 供电能力、通信周期或舵机总线配置。

### 12.3 交接完成条件

1. 接手者能够说明 Top/Side 动作链、PTP/水平连续轨迹的选择条件以及各模块责任边界。
2. 能够使用 REPL 独立完成状态监控、HOME、STOP、单姿态和完整抓取测试。
3. 能够根据 `request_seq`、RESULT、拒绝原因和故障源定位一次失败。
4. 能够修改业务位姿后完成静态检查、计划回归和分阶段实机验收。
5. 能够从二次视觉结果生成 `arm_base` 动态抓取目标，并在失败时安全收敛。
