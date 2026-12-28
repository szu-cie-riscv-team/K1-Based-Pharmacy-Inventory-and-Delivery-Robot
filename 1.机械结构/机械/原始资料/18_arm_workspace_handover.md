# SO101 工作空间与抓取链接入说明

## 1. 用途与交付边界

本文档面向上位机、视觉和任务规划开发，适用于 2026-07-17 当前固件、机械结构和抓取配置。

当前交付的是下位机抓取动作契约和蓝牙参考实现，不是 ROS2 包。上位机可以按现有架构移植，但必须保持坐标、动作顺序、完成判定和控制权边界一致。

关键文件：

- [业务配置](../Tools/demo_tuning_profile.json)：对象、变体、姿态、夹爪参数和稳定时间的唯一业务配置源。
- [规划核心](../Tools/demo_support/grasp_plan.py)：生成与传输无关的 ARM/夹爪步骤。
- [参考执行器](../Tools/demo_support/grasp.py)：预检及蓝牙协议执行参考。
- [调试入口](../Tools/demo_console.py)：CLI、REPL、工作空间和安全测试入口。
- [通信协议](Comunicate_Protocol.md)：命令、STATUS 和 RESULT 定义。

不得另建一份下位机参数快照。Git 交接时应同步上述文件、整个 `Tools/demo_support/` 目录和本文件，并记录下位机提交号。

## 2. 当前有效控制契约

- `MOVE_POSE` 和 `MOVE_XYZ` 都是精确目标：可达才接受，不可达则拒绝并保持当前目标，不径向回退、不改写目标。
- `top-pick`、`side-pick` 和 `grasp-exec` 只控制 ARM/夹爪，不控制底盘或升降。
- Top 固定升降和 Side layer 已删除。升降统一由调用方使用 `MOVE_Z`/`lift z` 控制。
- `grasp-exec` 要求调用方提供最终 `arm_base` 目标和预期升降高度；升降高度仅用于预检，不会触发升降动作。
- `static-seq` 仅保留旧的定时底盘抓取/放置演示，不移动升降，不可作为正式定位方案。
- 规划输出 `schema_version=2`、`positioning_owner="caller"`、`controls=["arm","gripper"]`，步骤只包含 `arm_pose`、`gripper` 和 `wait`。

动作前预检要求：

1. ARM、LIFT 状态为新鲜数据，且均无故障、不忙。
2. LIFT 已 HOME。
3. `grasp-exec` 的 `expected_lift_z_m` 与 `LIFT.current_z` 误差不超过工程 `LIFT_REACHED_EPS_M`，当前为 0.002 m。
4. 预检失败时零动作退出，不自动 HOME、不自动清故障。

## 3. 坐标系与升降

### 3.1 坐标定义

机械臂基座坐标系 `arm_base` 与底盘坐标系轴向对齐：

- `+X`：底盘前方。
- `+Y`：底盘左侧。
- `+Z`：竖直向上。
- 长度单位：m；角度单位：rad。

ARM 命令的 XYZ 都是 `arm_base` 下的末端工具坐标，不是相机原始坐标、物体中心或绝对离地坐标。

当前安装参数：

| 参数 | 数值 |
|---|---:|
| ARM 基座相对底盘 X | 0.030406 m |
| ARM 基座相对底盘 Y | 0 m |
| LIFT 零位时 ARM 基座 Z | 0.222 m |
| ARM 基座相对底盘 yaw | 0 rad |

当升降高度为 `z_lift`，ARM 末端为 `(x_a,y_a,z_a)` 时：

```text
x_chassis = 0.030406 + x_a
y_chassis = y_a
z_chassis = 0.222 + z_lift + z_a
```

视觉变换必须使用实时 `LIFT.current_z`。相机若随升降运动，还要使用对应时刻的动态 TF。

### 3.2 升降约束

- `MOVE_Z` 当前有效范围：0.020～0.500 m。
- 未 HOME 时 `MOVE_Z` 会被拒绝。
- 调用方必须等待匹配 `request_seq` 的 `COMPLETED`，并检查 `STATUS.current_z`。
- 升降运动前应先把 ARM 收到 `top.safe` 或等价安全位姿。
- 升降改变整机高度，不改变 ARM 局部坐标下的同一业务位姿。

## 4. 对象、姿态与动作链

### 4.1 对象和夹爪参数

| 对象 | 变体 | 预设 | 开启 | 闭合 | 开/合容差 | 稳定时间 |
|---|---|---|---:|---:|---:|---:|
| 盒子 `box` | Top | `box_top` | 1.30 | 0.40 | 0.05 rad | 800 ms |
| 盒子 `box` | Side | `box_side` | 1.30 | 0.40 | 0.05 rad | 800 ms |
| 伞 `umbrella` | Top | `umbrella_top` | 1.30 | 0.40 | 0.05 rad | 800 ms |
| 瓶子 `bottle` | Side | `bottle_side` | 1.30 | 0.45 | 0.05 rad | 800 ms |

对象和变体必须显式传递；不能只根据对象名猜测 Top/Side。即使当前参数相同，不同对象的预设也应独立保留，便于后续标定。

### 4.2 Top

基准抓取位姿：

| 名称 | X | Y | Z | Roll | Pitch |
|---|---:|---:|---:|---:|---:|
| `safe` | 0.240 | 0 | 0.180 | 0 | 0 |
| `pick_hover` | 0.300 | 0 | 0.050 | 0 | 1.500 |
| `pick_down` | 0.240 | 0 | -0.010 | 0 | 1.500 |
| `pick_lift` | 0.240 | 0 | 0.020 | 0 | 1.500 |

执行顺序：

```text
gripper.open
-> top.safe
-> top.pick_hover
-> top.pick_down
-> gripper.close
-> wait settle_time_ms
-> top.pick_lift
-> top.safe
```

结束时保持夹持，不自动放置、回 HOME、移动底盘或升降。

### 4.3 Side

基准抓取位姿：

| 名称 | X | Y | Z | Roll | Pitch |
|---|---:|---:|---:|---:|---:|
| `safe` / `carry_safe` | 0.240 | 0 | 0.180 | π/2 | 0 |
| `pick_approach` | 0.350 | 0 | 0.130 | π/2 | 0 |
| `pick_clearance` | 0.350 | 0 | 0.180 | π/2 | 0 |
| `pick_insert` | 0.430 | 0 | 0.130 | π/2 | 0 |
| `pick_pre_insert` | 0.430 | 0 | 0.180 | π/2 | 0 |

执行顺序：

```text
side.safe
-> gripper.open
-> side.pick_approach
-> side.pick_clearance
-> side.pick_insert
-> gripper.close
-> wait settle_time_ms
-> side.pick_pre_insert
-> side.carry_safe
```

Side 不再接受 layer。结束时保持夹持，不自动放置、移动底盘或升降。

### 4.4 动态目标

最终目标必须是重新观测后得到的 `arm_base` 末端抓取点：

- Top 以 `pick_down` 为锚点变换 `pick_hover`、`pick_down`、`pick_lift`。
- Side 以 `pick_insert` 为锚点变换 `pick_approach`、`pick_clearance`、`pick_insert`、`pick_pre_insert`。
- 径向距离和方向绕当前固件 J1 轴心计算，不绕 `arm_base (0,0)` 计算。
- 最终 `pick_down`/`pick_insert` XYZ 严格等于传入目标。
- `top.safe`、`side.safe` 和 `side.carry_safe` 保持固定。
- 可达性最终以下位机精确 IK 的 RESULT 为准。

## 5. 工作空间

### 5.1 固件粗边界

| 项目 | 范围 |
|---|---:|
| X | -0.550～+0.550 m |
| Y | -0.550～+0.550 m |
| Z | -0.550～+0.600 m |
| `R=sqrt(X²+Y²)` | 0～0.550 m |

粗边界只能快速排除明显非法请求，不保证 IK 可达。固件还要求 IK 位置误差不超过 0.005 m，关节解距离硬限位至少保留 0.02 rad。

### 5.2 已测条件边界

| 类型 | 固定条件 | 测得边界 |
|---|---|---:|
| Top hover 单姿态前向（旧探测） | `Y=0,Z=0.050,Roll=0,Pitch=1.500` | `X_max≈0.3052 m` |
| Top 完整抓取链绕 J1 | `R_J1=0.201165,Z=-0.010,Roll=0,Pitch=1.500` | `θ_J1=-90°～+90°`，`Y=-0.201165～+0.201165 m` |
| Side 前向 | `Y=0,Z=0.180,Roll=π/2,Pitch=0` | `X_max≈0.4713 m` |
| Side 左右 | `X=0.430,Z=0.180,Roll=π/2,Pitch=0` | `Y≈-0.1884～+0.1884 m` |

旧的固定 X 改变 Y 的测试没有绕真实 J1 轴心旋转，结果已作废。当前 Top 抓取左右范围以完整动作链绕 J1 的实测结果为准。`X_max≈0.3052 m` 只表示 `pick_hover` 单姿态的旧前向探测值，不代表动态 Top 抓取链的前向边界。

X、Y、Z、Roll、Pitch 和当前关节构型共同影响可达性。表中极值不能组合成矩形角点，也不能套用到其他姿态。

### 5.3 通用扫描结果

精确模式在 LIFT=0.020 m、五个水平方向和六组 Roll/Pitch 下扫描：

| ARM Z | 观测径向边界范围 | 基准点结果 | 最大位置误差 |
|---:|---:|---:|---:|
| 0.020 m | 0.281～0.435 m | exact 10 / rejected 50 | 0.0168 m |
| 0.180 m | 0.327～0.471 m | exact 20 / rejected 40 | 0.0181 m |
| 0.340 m | 0.301～0.408 m | exact 20 / rejected 40 | 0.0170 m |

二分测界只是脚本探测手段，不是固件运动策略。下位机始终只会精确接受，或拒绝并保持；不会执行二分、回退或目标调整。表中最小值不是保证可达半径，最大值也不能用于其他方向或姿态。

## 6. 协议完成与拒绝语义

| RESULT | 上位机处理 |
|---|---|
| `ACCEPTED (1)` | 已受理；校验 `accepted_*` 与 `requested_*` 一致，继续等待终态 |
| `REJECTED (2)` | 目标未执行；终止本次动作并根据原因重新定位或规划 |
| `COMPLETED (3)` | 检查无故障且 `current_*` 与 `accepted_*` 的误差满足业务要求 |
| `ABORTED (4)` | 已停止，不得视为完成 |
| `FAILED (5)` | 执行故障，停止流程并检查 STATUS/diag/fault |
| `SUPERSEDED (6)` | 已被新命令替代，旧命令不再等待 |

所有结果必须使用 `RESULT.request_seq` 与请求关联。抓取位姿建议业务位置容差不大于 0.010 m。

主要 ARM 拒绝原因：

| 数值 | 原因 | 处理 |
|---:|---|---|
| 1 | BUSY | 等待或停止当前动作 |
| 2 | OWNER | 检查控制权 |
| 3 | IN_FAULT | 进入人工确认后的故障恢复流程 |
| 4 | TORQUE_DISABLED | 确认安全后恢复 |
| 5 | PARAM | 修正 payload |
| 6 | TARGET_OUT_OF_RANGE | 重新定位或生成目标 |
| 7 | IK_UNREACHABLE | 改变位置或姿态，不得强行到达 |
| 8 | UNKNOWN_CMD | 检查协议版本 |

夹爪命令完成只说明夹爪到达设定角度，不代表物品抓取成功。物品确认由视觉或其他传感器负责。

## 7. 上位机需要完成的工作

### 7.1 完整流程

```text
导航到任务点
-> 相机识别并选择 object/variant
-> 计算底盘和升降定位量
-> 底盘、升降闭环到位并停止
-> 重新识别
-> 生成最终 target_xyz_arm_base
-> 执行等价 grasp-exec 动作计划
-> 根据 RESULT/STATUS 和抓取确认结束任务
```

第一次识别结果只用于定位。底盘和升降停止后必须重新识别，再生成最终 ARM 目标。

### 7.2 抓取请求

上位机内部至少保留：

| 字段 | 要求 |
|---|---|
| `object_name` | `box`、`umbrella` 或 `bottle` |
| `variant` | 对象支持的 `top` 或 `side` |
| `target_xyz_arm_base` | 二次识别后的精确末端抓取点，单位 m |
| `expected_lift_z_m` | 定位后的升降绝对高度 |
| `request_id` | 上位机内部关联视觉、定位和抓取结果；不写入当前下位机协议 |

### 7.3 视觉、底盘与升降

上位机负责：

1. 校验识别时间戳、坐标系、单位和有限值，并完成相机、底盘、升降、工具之间的 TF。
2. 根据期望 ARM 抓取点计算底盘 X/Y/yaw 和升降目标。
3. 底盘使用里程计或视觉闭环控制速度，到位后发送 STOP；不得用固定速度乘固定时间作为最终定位。
4. 升降先 HOME，再执行绝对 `MOVE_Z`，等待 COMPLETED 并检查 `current_z`。
5. 定位稳定后重新识别；若底盘仍有小量残差，将其转换为最终动态 ARM 目标。
6. 目标超出已验证补偿范围时重新定位或退出，不静默回退到另一个点。

### 7.4 动作执行

上位机可移植 `grasp_plan.py`，也可在自身语言中实现等价状态机。必须：

1. 同步 `demo_tuning_profile.json` 的对象、姿态、夹爪参数和稳定时间。
2. 保留 Top/Side 中间位姿和动作顺序。
3. 每条 ARM/夹爪命令使用新 SEQ，等待相同 `request_seq` 的终态。
4. 只有 COMPLETED、无故障且误差合格时进入下一步。
5. 任一步 REJECTED、FAILED、ABORTED、SUPERSEDED 或超时都立即终止。
6. 抓取模块只拥有 ARM/夹爪；底盘和升降由上位机总状态机管理。

蓝牙 Demo 是协议与动作参考，不要求上位机启动 Python、使用蓝牙或改变现有 ROS2 架构。

### 7.5 异常与验收

上位机必须覆盖：目标丢失、底盘定位超时、升降未 HOME/故障/未到位、抓取预检失败、IK 拒绝、ARM 执行故障和物品滑落。故障恢复不得由抓取链自动清故障、HOME 或重复不可达目标。

最低联调验收：

1. 盒子 Top、盒子 Side、伞 Top、瓶子 Side 各完成一次完整链路抓取。
2. 底盘有小量残差时，二次识别后使用动态目标完成抓取。
3. 升降高度不匹配时，在首条 ARM 命令前零动作拒绝。
4. IK 不可达时，下位机拒绝且上位机不继续、不改写目标强行到达。
5. 分别验证识别丢失、底盘超时、升降故障和 ARM 失败后的停止路径。
6. 三种物品分别完成建议不少于 20 次连续抓取统计，并关联上下位机版本。

## 8. 下位机调试方式

启动 REPL：

```powershell
cd D:\EDC_work\2026EmbedGameYYC\EmbodiedAI_Robot\Tools
python demo_console.py --port COM13 repl
```

定位与抓取解耦示例：

```text
lift home
lift z 0.208
grasp-exec box top target 0.238 0.006 -0.012 lift 0.208
```

示例数值只说明接口格式，实际目标必须来自本次定位后的重新观测。

其他入口：

```text
top-pick box [target x y z]
top-pick umbrella [target x y z]
side-pick bottle [target x y z]
side-pick box [target x y z]
static-seq [box|umbrella]       # 旧完整演示，不作正式接口
monitor 2
arm clear-fault                 # 仅在人工确认安全后执行
```

纯规划参考：

```python
from demo_support import build_grasp_plan

plan = build_grasp_plan(
    profile=profile,
    object_name="bottle",
    variant="side",
    target_xyz=(0.430, -0.040, 0.130),
)
portable_data = plan.to_dict()
```

## 9. 已验证范围与未覆盖项

已验证：

- Top/Side 专项最大 ARM 位置误差 3.7 mm，升降专项最大误差 1.5 mm。
- 精确模式扫描 180 个基准点：50 个精确接受、130 个安全拒绝；未观察到越界请求被强行执行。
- Top/Box 动态链在 `R_J1=0.201165 m`、`θ_J1=-90°～+90°`、`Z=-0.010 m`、`Roll/Pitch=0/1.500 rad` 下逐档实机通过。
- 预检的故障、忙碌、升降故障/忙碌/未回零路径均在首条命令前退出；高度超范围和对象/变体不匹配为零 TX。
- 解耦版计划和动作帧已完成静态回归，三种物品仍需按第 7.5 节完成整链实机验收。

未覆盖：

- J1 后方 `|azimuth|>90°` 未纳入业务工作区扫描。
- 未验证任意两个可达点之间的直线笛卡尔轨迹；当前为关节空间过渡。
- STATUS/RESULT 不回传末端 Roll/Pitch 实测值。
- 通用扫描曾出现一次瞬时过温原始标志 `0x00000001`，极限边界不适合连续高频运行。

## 10. 维护要求

以下变化后必须重新验证并更新配置和本文档：舵机零位/限位、连杆或工具、安装偏移、IK/接受策略、升降范围、Top/Side 位姿、夹爪参数、速度/加速度/负载/供电，以及底盘、外壳或障碍物布局。
