# 机械臂与组合动作模块

## 概述

机械臂模块负责 SO-101 五自由度机械臂与夹爪的运动学、轨迹执行、STS 总线舵机管理、接触式自主夹取（`GRIP`）以及 0x0B～0x19 的整链组合动作。控制链分为三层：`so101_algorithm.c`（FK/IK 与雅可比）、`mdl_so101_arm.c`（硬件无关的机械臂模型、轨迹与使能/保持）和 `task_arm.c`（FreeRTOS 任务、反馈/故障确认、持物与组合动作状态机）。协议与动作路线见 [通信协议](../../spec/protocol.md) 与 [Carry 联调说明](../../spec/arm_carry.md)。

## 1. 机械臂对象与约束

- 五主动关节（J1 肩部水平、J2 肩部俯仰、J3 肘部、J4 腕部俯仰、J5 腕部滚转）与 1 个夹爪，STS 舵机 ID 1–6；零点 2048，角度换算 `position_per_rad = 651.8986206`；夹爪位置范围 1939–3279（`-0.167～1.888 rad`）。
- 关节角度限位与硬余量：J1 `[-1.787, 2.000]`、J2 `[-1.766, 1.674]`、J3 `[-1.644, 1.483]`、J4 `[-1.647, 1.635]`、J5 `[-2.637, 2.628]` rad；规划时保留硬余量 0.02 rad、优选余量 0.08 rad（`mdl_so101_arm_config.h`）。
- 机械臂基座 `arm_base` 与底盘坐标同向，安装偏移 `x=0.030406 m, y=0`，升降零位处 `z=0.222 m`（`reference/robot_geometry_config.json`）；TCP 目标以 `arm_base` 为坐标，单位 m，+X 前、+Y 左、+Z 上。
- 粗略工作空间护栏：X/Y ∈ [-0.55, 0.55]、Z ∈ [-0.55, 0.60]、半径 ≤0.55 m；通过护栏不代表 IK 可达，实际可达性由 IK 与关节限位决定。更详细的历史采样工作空间/推荐夹取窗口保存于 `reference/so101_workspace_config.json`，仅作参考，不构成验收区域。

## 2. 运动学与 IK（`so101_algorithm.c`）

- `so101_fk_compute`/`model_fk_compute`：根据 DH/串联变换与关节角计算末端位姿矩阵。
- 位姿 IK（`so101_pose_ik_at_yaw`、`so101_pose_validate_candidate`）：对给定 TCP 位置与工具 roll/pitch，在腕部构型与肘部正/负分支上生成候选关节解，用 3×3 雅可比迭代求解；按关节距当前解最近、避开限位余量优选候选（`so101_pose_select_best`），硬余量不足或位置误差超过容差（`SO101_ARM_REACH_IK_TOLERANCE_M=0.0005 m`）则拒绝。
- `MOVE_XYZ`/`MOVE_POSE` 为精确模式：目标不被自动缩放或沿径向修正；不可达直接返回 `IK_UNREACHABLE`，机械臂保持原目标（`task_arm_accept_latest_target`）。

## 3. 轨迹执行（`mdl_so101_arm.c`）

- 轨迹状态机 `motion.state`：IDLE / RUNNING / SETTLING / COMPLETED / FAILED；模式 `mode`：joint PTP、linear（笛卡尔直线）、J1。统一按五次多项式时间比例 `s(τ)=10τ³-15τ⁴+6τ⁵` 生成关节命令流，逐周期下发位置目标。
- **参数**：关节速度/加速度 1.8 rad/s、5.76 rad/s²；笛卡尔线速度/加速度 0.06 m/s、0.216 m/s²；`speed_scale` 1.0～0.1（速度按 scale、加速度按 scale² 缩放）；最短轨迹 0.25 s、最长 30 s（超限拒绝）。当前 `SO101_ARM_MOTION_FINAL_ERROR_ONLY=1`：结束后只按新鲜反馈的各关节最终误差 ≤0.05 rad 判到位，不要求额外速度阈值或稳定时间；仍保留反馈超时与总时长限制。
- **显式笛卡尔路径**：`so101_arm_set_linear_pose` 先在当前位置与目标之间按 `PREFLIGHT_STEP_M=0.002 m` 与角度 `0.010 rad`、样本数 32–1024 逐步 IK 预检（沿同一构型分支，不允许中途换构型），并估算关节一阶/二阶导数决定运动时长（含 `LINEAR_JOINT_MARGIN=1.20`）；任一样本不可达或采样过粗无法细分则整段拒绝，不产生部分运动。J1 轨迹同理预检并固定其余关节目标。
- **兼容 `MOVE_POSE`**：仅当上次位姿目标已到达、水平位移 20–100 mm、且竖直分量 ≤水平位移 0.5 倍时选择短水平笛卡尔路径，否则走同步关节插值；新动作链应使用显式 `MOVE_LINEAR`/`MOVE_JOINTS`。
- **执行超时**：`so101_arm_motion_timeout_ms()` 按计划时长加 1000 ms 余量；任务层控制来源超时预算随慢轨迹延长，普通命令仍为 10 s。
- **轨迹级故障**：路径跟踪误差/最终误差、反馈过期、IK 失败等映射到 `ARM_REJECT_PATH_TRACKING/GOAL_TOLERANCE/FEEDBACK_STALE/MOTION_LIMIT` 等结果原因。

## 4. STS 舵机总线与保护

- 硬件：USART1 PC4/PC5，1 Mbps，`dev_sts_servo` 实现 STS 协议（`0xFF 0xFF ID LEN INST PARAM CHECKSUM`），支持同步读/写、命令队列（5）与响应队列（12）、单次超时 20 ms、总线超时 50 ms。
- 每舵机反馈：位置、速度（方向位屏蔽）、负载（幅值屏蔽）、电压（0.1 V）、温度（℃）、电流（原始值）、故障标志位；`task_arm_servo_telemetry` 以 2 Hz 上报 0x84 SERVO 帧（含反馈年龄与累计断流次数）。
- 保护策略：单舵机硬件保护在配置中关闭（`protection_enabled=0`，max_load/max_current 未启用、位置误差阈值 4095），由任务层统一按反馈确认故障：温度上限 60 ℃（持续超限 5 s 确认）、电压范围 6.0–14.0 V（连续 2 s 确认）、总线超时/连续丢包 2 s 确认、状态错误 1 s 确认，超过 20 次连续超时按致命总线故障处理。任一致命故障使 ArmTask 进入 FAULT、停扭矩并上报 `fault_flags`。
- 反馈新鲜度：单关节反馈年龄 >250 ms 或连续 5 次总线超时即判反馈不可用；`feedback_valid_mask`（MOTION 帧 bit0..4）用于判断是否允许下发新轨迹。

## 5. 自主夹取（GRIP）与持物状态

状态机 `ARM_GRIP_IDLE → CLOSING → HOLDING → SUCCESS/EMPTY/TIMEOUT/FEEDBACK_ERROR`（`task_arm.c`）：

1. **闭合**：先置低速/低加速度与 250 扭矩上限，目标角 `-0.06 rad`；记录闭合前电流/负载基线。
2. **接触检测**（开始 150 ms 消隐后）：同时满足电流增量 ≥80 或负载增量 ≥120、夹爪位置相对运动参考停滞（≤0.01 rad 持续 200 ms）、速度幅值 ≤20 才确认接触。
3. **保持**：接触确认时锁定当前反馈角度为目标，不继续向内加压、不回退；扭矩上限每 50 ms 增加 50 直至 1000，并确认位置稳定 300 ms 后报 `COMPLETED`（`holding=CONFIRMED`）。
4. **失败**：到达闭合边界仍无接触（`GRIP_EMPTY`，0.02 rad 容差内，实测空夹约 -0.0506 rad）、5 s 超时（`GRIP_TIMEOUT`）、反馈超时（`GRIP_FEEDBACK`）→ `FAILED`；夹取失败不使机械臂进入硬件故障，也不自动张爪或重试。
5. 保持阶段不以电流/负载持续作为成功条件（位置锁定后电流/负载可能下降）；物品滑出无法由夹爪反馈识别。

持物 `holding` 与姿态 `posture` 的取值和边界见 [系统说明](../system.md#5-持物与姿态语义)；`GRIPPER` 仅位置控制，不确认夹持，在主机空夹状态下不改变 `EMPTY`，其余情况转 UNKNOWN。

## 6. 组合动作（`task_arm_demo_*`）

- **活动与冻结表**：`mdl_arm_carry_config.h`（`export_demo_profile.py --carry` 生成）为当前活动动作表，路线以 `common.carry` 起止；`mdl_arm_demo_config.h` 为冻结旧表。活动表包含 15 条命令 0x0B～0x19（含 `CARRY`）并给出正抓/正放窗口 `s_front_pick_min/max = [0.425,-0.015,0.035]～[0.435,0.015,0.045]`。
- **动作原语**：`MOVE_POSE`/`MOVE_LINEAR`/`MOVE_J1` 目标可相对请求 TCP 平移（`relative_to_target=1`）；`GRIPPER` 目标角；`GRIP` 触发自主夹取；`0xFF` 步为固定等待（如释放后 300 ms）；`common.carry` 为准备/持物运输姿态。
- **受理条件**（`task_arm_demo_start`）：机械臂非故障/非失能、无活动目标、`status=OK`、控制来源可受理；HOLD 类要求 `holding=EMPTY`，仅放置/Carry 类按路线 `requires_holding` 要求 `CONFIRMED`；`CARRY` 另有专门检查；正抓/正放命令请求 TCP 必须在窗口内；升降须已回零、空闲、无故障、`expected_lift_z` 在行程内且与 `current_z` 误差 ≤0.002 m；底盘必须 IDLE、无堵转且状态龄 ≤100 ms；五关节与夹爪反馈新鲜；起点须在 Carry 或 HOME 停稳位姿。
- **整链预检**：在静态模型副本上逐段规划整条路线（禁止硬件回调），任一段不可达则零动作 `REJECTED`（`IK_UNREACHABLE`/`MOTION_LIMIT`/`PARAM`/`PRECONDITION`）。
- **执行**：受理后置平台锁定，返回 `ACCEPTED`；每个 10 ms 周期推进当前步骤（等待轨迹到位、`GRIP` 事件、`GRIPPER` 角度到位、等待步时间），持续检查 `expected_lift_z` 与底盘/升降新鲜状态；步骤完成/失败通过 DEMO 事件位与进度上报；最终一步需回到 Carry 才完成并返回 `COMPLETED`。
- **失败/中断**：平台条件失效、超时、GRIP 失败、反馈丢失 → `FAILED`（带 `reject_reason`）；任一来源 `STOP` 或 `DISABLE_TORQUE` → `ABORTED`；`HOME` 在组合动作中返回 BUSY；同来源同命令同 SEQ 重发只重发当前 DEMO 快照，不重新执行。
- **步数与窗口**：当前活动表各命令步数见 [通信协议](../../spec/protocol.md#当前活动动作表与步数)；历史 2026-10-29/30 验证记录对应冻结旧表步数，不应据此校验活动表。

## 7. 复位、HOME 与使能

- 复位来源判据与 `HOME_REQUIRED` 行为见 [系统说明](../system.md#4-复位home-与安全互锁)；ArmTask 状态机 `INIT → ENABLE_TORQUE → HOME/IDLE → EXECUTE/WAIT_TARGET/REACHED` 及 `FAULT/TORQUE_DISABLED`。
- 使能流程：读取六路反馈→提交当前位置保持目标（所有目标标记 dirty）→等待写入队列排空并收到新一轮反馈确认目标与反馈误差 ≤容差→使能扭矩并检查使能回读。任一阶段超时/故障进入 FAULT。
- HOME 目标：J1–J5 = `0.0, -1.0, 1.0, 1.4, 1.5` rad，夹爪 `0.0` rad；HOLD 位姿为 Carry；`CLEAR_FAULT` 仅恢复使能并保持当前位置，不自动回零；`DISABLE_TORQUE` 关扭矩并置 `home_required`、`holding=UNKNOWN`。

## 8. 关键文件与验证状态

| 文件 | 职责 |
| --- | --- |
| `Application/Module/SO101ARM/so101_algorithm.c/.h` | FK、雅可比、位姿 IK、工作空间护栏、候选选择 |
| `Application/Module/SO101ARM/mdl_so101_arm.c/.h` | 机械臂模型、使能与保持、五次多项式轨迹、三次/直线/J1 预检、到位/超时判定 |
| `Application/Module/SO101ARM/mdl_so101_arm_config.h` | 关节限位、舵机零点/ID、速度/加速度、容差、GRIP 阈值、保护确认时间 |
| `Application/Task/task_arm.c/.h` | 任务状态机、反馈/故障确认、GRIP、组合动作、持物/姿态、状态与结果编码 |
| `Application/Module/mdl_arm_carry_config.h`、`mdl_arm_demo_config.h` | 活动/冻结动作表（由 `Tools/arm_debug/export_demo_profile.py` 生成） |
| `Application/Device/dev_sts_servo.c/.h`、`dev_sts_servo_config.h` | STS 协议队列、舵机读写与反馈解码 |

- 已离线验证：`Tools/arm_debug` 105 项测试覆盖命令编码/解析、路线、GRIP 与互锁、DEMO 终态与模拟 MCU 行为；`export_demo_profile.py --check` 与 `check_protocol_sync.py` 通过。
- 历史实机/调试记录：正抓/正放、顶抓/顶放、平台取物的部分动作与点位标定记录见 [外部放置三组](../../spec/external_place_demo.md#验证状态) 与 [Carry 联调说明](../../spec/arm_carry.md)；验证条件和结论按原文范围成立，不代表所有载荷/点位/异常分支通过。
- 未在本次交付验证：重新编译/烧录、IK/轨迹在整机极限姿态的精度与保护触发、GRIP 对不同药盒的接触阈值、长时运行温升。夹爪与保护参数需按当前实物复核后再用于正式比赛。
