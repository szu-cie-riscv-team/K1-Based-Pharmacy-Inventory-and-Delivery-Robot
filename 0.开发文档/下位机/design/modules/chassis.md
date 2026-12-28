# 底盘模块

## 概述

底盘为 X 型四轮全向布局，由 ChassisTask（10 ms）完成运动学逆解、轮速闭环、编码器正解/里程计与状态上报。上位机通过 `CHASSIS MOV/STOP/ODOM` 命令控制底盘或清零里程计；协议字段见 [通信协议](../../spec/protocol.md#4-chassis)。

## 1. 目标与范围

- 支持车体坐标系（LCS）与世界坐标系（WCS）速度指令：线速度绝对值 `v`、方向 `direction`、角速度 `omega`。
- 4 路有刷电机（LF/RF/RB/LB）经 MP6612 驱动，HRTIM1 四路 PWM + GPIO 方向/nSLEEP + TIM1–4 AB 编码器（`Application/Driver/drv_brush_motor.c`）。
- 保持安全：指令失效 500 ms 自动停车；电机堵转标志；机械臂平台锁定（HOME 未完成/组合动作/故障）时强制停车。
- 不负责业务导航轨迹；`ODOM` 仅重置 MCU 内部位置与朝向。

## 2. 实现结构

| 文件/函数 | 职责 |
| --- | --- |
| `Application/Module/mdl_chassis_config.h` | 几何与限制：轮半径 0.029 m、中心到轮 0.268 m、最大线速度 1.4 m/s、最大角速度 3.7 rad/s、最大轮速 330 rpm、死区 |
| `mdl_chassis.c`：`chassis_set_movement` | 方向归一化到 `[0,2π)`；V/omega 限幅与死区截断 |
| `mdl_chassis.c`：`chassis_IK` | 由目标 V/方向/omega 求四轮轮速；超限时等比缩放，防止饱和畸变 |
| `mdl_chassis.c`：`chassis_FK_and_odometry` | 四轮实际 RPM → 轮线速度 → LCS 速度；中点法积分世界坐标位姿与方向 |
| `mdl_chassis.c`：`chassis_update` | 每 10 ms 执行 FK/里程计、IK、下发 RPM 给各电机设备并更新 PID |
| `Application/Task/task_chassis.c` | 消息处理、仲裁/看门狗、运行快照、状态上报；四路电机配置（PID kp=0.5、ki=0.1、kd=0、输出 ±100，block_max_cnt=50，编码器 1320 count/圈） |
| `Application/Device/dev_brush_motor.c`、`Driver/drv_brush_motor.c` | 电机设备层：RPM 低通、PID、方向/占空比、堵转计数；驱动层：HRTIM PWM、DIR/nSLEEP、编码器读取清零 |

## 3. 运动学

设车体坐标系线速度 `ux`（前）、`uy`（左），角速度 `omega`（逆时针为正），轮半径 `r`，中心到轮距 `R=0.268 m`：

**逆解（`chassis_IK`）**

```text
w_LF = (-ux + uy)/√2 + R·omega
w_RF = ( ux + uy)/√2 + R·omega
w_RB = ( ux - uy)/√2 + R·omega
w_LB = (-ux - uy)/√2 + R·omega
```

- WCS 指令先用当前朝向 `θ` 旋转到 LCS：`ux = cosθ·vx + sinθ·vy`，`uy = -sinθ·vx + cosθ·vy`。
- 若任一 `|w_i|` 超过最大轮速对应线速度（330 rpm），四轮统一等比缩放。
- 轮线速度（m/s）与 RPM 换算：`rpm = mps·60/(2π·r)`，`mps = rpm·2π·r/60`。

**正解与里程计（`chassis_FK_and_odometry`）**

```text
ux = (-v_LF + v_RF + v_RB - v_LB)/(2√2)
uy = ( v_LF + v_RF - v_RB - v_LB)/(2√2)
omega = (v_LF + v_RF + v_RB + v_LB)/(4R)
```

- 低于 0.001 m/s 的轮速视为 0。
- 采用中点法：`θ_mid = θ + omega·dt/2`，WCS 速度按 `θ_mid` 旋转，再积分 `X、Y、θ`；`θ` 归一化到 `[0,2π)`。`dt=0.01 s` 与任务周期一致。
- 里程计在 MCU 内部连续积分，`ODOM` 命令可无条件重置为给定 `direction/x/y`，不改变控制来源与运动超时。

## 4. 状态、看门狗与互锁

- **控制来源**：`MOV` 仅在当前无来源或同来源时接受，接受/刷新时更新控制时间；不同来源命令被忽略；`STOP` 立即停车并释放来源。
- **500 ms 看门狗**（`CHASSIS_CONTROL_TIMEOUT_MS`）：当前来源超时后任务调用停车并释放所有权，置 TIMEOUT 标志，状态上报 `CTRL_CHS_STATE_TIMEOUT`；超时标志在下一次 50 ms 状态上报后清除。
- **平台互锁**：`arm_task_platform_locked()` 为真时，`MOV` 被忽略；已拥有来源时任务主动停车并释放。锁定条件见 [系统说明](../system.md#4-复位home-与安全互锁)。
- **状态优先级**（`task_chassis_get_state`）：存在任一电机堵转 → `FAULT`；否则超时标志 → `TIMEOUT`；否则 `current_V > 0` 或 `current_omega != 0` → `MOVING`；否则 `IDLE`。`state` 基于实测速度而非目标值。
- **堵转**：设备层比较目标/实际 RPM 与占空比阈值累计 `block_max_cnt`（底盘 50），堵转后通过 `motor_block_flags` 位图上报（bit0 LF、bit1 RF、bit2 RB、bit3 LB）；堵转恢复需要命令停车/清除条件（由设备层自动清零计数规则决定）。
- **状态字段**：`STATUS` 包含 `tick_ms`、`state`、`move_cs`、`motor_block_flags`、`WCS_vx/vy`、`omega`、`WCS_x/y/direction`；`current_V` 由 `hypot(ux,uy)` 计算，`current_WCS_Vx/Vy` 用于上报。

## 5. 边界与验证状态

- 几何/限速常量为设计值；`CHASSIS_R=0.268 m`、`WHEEL_RADIUS=0.029 m` 与 `mdl_chassis_config.h` 一致，实际底盘打滑/轮径误差未在交付内重新标定。
- 本文公式与常量来自 `mdl_chassis.c/.h`；里程计与 odom/TF 的上位机侧处理见 `0.开发文档/上位机/spec/communication.md` 与 `design/modules/communication.md`。
- 离线验证：`Tools/arm_debug` 不直接覆盖底盘运动学；`check_protocol_sync.py` 覆盖帧布局与载荷长度。底盘 PID、堵转阈值与 500 ms 看门狗的实际效果需在整机条件复核；本次交付未实车测试。
