# 升降模块

## 概述

升降机构由同步带传动、一路有刷电机（HRTIM1 Timer E + TIM5 编码器）与 bottom/middle/top 三个开关型位置传感器组成。LiftTask（10 ms）负责回零、行程闭环、参考边沿在线校准、故障检测与状态上报；协议字段见 [通信协议](../../spec/protocol.md#6-lift)，坐标与标定边沿见 [升降标定参考](../../spec/lift_calibration.md)。

## 1. 目标与范围

- 提供以行程 `z` 为统一的命令/反馈单位：`z` 为相对最低实测位置（`h=0.074 m`）的向上行程，平台高度 `h = 0.074 + z`，底盘坐标 `z_B = 0.222 + h = 0.296 + z`。
- 行程工作范围 `0.005～0.495 m`（上限为试测值，待验证机械最高位）。
- 首次上电/复位后必须经 middle 传感器完整进入/离开完成 HOME 才能接受 `MOVE_Z`；bottom/top 只用于搜索换向，不是独立硬件限位。
- 具备 10 s 控制超时、回零超时（约 10.625 s）、堵转故障与启动顺序门控（等待 ARM 首次 HOME 完成）。

## 2. 实现结构

| 文件/函数 | 职责 |
| --- | --- |
| `Application/Module/mdl_lift_config.h` | 行程/标定/控制参数：`LIFT_Z_MIN/MAX`、传动比 0.04 m/圈、1584 count/圈、方向符号、最大速度 0.08 m/s、到位 0.002 m、HOME 超时、8 个标定边沿值、容差 0.030 m/0.015 m |
| `Application/Module/mdl_lift.c/.h` | 升降状态机 `lift_t`（IDLE/HOMING/MOVING/REACHED/FAULT）、位置 PID（kp=7.0、ki=0、kd=0）、编码器行程换算、HOME 搜索与限位锁存、参考边沿处理 |
| `Application/Task/task_lift.c` | 队列处理、仲裁/超时/堵转故障、启动寻零门控、互锁中止、状态/结果上报、参考传感器管理 |
| `Application/Device/dev_lift_home_sensor.c`、`Driver/drv_lift_home_sensor.c` | 三路 GPIO 电平读取与 3 周期消抖，输出上升/下降边沿 |
| `Application/Device/dev_brush_motor.c` | 升降复用有刷电机设备层（PID、方向、占空比、堵转累计）；本模块提供总编码器计数读取/清零接口 |

任务上下文关键状态：`s_lift.state`（IDLE/HOMING/MOVING/REACHED/FAULT）、`home_state`（IDLE/CLEAR_MIDDLE/WAIT_FALLING/WAIT_RISING/DONE/FAULT）、`is_homed`、`current_z`、`target_z`、`startup_home_pending`。

## 3. 坐标与标定

- 坐标定义与 8 个标定边沿值（bottom 上下行、middle 上下行、top 上下行）完整列在 [升降标定参考](../../spec/lift_calibration.md)；源码常量在 `mdl_lift_config.h`，两者同步维护。
- 方向约定：电机正 RPM 与正编码器计数均对应向下运动，固件以 `LIFT_ENCODER_TO_Z_SIGN=-1`、`LIFT_V_TO_RPM_SIGN=-1` 换算行程向上为正；每圈行程 `0.04 m`，编码器 1584 count/圈（`LIFT_M_PER_COUNT`）。
- 传感器电平：未遮挡/清除=1、遮挡=0（`GPIO_PULLUP`）；每个传感器 3 个 10 ms 周期消抖后产生边沿。

## 4. 回零（HOME）与校准逻辑

**首次/无位置基准的 HOME**（`home_state` 状态机）：

1. `CLEAR_MIDDLE`：先驱动离开 middle（或等待当前遮挡状态清除）。
2. 下行搜索：bottom 下降沿仅作为换向点，转向向上；记录方向。
3. 上行依次等待 middle 的进入遮挡（falling）与离开遮挡（rising）边沿，得到遮挡宽度；与标定遮挡宽度差值需在 `LIFT_HOME_SENSOR_ZONE_WIDTH_TOLERANCE_M=0.015 m` 内，否则 HOME 失败。
4. 用对应方向/边沿的标定值设置 `current_z/target_z`（如上行 rising→0.333 m、falling→0.249 m；下行对应值），完成 HOME；`is_homed=1`。
5. 超时：`LIFT_HOME_TIMEOUT_MS = (0.45 m / 0.08 m/s)*1000 + 5000 ≈ 10625 ms`；超时进入 `HOME_TIMEOUT` 故障。

**已有可信位置的重新 HOME**：middle 边沿、bottom 新下降沿与 top 参考边沿需通过对应位置窗口校验（`LIFT_SENSOR_REF_MAX_ERROR_M=0.030 m`）；校验失败丢弃事件并继续搜索，不进入故障。bottom/top 启动时已遮挡需连续 3 周期确认并只产生一次事件；方向不匹配的换向事件被忽略。

**在线参考校准**（`lift_process_reference_event`）：运动中 middle、top 的经过边沿与标定值比较，窗口内（±0.030 m）更新编码器零点/行程换算，窗口外忽略；bottom 上行离开值虽保存为常量但当前不参与在线校准。

## 5. 运动控制与保护

- **位置外环 + 速度内环**：`lift_update()` 用位置 PID（kp=7.0、积分限 ±0.10）将 `target_z - current_z` 转换为目标速度（限幅 `±max_v=0.08 m/s`），再换算为电机 RPM；设备层速度 PID 控制占空比。到位判据 `|current_z-target_z| <= 0.002 m`，到位后上报 COMPLETED 并释放控制来源。
- **命令行为**：`MOVE_Z` 要求已 HOME、非故障、目标在 `[0.005,0.495]`；越界返回 `REJECTED/TARGET_OUT_OF_RANGE`（不进入故障）；同来源新 `MOVE_Z` 覆盖旧目标并给旧命令 `SUPERSEDED`；其他来源或 HOME/回零中返回 `BUSY`；未回零返回 `NOT_HOMED`；故障返回 `IN_FAULT`。
- **故障**：`HOME_SENSOR_NOT_INIT`、`HOME_TIMEOUT`、`MOTOR_BLOCKED`、`CONTROL_TIMEOUT`（10 s）、保留 `SENSOR_POSITION_MISMATCH`（当前不产生）。故障时电机停车、STOP 效果、上报对应 `fault_reason`；`CLEAR_FAULT` 停止电机、清堵转计数、释放控制来源并**清除回零标志**，恢复后需重新 HOME。
- **启动寻零门控**：`StartLiftTask` 启动时将 `startup_home_pending=1`；只有 `arm_task_platform_locked()==0`（ARM 已完成 HOME 且空闲无故障等）才进入传感器稳定确认（3 周期稳定且 500 ms 内）并调用 HOME；若被 ARM 锁定，等待并重置稳定计数；若寻零被 STOP 或互锁中断，不会自动重试，需单独 `lift home`。
- **互锁**：运动或回零过程中若 `arm_task_platform_locked()` 变为真，`task_lift_abort_motion()` 立即停车、取消启动寻零、释放控制来源并上报 ABORTED（若已进入故障则 FAILED）。
- **状态**：`STATUS` 包含 `is_homed/is_busy/has_fault/fault_reason/current_z/target_z`；`is_busy` 包含等待中的启动寻零。

## 6. 配置与验证状态

- 参数：`mdl_lift_config.h` 集中行程、传动、速度/到位、超时、传感器窗口与标定常量；`task_lift.c` 内 PID 与任务周期常量。
- 历史实机：升降标定边沿、试测范围 0.005–0.495 m 来自 [升降标定参考](../../spec/lift_calibration.md)（更新于 2026-10-26）；板端行为与回零/保护、启动门控、互锁在 2026-12-27 的固件提交中强化，详见 [Carry 联调说明](../../spec/arm_carry.md) 与 [通信协议](../../spec/protocol.md)。
- 未在本次交付验证：0.495 m 上限以上机械余量、长时间重复回零的漂移、堵转/超时/传感器异常分支的实机复测；本次未编译/烧录。
