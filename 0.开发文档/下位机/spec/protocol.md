# 上下位机通信协议

本文档定义机器人外部控制通信协议。当前定义 `CHASSIS`、`ARM`、`LIFT` 和 `POWER`。POWER 仅上报电池电压状态。

> **实现与文档状态**：本协议以固件头文件 `Application/Module/mdl_control_protocol.h` 与 `Application/Task/` 实现为准；`2026-10-24`、`2026-10-29`、`2026-10-30` 等带日期章节保留当时的扩展与验证记录。当前固件活动动作表为 `Application/Module/mdl_arm_carry_config.h`（由 `Tools/arm_debug/export_demo_profile.py --carry` 生成），冻结旧表 `mdl_arm_demo_config.h` 仅保留兼容。活动表的 DEMO 步数与部分参数见文末“当前活动动作表与步数”。上位机 ROS 适配见 `robo_k1` 的 `2.上位机/源码文件/ros2_ws/src/k1muse_communication` 与 `0.开发文档/上位机/spec/communication.md`。

## 1. 基本约定

- 协议类型：二进制帧
- 数据字节序：little-endian
- 浮点数：IEEE754 float32，4 bytes
- payload 结构体：1 byte packed，对齐后长度必须与 `LEN` 一致
- payload 最大长度：`64` bytes
- 校验：CRC-8/ATM

CRC-8/ATM 参数：

| 参数 | 值 |
| --- | --- |
| poly | `0x07` |
| init | `0x00` |
| xorout | `0x00` |
| refin | `false` |
| refout | `false` |

## 2. 帧格式

```text
SOF1 SOF2 SRC TARGET CMD SEQ LEN PAYLOAD CRC8
```

| 字段 | 长度 | 值/说明 |
| --- | ---: | --- |
| `SOF1` | 1 | `0xA5` |
| `SOF2` | 1 | `0x5A` |
| `SRC` | 1 | 命令来源 |
| `TARGET` | 1 | 目标模块 |
| `CMD` | 1 | 模块命令 |
| `SEQ` | 1 | 帧序号，发送端递增 |
| `LEN` | 1 | payload 长度，`0..64` |
| `PAYLOAD` | `LEN` | 命令载荷 |
| `CRC8` | 1 | CRC8 校验 |

CRC8 计算范围：

```text
SRC TARGET CMD SEQ LEN PAYLOAD
```

不包含 `SOF1`、`SOF2`、`CRC8`。

## 3. 通用枚举

### 3.1 SRC

```c
typedef enum {
    CTRL_SRC_NONE = 0x00,
    CTRL_SRC_BT = 0x01,
    CTRL_SRC_HOST = 0x02,
    CTRL_SRC_MCU = 0x10,
} control_source_e;
```

### 3.2 TARGET

```c
typedef enum {
    CTRL_TARGET_CHASSIS = 0x01,
    CTRL_TARGET_ARM = 0x02,
    CTRL_TARGET_LIFT = 0x03,
    CTRL_TARGET_POWER = 0x04,
} ctrl_target_e;
```

### 3.3 通用命令结果

```c
typedef enum {
    CTRL_RESULT_NONE = 0x00,
    CTRL_RESULT_ACCEPTED = 0x01,
    CTRL_RESULT_REJECTED = 0x02,
    CTRL_RESULT_COMPLETED = 0x03,
    CTRL_RESULT_ABORTED = 0x04,
    CTRL_RESULT_FAILED = 0x05,
    CTRL_RESULT_SUPERSEDED = 0x06,
} ctrl_result_e;
```

该枚举用于当前使用公共结果格式的模块；LIFT 的 `RESULT.result` 按此枚举编码。ARM 的结果枚举与这些数值保持一致，但使用 `arm_result_t` 类型名。

### 3.4 MCU 上报调度

底盘、机械臂、升降和电源任务的执行周期均保持为 `10 ms`，状态采样和控制计算周期不因 telemetry 调度而改变。周期 `STATUS` 的提交周期为 `50 ms`，相位安排如下：

| 模块 | 任务周期 | `STATUS` 周期 | 首次提交相位 |
| --- | ---: | ---: | ---: |
| CHASSIS | `10 ms` | `50 ms` | `0 ms` |
| ARM | `10 ms` | `50 ms` | `20 ms` |
| LIFT | `10 ms` | `50 ms` | `40 ms` |
| POWER | `10 ms` | `50 ms` | `10 ms` |

首次提交相位相对各模块任务启动时刻计算，用于避免四个模块在同一任务周期集中提交状态帧。上位机不应依赖严格的帧间隔或固定到达顺序。CHASSIS、ARM 和 POWER 的 `STATUS` payload 包含 `tick_ms`，上位机应使用该字段判断状态采样时间；当前 LIFT `STATUS` payload 不包含时间戳，上位机只能使用接收时刻估计其采样时间。

MCU 将上报分为两类进行调度：

| 类型 | 触发方式 | 缓存方式 | 调度规则 |
| --- | --- | --- | --- |
| `RESULT` | 命令处理事件触发 | 独立 FIFO 队列 | 优先于 `STATUS` 发送，保持入队顺序，不参与 `STATUS` 轮询和覆盖 |
| `STATUS` | 周期触发 | 每个模块一个最新值槽位 | 无 `RESULT` 待发送时按模块轮询；同模块尚未发送的旧状态可被新状态覆盖 |

`RESULT` 入队最多等待 `5 ms`；若队列持续满载，提交函数返回失败。`STATUS` 的最新值策略可能跳过中间状态快照，但不会影响模块任务的控制周期。上位机应将 `RESULT` 用作命令结果依据，将 `STATUS` 用作当前状态快照，不应通过统计 `STATUS` 帧数判断命令是否完成。

周期 `STATUS` 和命令 `RESULT` 仍通过同一 telemetry 发送任务广播到蓝牙串口和上位机串口。串口发送忙时，telemetry 任务等待目标串口可接受当前帧，不因正常的 UART busy 直接丢弃该帧。广播帧的两路串口共享同一帧内容和 `SEQ`。若目标串口长期无法恢复可发送状态，后续 telemetry 上报会被阻塞。

UART 接收 DMA 启动或回调重启失败、HAL 接收状态回到 `READY` 时，驱动在下一次任务侧 `available()` 轮询中重试；正常接收中的 DMA 不会被轮询重启。接收错误回调仅在 HAL 发送状态已为 `READY` 时释放发送忙标志，避免覆盖仍在 DMA 发送的缓冲区。该恢复逻辑由 STM32 固件执行，更新 PC 脚本不会改变板端驱动。

## 4. CHASSIS

### 4.1 CMD

```c
typedef enum {
    CTRL_CHS_CMD_STOP = 0x00,
    CTRL_CHS_CMD_MOV = 0x01,
    CTRL_CHS_CMD_ODOM = 0x02,
    CTRL_CHS_RPT_STATUS = 0x80,
} ctrl_chassis_cmd_e;
```

### 4.2 坐标系

```c
typedef enum {
    CTRL_CHS_MOVE_LCS = 0x00,
    CTRL_CHS_MOVE_WCS = 0x01,
} ctrl_chassis_move_cs_e;
```

### 4.3 STOP

| 字段 | 值 |
| --- | --- |
| `TARGET` | `CTRL_TARGET_CHASSIS` |
| `CMD` | `CTRL_CHS_CMD_STOP` |
| `LEN` | `0` |
| `PAYLOAD` | 无 |

语义：停止底盘。

### 4.4 MOV

| 字段 | 值 |
| --- | --- |
| `TARGET` | `CTRL_TARGET_CHASSIS` |
| `CMD` | `CTRL_CHS_CMD_MOV` |
| `LEN` | `13` |

payload：

```c
#pragma pack(push, 1)
typedef struct {
    uint8_t move_cs;
    float direction;
    float v;
    float omega;
} ctrl_chassis_mov_payload_t;
#pragma pack(pop)
```

| 字段 | 单位 | 说明 |
| --- | --- | --- |
| `move_cs` | - | `CTRL_CHS_MOVE_LCS` 或 `CTRL_CHS_MOVE_WCS` |
| `direction` | rad | 运动方向 |
| `v` | m/s | 线速度绝对值 |
| `omega` | rad/s | 角速度，逆时针为正 |

### 4.5 ODOM

| 字段 | 值 |
| --- | --- |
| `TARGET` | `CTRL_TARGET_CHASSIS` |
| `CMD` | `CTRL_CHS_CMD_ODOM` |
| `LEN` | `12` |

payload：

```c
#pragma pack(push, 1)
typedef struct {
    float direction;
    float x;
    float y;
} ctrl_chassis_odom_payload_t;
#pragma pack(pop)
```

| 字段 | 单位 | 说明 |
| --- | --- | --- |
| `direction` | rad | 世界坐标系方向 |
| `x` | m | 世界坐标系 X |
| `y` | m | 世界坐标系 Y |

### 4.6 STATUS

`STATUS` 为 MCU 主动上报帧。底盘任务保持每 `10 ms` 执行一次，按 `50 ms` 周期、`0 ms` 首次提交相位生成状态上报。该帧只表示底盘当前状态，不作为控制命令。

| 字段 | 值 |
| --- | --- |
| `SRC` | `CTRL_SRC_MCU` |
| `TARGET` | `CTRL_TARGET_CHASSIS` |
| `CMD` | `CTRL_CHS_RPT_STATUS` |
| `LEN` | `32` |

payload：

```c
typedef enum {
    CTRL_CHS_STATE_IDLE = 0x00,
    CTRL_CHS_STATE_MOVING = 0x01,
    CTRL_CHS_STATE_TIMEOUT = 0x02,
    CTRL_CHS_STATE_FAULT = 0x03,
} ctrl_chassis_state_e;

#pragma pack(push, 1)
typedef struct {
    uint32_t tick_ms;

    uint8_t state;
    uint8_t move_cs;
    uint8_t motor_block_flags; /* bit0 LF, bit1 RF, bit2 RB, bit3 LB */
    uint8_t reserved[1];

    float WCS_vx;
    float WCS_vy;
    float omega;

    float WCS_x;
    float WCS_y;
    float WCS_direction;
} ctrl_chassis_status_payload_t;
#pragma pack(pop)
```

| 字段 | 单位 | 说明 |
| --- | --- | --- |
| `tick_ms` | ms | MCU 当前 tick |
| `state` | - | 底盘状态，取 `ctrl_chassis_state_e` |
| `move_cs` | - | 当前运动坐标系，取 `CTRL_CHS_MOVE_LCS` 或 `CTRL_CHS_MOVE_WCS` |
| `motor_block_flags` | - | 电机堵转位图，`bit0=LF`，`bit1=RF`，`bit2=RB`，`bit3=LB` |
| `reserved[1]` | - | 保留，发送端填 `0` |
| `WCS_vx` | m/s | 世界坐标系 X 方向速度 |
| `WCS_vy` | m/s | 世界坐标系 Y 方向速度 |
| `omega` | rad/s | 当前角速度，逆时针为正 |
| `WCS_x` | m | 世界坐标系 X |
| `WCS_y` | m | 世界坐标系 Y |
| `WCS_direction` | rad | 世界坐标系方向 |

`STATUS` 完整帧长度为 `40` bytes：`2` bytes 帧头 + `5` bytes 头字段 + `32` bytes payload + `1` byte CRC8。

## 5. CHASSIS 控制规则

- `STOP`：任何来源允许，立即停止底盘，并释放当前控制来源
- `MOV`：`BT` 和 `HOST` 均允许
- `MOV`：无当前控制来源时，发送方成为当前控制来源
- `MOV`：当前控制来源未超时前，只接受同来源 `MOV`
- `MOV`：每次接受后刷新控制时间
- `ODOM`：`BT` 和 `HOST` 均允许
- `ODOM`：不改变当前控制来源，不刷新运动超时
- 运动超时：500 ms 内未收到当前控制来源的新 `MOV`，底盘自动 `STOP`，并释放当前控制来源
- `STATUS`：MCU 主动上报到所有外部控制来源对应的物理串口；当前实现同时从蓝牙串口和上位机串口回传
- `STATUS`：状态上报不依赖最近一次有效控制来源；控制来源仲裁只影响命令接收，不影响 telemetry 广播

## 6. LIFT

### 6.1 CMD

```c
typedef enum {
    CTRL_LIFT_CMD_STOP = 0x00,
    CTRL_LIFT_CMD_HOME = 0x01,
    CTRL_LIFT_CMD_MOVE_Z = 0x02,
    CTRL_LIFT_CMD_CLEAR_FAULT = 0x03,
    CTRL_LIFT_RPT_STATUS = 0x80,
    CTRL_LIFT_RPT_RESULT = 0x81,
} ctrl_lift_cmd_e;
```

### 6.2 升降故障与拒绝原因

```c
typedef enum {
    CTRL_LIFT_FAULT_NONE = 0x00,
    CTRL_LIFT_FAULT_HOME_SENSOR_NOT_INIT = 0x01,
    CTRL_LIFT_FAULT_HOME_TIMEOUT = 0x02,
    CTRL_LIFT_FAULT_MOTOR_BLOCKED = 0x03,
    CTRL_LIFT_FAULT_CONTROL_TIMEOUT = 0x04,
    CTRL_LIFT_FAULT_SENSOR_POSITION_MISMATCH = 0x05,
} ctrl_lift_fault_reason_e;

typedef enum {
    CTRL_LIFT_REJECT_NONE = 0x00,
    CTRL_LIFT_REJECT_NOT_HOMED = 0x01,
    CTRL_LIFT_REJECT_BUSY = 0x02,
    CTRL_LIFT_REJECT_TARGET_OUT_OF_RANGE = 0x03,
    CTRL_LIFT_REJECT_IN_FAULT = 0x04,
    CTRL_LIFT_REJECT_UNKNOWN_CMD = 0x05,
} ctrl_lift_reject_reason_e;
```

`CTRL_LIFT_FAULT_SENSOR_POSITION_MISMATCH` 保留编号，当前正常运行不产生该故障；在线参考校准忽略窗口外事件。

升降内部状态机和回零子状态不属于通信协议，不对上位机暴露。升降命令结果使用公共的 `ctrl_result_e`。`STATUS` 只描述升降当前状态；`RESULT` 只描述某条命令的处理结果。上位机调度时推荐用 `RESULT.request_seq` 关联命令，用 `STATUS.is_busy/has_fault/current_z` 判断当前执行器状态。

### 6.3 STOP

| 字段 | 值 |
| --- | --- |
| `TARGET` | `CTRL_TARGET_LIFT` |
| `CMD` | `CTRL_LIFT_CMD_STOP` |
| `LEN` | `0` |
| `PAYLOAD` | 无 |

语义：停止升降当前运动，并释放当前控制来源。

### 6.4 HOME

| 字段 | 值 |
| --- | --- |
| `TARGET` | `CTRL_TARGET_LIFT` |
| `CMD` | `CTRL_LIFT_CMD_HOME` |
| `LEN` | `0` |
| `PAYLOAD` | 无 |

语义：启动升降回零流程。middle 用于建立位置，bottom/top 只用于搜索换向。首次上电位置不可信，必须经过 middle 的进入、离开两次边沿，并确认编码器测得的遮挡宽度符合标定值。已有可信位置时重新 HOME，middle 边沿和 bottom/top 新下降沿需通过对应位置窗口校验。

bottom/top 只接受运动方向匹配的换向事件。HOME 启动时已遮挡的端部需连续确认 3 个任务周期，只产生一次事件；有可信位置时，bottom 允许位于其进入点以下、top 允许位于其进入点以上，边界保留 `LIFT_SENSOR_REF_MAX_ERROR_M` 容差。校验失败则忽略事件，继续搜索。

成功后，`current_z` 和 `target_z` 均置为对应方向及边沿的 middle 标定行程。标定值和坐标定义统一见 [升降标定参考](lift_calibration.md)，固件 `LIFT_HOME_*` 常量引用对应的 `LIFT_MIDDLE_*` 常量。

### 6.5 MOVE_Z

| 字段 | 值 |
| --- | --- |
| `TARGET` | `CTRL_TARGET_LIFT` |
| `CMD` | `CTRL_LIFT_CMD_MOVE_Z` |
| `LEN` | `4` |

payload：
```c
#pragma pack(push, 1)
typedef struct {
    float z;
} ctrl_lift_z_payload_t;
#pragma pack(pop)
```

| 字段 | 单位 | 说明 |
| --- | --- | --- |
| `z` | m | 相对最低零点的目标行程；零点距固定参考面 0.074 m |

语义：控制升降运动到目标行程。要求已经完成回零，目标值处于 `LIFT_Z_MIN_M` 到 `LIFT_Z_MAX_M` 范围内，当前为 `[0.005 m, 0.495 m]`，上限为待验证的试测值。平台距固定参考面的高度为 `h = 0.074 m + z`。超出范围时上报 `CTRL_RESULT_REJECTED`，`reject_reason` 为 `CTRL_LIFT_REJECT_TARGET_OUT_OF_RANGE`，不进入故障状态。

### 6.6 CLEAR_FAULT

| 字段 | 值 |
| --- | --- |
| `TARGET` | `CTRL_TARGET_LIFT` |
| `CMD` | `CTRL_LIFT_CMD_CLEAR_FAULT` |
| `LEN` | `0` |
| `PAYLOAD` | 无 |

语义：清除升降故障状态，停止电机，清除堵转计数，将升降任务恢复到空闲状态，并释放当前控制来源。当前实现会清除已回零标志，恢复后需要重新执行 `HOME`。

### 6.7 STATUS

`STATUS` 为 MCU 主动上报帧。升降任务保持每 `10 ms` 执行一次，按 `50 ms` 周期、`40 ms` 首次提交相位生成状态上报。该帧只表示升降当前状态，不作为控制命令。

| 字段 | 值 |
| --- | --- |
| `SRC` | `CTRL_SRC_MCU` |
| `TARGET` | `CTRL_TARGET_LIFT` |
| `CMD` | `CTRL_LIFT_RPT_STATUS` |
| `LEN` | `12` |

payload：

```c
#pragma pack(push, 1)
typedef struct {
    uint8_t is_homed;
    uint8_t is_busy;
    uint8_t has_fault;
    uint8_t fault_reason;
    float current_z;
    float target_z;
} ctrl_lift_status_payload_t;
#pragma pack(pop)
```

| 字段 | 单位 | 说明 |
| --- | --- | --- |
| `is_homed` | - | 是否已经完成回零，`0` 为否，非 `0` 为是 |
| `is_busy` | - | 是否正在执行回零或移动，`0` 为否，非 `0` 为是 |
| `has_fault` | - | 是否处于故障状态，`0` 为否，非 `0` 为是 |
| `fault_reason` | - | 升降故障原因，取 `ctrl_lift_fault_reason_e` |
| `current_z` | m | 相对最低零点的当前行程 z |
| `target_z` | m | 相对最低零点的目标行程 z |

`STATUS` 完整帧长度为 `20` bytes：`2` bytes 帧头 + `5` bytes 头字段 + `12` bytes payload + `1` byte CRC8。

### 6.8 RESULT

`RESULT` 为 MCU 对升降命令的结果上报帧。该帧用于回答某条命令是否被接受、拒绝、完成、中止或失败。`RESULT` 中的 `request_seq` 等于对应命令帧的 `SEQ`。

若升降正在移动，且同一控制来源下发新的合法 `MOVE_Z`，旧的 `MOVE_Z` 命令会先上报 `CTRL_RESULT_SUPERSEDED`，新的 `MOVE_Z` 命令随后上报 `CTRL_RESULT_ACCEPTED`。

| 字段 | 值 |
| --- | --- |
| `SRC` | `CTRL_SRC_MCU` |
| `TARGET` | `CTRL_TARGET_LIFT` |
| `CMD` | `CTRL_LIFT_RPT_RESULT` |
| `LEN` | `6` |

payload：

```c
#pragma pack(push, 1)
typedef struct {
    uint8_t request_seq;
    uint8_t request_cmd;
    uint8_t request_source;
    uint8_t result;
    uint8_t reject_reason;
    uint8_t fault_reason;
} ctrl_lift_result_payload_t;
#pragma pack(pop)
```

| 字段 | 单位 | 说明 |
| --- | --- | --- |
| `request_seq` | - | 被响应命令帧的 `SEQ` |
| `request_cmd` | - | 被响应命令帧的 `CMD` |
| `request_source` | - | 被响应命令帧的 `SRC` |
| `result` | - | 命令结果，取 `ctrl_result_e` |
| `reject_reason` | - | 拒绝原因，取 `ctrl_lift_reject_reason_e`；非拒绝结果填 `CTRL_LIFT_REJECT_NONE` |
| `fault_reason` | - | 故障原因，取 `ctrl_lift_fault_reason_e`；无故障填 `CTRL_LIFT_FAULT_NONE` |

`RESULT` 完整帧长度为 `14` bytes：`2` bytes 帧头 + `5` bytes 头字段 + `6` bytes payload + `1` byte CRC8。

## 7. LIFT 控制规则

- `STOP`：任何来源允许，立即停止升降，并释放当前控制来源
- `HOME`：`BT` 和 `HOST` 均允许，但需要通过控制来源仲裁
- `MOVE_Z`：`BT` 和 `HOST` 均允许，但需要通过控制来源仲裁；只有升降已回零且不处于故障状态时才会执行
- `CLEAR_FAULT`：`BT` 和 `HOST` 均允许，不经过控制来源仲裁；执行后释放当前控制来源
- `MOVE_Z` 目标超出 `LIFT_Z_MIN_M` 到 `LIFT_Z_MAX_M` 范围时，下位机拒绝该命令并上报 `RESULT_REJECTED`，不进入故障状态
- 升降正在回零时，新的 `HOME` 或 `MOVE_Z` 会被拒绝并上报 `CTRL_LIFT_REJECT_BUSY`
- 升降正在移动时，同一控制来源的新 `MOVE_Z` 会被接受并切换到新目标；旧 `MOVE_Z` 命令上报 `CTRL_RESULT_SUPERSEDED`，新 `MOVE_Z` 命令上报 `CTRL_RESULT_ACCEPTED`
- 升降正在移动时，其他控制来源的新 `MOVE_Z` 会被拒绝并上报 `CTRL_LIFT_REJECT_BUSY`
- 升降正在移动时，新的 `HOME` 会被拒绝并上报 `CTRL_LIFT_REJECT_BUSY`
- 升降未回零时，`MOVE_Z` 会被拒绝并上报 `CTRL_LIFT_REJECT_NOT_HOMED`
- 升降处于故障状态时，`MOVE_Z` 会被拒绝并上报 `CTRL_LIFT_REJECT_IN_FAULT`
- 无当前控制来源时，发送方成为当前控制来源
- 当前控制来源未释放或未超时前，只接受同来源的 `HOME` 或 `MOVE_Z`
- 每次接受 `HOME` 或 `MOVE_Z` 后刷新控制时间
- 目标到达后，释放当前控制来源
- 控制超时：`10000 ms` 内当前控制来源未刷新控制命令，升降自动 `STOP`，进入 `CTRL_LIFT_FAULT_CONTROL_TIMEOUT` 故障状态，并释放当前控制来源
- 回零超时：超过 `LIFT_HOME_TIMEOUT_MS` 后仍未完成回零，升降自动 `STOP`，进入故障状态，并释放当前控制来源
- 检测到升降电机堵转时，升降自动 `STOP`，进入故障状态
- HOME 中 bottom/top 只产生搜索换向事件，不修改编码器，也不能完成回零；方向、位置及启动遮挡规则见 6.4。持续遮挡不会反复换向；首次上电最终仍需通过 middle 完整遮挡宽度校验
- middle/top 参考传感器仅用于位置和编码器读数校准；传感器先经过连续 3 个任务周期的稳定消抖，若触发位置与标定点相差超过 `LIFT_SENSOR_REF_MAX_ERROR_M`，本次边沿直接丢弃，不更新编码器、不停车、不进入故障，运动继续执行
- top 参考传感器不作为硬件冲顶保护；升降超限保护由软件目标范围 `LIFT_Z_MIN_M` / `LIFT_Z_MAX_M` 约束
- 帧头错误、CRC 错误、payload 长度超过协议最大值或 `SRC` 与物理串口来源不匹配时，当前实现直接丢弃，不上报 `RESULT`
- `target = LIFT` 且 CRC 正确但 `CMD` 未知或 payload 长度错误时，当前实现直接忽略；后续可扩展为 `RESULT_REJECTED`

## 8. ARM

### 8.1 CMD

```c
typedef enum {
    CTRL_ARM_CMD_STOP = 0x00,
    CTRL_ARM_CMD_HOME = 0x01,
    CTRL_ARM_CMD_MOVE_XYZ = 0x02,
    CTRL_ARM_CMD_MOVE_POSE = 0x03,
    CTRL_ARM_CMD_GRIPPER = 0x04,
    CTRL_ARM_CMD_CLEAR_FAULT = 0x05,
    CTRL_ARM_CMD_DISABLE_TORQUE = 0x06,
    CTRL_ARM_CMD_GRIP = 0x07,
    CTRL_ARM_RPT_STATUS = 0x80,
    CTRL_ARM_RPT_RESULT = 0x81,
} ctrl_arm_cmd_e;
```

### 8.2 STOP

| 字段 | 值 |
| --- | --- |
| `TARGET` | `CTRL_TARGET_ARM` |
| `CMD` | `CTRL_ARM_CMD_STOP` |
| `LEN` | `0` |
| `PAYLOAD` | 无 |

语义：停止机械臂当前运动目标，保持当前姿态，并释放当前控制来源。

### 8.3 HOME

启动时 STM32 在 HAL 初始化前读取并清除 RCC 复位标志。含 BORRSTF、PINRSTF 或 SFTRSTF 中任一标志，且没有 IWDGRSTF、WWDGRSTF、LPWRRSTF、OBLRSTF 时自动 HOME，不检查起始姿态。SFTRSTF 包括 J-Link 烧录后通过 SYSRESETREQ 触发的软件复位。BORRSTF 也可能来自欠压，PINRSTF 不能证明有人按键。自动 HOME 不产生外部请求的 RESULT。其余复位在反馈正常时保持当前位置并报告 `ARM_DIAG_HOME_REQUIRED`（11），等待手动 HOME。反馈故障优先报告故障。

首次 ARM HOME 到位后才允许 LIFT 启动寻零。底盘和升降解锁时要求 ARM 空闲、反馈有效且在 HOME 或 Carry 停稳。放行后按关节位置维持许可，不再逐帧复核停稳速度和 Carry 末端精度。单次总线超时且反馈仍有效时维持许可。连续超时达到 5 次、任一舵机反馈超过 250 ms、ARM 状态超过 100 ms、关节偏离允许范围、ARM 忙或故障时重新锁定。互锁生效时停车并中断在途升降请求，反馈恢复不重放。LIFT STOP 会取消待执行的启动寻零。

| 字段 | 值 |
| --- | --- |
| `TARGET` | `CTRL_TARGET_ARM` |
| `CMD` | `CTRL_ARM_CMD_HOME` |
| `LEN` | `0` |
| `PAYLOAD` | 无 |

语义：机械臂回零。当前默认 HOME 目标由 `SO101_ARM_HOME_JOINT_x_RAD` 和 `SO101_ARM_HOME_GRIPPER_RAD` 配置：5 个主动关节依次为 `0.0 rad`、`-1.0 rad`、`1.0 rad`、`1.4 rad`、`1.5 rad`，夹爪为 `0.0 rad`。

手动 HOME 可从空闲、故障或扭矩关闭状态发起。已有活动命令、正在使能或回零、已确认持物时拒绝，底盘须停稳且反馈新鲜，升降须空闲。受理后先返回匹配序号的 `ACCEPTED`，再重新获取六个舵机的有效反馈、提交当前位置保持目标、使能并规划关节回位；准备阶段不得提前返回 `COMPLETED`。历史故障和当前软件限位超限不直接拒绝 HOME，超限关节只允许保持或向正常限位内运动，普通运动目标限位和硬件保护保持有效。实际反馈、通信、使能或轨迹执行不可用时返回 `FAILED`，通过 `reject_reason` 和 `fault_source` 标明失败环节。关节和夹爪实际到位后才返回 `COMPLETED`；STOP 或 DISABLE_TORQUE 可中断准备和执行阶段。

### 8.4 MOVE_XYZ

| 字段 | 值 |
| --- | --- |
| `TARGET` | `CTRL_TARGET_ARM` |
| `CMD` | `CTRL_ARM_CMD_MOVE_XYZ` |
| `LEN` | `12` |

payload：

```c
#pragma pack(push, 1)
typedef struct {
    float x;
    float y;
    float z;
} ctrl_arm_move_xyz_payload_t;
#pragma pack(pop)
```

| 字段 | 单位 | 说明 |
| --- | --- | --- |
| `x` | m | 机械臂末端目标 X |
| `y` | m | 机械臂末端目标 Y |
| `z` | m | 机械臂末端目标 Z |

语义：只控制机械臂末端移动到目标位置，不改变夹爪目标角。夹爪必须通过独立的 `GRIPPER` 命令控制。

### 8.5 MOVE_POSE

| 字段 | 值 |
| --- | --- |
| `TARGET` | `CTRL_TARGET_ARM` |
| `CMD` | `CTRL_ARM_CMD_MOVE_POSE` |
| `LEN` | `20` |

payload：

```c
#pragma pack(push, 1)
typedef struct {
    float x;
    float y;
    float z;
    float roll;
    float pitch;
} ctrl_arm_move_pose_payload_t;
#pragma pack(pop)
```

| 字段 | 单位 | 说明 |
| --- | --- | --- |
| `x` | m | 机械臂末端目标 X |
| `y` | m | 机械臂末端目标 Y |
| `z` | m | 机械臂末端目标 Z |
| `roll` | rad | 机械臂末端目标 roll |
| `pitch` | rad | 机械臂末端目标 pitch |

语义：控制机械臂末端精确移动到目标位置，并约束末端 `roll` / `pitch`。只有完整位姿通过 IK、位置误差和关节硬余量检查时才接受命令；否则返回 `ARM_RESULT_REJECTED` 并保持当前目标，不会沿径向或其他方向修改请求位置。目标可达性、IK 状态和到达状态通过机械臂状态上报诊断。

调试脚本中的二分测界通过上位机连续发送多个独立 `MOVE_POSE` 请求实现，仅用于估计可达边界，不属于本命令或下位机 IK 的行为。

### 8.6 GRIPPER

| 字段 | 值 |
| --- | --- |
| `TARGET` | `CTRL_TARGET_ARM` |
| `CMD` | `CTRL_ARM_CMD_GRIPPER` |
| `LEN` | `4` |

payload：

```c
#pragma pack(push, 1)
typedef struct {
    float gripper_rad;
} ctrl_arm_gripper_payload_t;
#pragma pack(pop)
```

| 字段 | 单位 | 说明 |
| --- | --- | --- |
| `gripper_rad` | rad | 夹爪目标角度 |

语义：单独控制夹爪目标角，不改变机械臂末端目标位置。自动抓取链仅使用该命令按上位机全局参数张开夹爪，当前参考值为 `1.3 rad`；该角度不再按箱子、瓶子、雨伞或 Top/Side 分别配置。命令仍可用于人工调试任意合法夹爪角度。

### 8.7 GRIP

| 字段 | 值 |
| --- | --- |
| `TARGET` | `CTRL_TARGET_ARM` |
| `CMD` | `CTRL_ARM_CMD_GRIP` |
| `LEN` | `0` |
| `PAYLOAD` | 无 |

语义：使用夹爪反馈自主夹取，不携带按物品配置的固定闭合角度。夹爪以低速、低扭矩向固件标定的机械闭合边界闭合，并依据位置停滞、速度、电流和负载持续变化确认接触。当前闭合目标为 `-0.06 rad`，空夹判定容差为 `0.02 rad`，实测空夹反馈约为 `-0.0506 rad`；这些数值不是舵机机械硬限位。确认接触后直接将当前反馈角度固定为保持目标，不再向内施加预紧量，也不向外回退；随后逐步恢复保持扭矩，并确认夹爪位置持续稳定。稳定保持后上报 `ARM_RESULT_COMPLETED`；到达机械闭合边界仍未检测到物体、夹取超时或反馈超时时上报 `ARM_RESULT_FAILED`，并通过 `reject_reason` 区分原因。

电流和负载只用于闭合阶段确认接触，不作为固定位置保持阶段的持续成功条件。位置目标锁定后舵机位置误差可能接近零，即使物体仍被稳定夹住，反馈电流和负载也可能下降。下位机因此不会仅因保持阶段电流或负载下降而撤销已经确认的接触。

固件不接收物品类型，也不保存物品对应的闭合角度。上位机负责按视觉结果规划姿态，对目标发送无参数 `GRIP`；只有收到该命令对应的 `ARM_RESULT_COMPLETED` 后才能执行抬升或搬运。

夹取失败属于本次任务失败，不会使机械臂进入硬件故障状态。上位机收到失败结果后不得继续执行后续搬运步骤。

### 8.8 CLEAR_FAULT

| 字段 | 值 |
| --- | --- |
| `TARGET` | `CTRL_TARGET_ARM` |
| `CMD` | `CTRL_ARM_CMD_CLEAR_FAULT` |
| `LEN` | `0` |
| `PAYLOAD` | 无 |

语义：清除机械臂故障状态或扭矩关闭状态，重新检查反馈、使能并保持当前位置，不自动回零。需要回零时直接发送 HOME，可在故障状态发起。

### 8.9 DISABLE_TORQUE

| 字段 | 值 |
| --- | --- |
| `TARGET` | `CTRL_TARGET_ARM` |
| `CMD` | `CTRL_ARM_CMD_DISABLE_TORQUE` |
| `LEN` | `0` |
| `PAYLOAD` | 无 |

语义：关闭机械臂舵机扭矩，释放当前控制来源，并取消待执行的回零。关闭扭矩后机械臂进入扭矩关闭状态，不再继续执行位置目标更新；HOME 可重新使能并回零，CLEAR_FAULT 则重新使能并保持当前位置。

### 8.10 STATUS

`STATUS` 为 MCU 主动上报帧。机械臂任务保持每 `10 ms` 执行一次，按 `50 ms` 周期、`20 ms` 首次提交相位生成状态上报。该帧只表示机械臂当前状态，不作为控制命令。

`state`、`status` 和 `active_cmd` 的编码如下：

```c
typedef enum {
    ARM_TASK_INIT = 0,
    ARM_TASK_ENABLE_TORQUE = 1,
    ARM_TASK_HOME = 2,
    ARM_TASK_IDLE = 3,
    ARM_TASK_EXECUTE = 4,
    ARM_TASK_WAIT_TARGET = 5,
    ARM_TASK_REACHED = 6,
    ARM_TASK_FAULT = 7,
    ARM_TASK_TORQUE_DISABLED = 8,
} arm_task_state_t;

typedef enum {
    ARM_TASK_OK = 0,
    ARM_TASK_BUSY = 1,
    ARM_TASK_ERR_BUS = 2,
    ARM_TASK_ERR_FAULT = 3,
    ARM_TASK_ERR_IK = 4,
    ARM_TASK_ERR_TIMEOUT = 5,
    ARM_TASK_ERR_PARAM = 6,
} arm_task_status_t;

typedef enum {
    ARM_CMD_STOP = 0x00,
    ARM_CMD_HOME = 0x01,
    ARM_CMD_MOVE_XYZ = 0x02,
    ARM_CMD_MOVE_POSE = 0x03,
    ARM_CMD_GRIPPER = 0x04,
    ARM_CMD_CLEAR_FAULT = 0x05,
    ARM_CMD_DISABLE_TORQUE = 0x06,
    ARM_CMD_GRIP = 0x07,
} arm_cmd_type_e;
```

`fault_flags` 是所有主动关节和夹爪舵机故障标志按位或后的汇总值，不包含具体舵机编号。位定义如下：

| 位 | 掩码 | 含义 |
| ---: | ---: | --- |
| bit0 | `0x00000001` | 舵机过温 |
| bit1 | `0x00000002` | 舵机欠压 |
| bit2 | `0x00000004` | 舵机过压 |
| bit3 | `0x00000008` | 舵机过载 |
| bit4 | `0x00000010` | 舵机过流 |
| bit5 | `0x00000020` | 舵机位置误差过大 |
| bit6 | `0x00000040` | 舵机总线超时 |
| bit7 | `0x00000080` | 舵机状态错误 |

| 字段 | 值 |
| --- | --- |
| `SRC` | `CTRL_SRC_MCU` |
| `TARGET` | `CTRL_TARGET_ARM` |
| `CMD` | `CTRL_ARM_RPT_STATUS` |
| `LEN` | `50` |

payload：

```c
#pragma pack(push, 1)
typedef struct {
    uint32_t tick_ms;

    uint8_t state;
    uint8_t status;
    uint8_t is_busy;
    uint8_t has_fault;

    uint8_t active_cmd;
    uint8_t active_source;
    uint8_t active_seq;
    uint8_t diag_code;

    float current_x;
    float current_y;
    float current_z;

    float target_x;
    float target_y;
    float target_z;

    float current_gripper_rad;
    float target_gripper_rad;

    uint32_t fault_flags;
    uint8_t posture;
    uint8_t holding;
} ctrl_arm_status_payload_t;
#pragma pack(pop)
```

| 字段 | 单位 | 说明 |
| --- | --- | --- |
| `tick_ms` | ms | MCU 当前 tick |
| `state` | - | 机械臂任务状态，取 `arm_task_state_t` |
| `status` | - | 机械臂任务执行状态，取 `arm_task_status_t` |
| `is_busy` | - | 是否正在执行已接受命令，`0` 为否，非 `0` 为是 |
| `has_fault` | - | 是否处于故障状态，`0` 为否，非 `0` 为是 |
| `active_cmd` | - | 当前 active 命令，取 `arm_cmd_type_e`；无 active 命令时为 `0` |
| `active_source` | - | 当前 active 命令来源；无 active 命令时为 `CTRL_SRC_NONE` |
| `active_seq` | - | 当前 active 命令的 `SEQ`；无 active 命令时为 `0` |
| `diag_code` | - | 机械臂诊断码，取 `arm_diag_code_t` |
| `current_x` | m | 当前末端 X 坐标 |
| `current_y` | m | 当前末端 Y 坐标 |
| `current_z` | m | 当前末端 Z 坐标 |
| `target_x` | m | 目标末端 X 坐标 |
| `target_y` | m | 目标末端 Y 坐标 |
| `target_z` | m | 目标末端 Z 坐标 |
| `current_gripper_rad` | rad | 当前夹爪角度 |
| `target_gripper_rad` | rad | 目标夹爪角度 |
| `fault_flags` | - | 当前机械臂故障位图 |
| `posture` | - | 0 未知，1 Carry，2 其他（包括 HOME） |
| `holding` | - | 0 未知，1 空夹，2 确认持物 |

当前 ARM STATUS 载荷 50 字节，完整帧 58 字节。自动 HOME 期间 is_busy 为 1，无外部请求。

### 8.11 RESULT

`RESULT` 为 MCU 对机械臂命令的结果上报帧。该帧只描述某条命令的处理结果，`request_seq` 等于对应命令帧的 `SEQ`；周期状态仍由 `STATUS` 描述。

若机械臂正在执行移动目标，且同一控制来源下发新的合法 `MOVE_XYZ` / `MOVE_POSE` / `GRIPPER`，旧命令先上报 `ARM_RESULT_SUPERSEDED`，新命令随后上报 `ARM_RESULT_ACCEPTED`。若新目标 IK 不可达，旧命令仍视为已被取代，机械臂保持当前位姿等待下一个目标，新命令上报 `ARM_RESULT_REJECTED`，`reject_reason` 为 `ARM_REJECT_IK_UNREACHABLE`。

| 字段 | 值 |
| --- | --- |
| `SRC` | `CTRL_SRC_MCU` |
| `TARGET` | `CTRL_TARGET_ARM` |
| `CMD` | `CTRL_ARM_RPT_RESULT` |
| `LEN` | `60` |

payload：

```c
#pragma pack(push, 1)
typedef struct {
    uint32_t tick_ms;

    uint8_t request_seq;
    uint8_t request_cmd;
    uint8_t request_source;
    uint8_t result;

    uint8_t reject_reason;
    uint8_t fault_source;
    uint8_t state_after;
    uint8_t diag_code;

    float requested_x;
    float requested_y;
    float requested_z;
    float requested_gripper_rad;

    float accepted_x;
    float accepted_y;
    float accepted_z;
    float accepted_gripper_rad;

    float current_x;
    float current_y;
    float current_z;
    float current_gripper_rad;
} ctrl_arm_result_payload_t;
#pragma pack(pop)
```

`requested_x/y/z` 仅对位置或位姿类命令有效，`requested_gripper_rad` 仅对 `GRIPPER` 命令有效。`accepted_*` 和 `current_*` 字段提供结果产生时的执行器目标与当前状态快照；未被该命令控制的执行轴不会因此改变目标。当前 `MOVE_XYZ` / `MOVE_POSE` 均为精确模式，命令被接受时 `accepted_x/y/z` 应与 `requested_x/y/z` 一致；命令被拒绝时 `accepted_*` 表示保持的原目标。

`reject_reason` 是兼容保留的字段名：当 `result=REJECTED` 时表示拒绝原因，当 `result=FAILED` 时表示执行终止原因。上位机应在两种结果下都解析该字段；其他终态通常为 `CTRL_ARM_REASON_NONE`。

```c
typedef enum {
    ARM_RESULT_NONE = 0,
    ARM_RESULT_ACCEPTED,
    ARM_RESULT_REJECTED,
    ARM_RESULT_COMPLETED,
    ARM_RESULT_ABORTED,
    ARM_RESULT_FAILED,
    ARM_RESULT_SUPERSEDED,
} arm_result_t;

typedef enum {
    CTRL_ARM_REASON_NONE = 0x00,
    CTRL_ARM_REASON_BUSY = 0x01,
    CTRL_ARM_REASON_OWNER = 0x02,
    CTRL_ARM_REASON_IN_FAULT = 0x03,
    CTRL_ARM_REASON_TORQUE_DISABLED = 0x04,
    CTRL_ARM_REASON_PARAM = 0x05,
    CTRL_ARM_REASON_TARGET_OUT_OF_RANGE = 0x06,
    CTRL_ARM_REASON_IK_UNREACHABLE = 0x07,
    CTRL_ARM_REASON_UNKNOWN_CMD = 0x08,
    CTRL_ARM_REASON_GRIP_EMPTY = 0x09,
    CTRL_ARM_REASON_GRIP_TIMEOUT = 0x0A,
    CTRL_ARM_REASON_GRIP_FEEDBACK = 0x0B,
} ctrl_arm_result_reason_e;

typedef enum {
    ARM_FAULT_SRC_NONE = 0,
    ARM_FAULT_SRC_TASK = 1,
    ARM_FAULT_SRC_MDL = 2,
    ARM_FAULT_SRC_SERVO_BUS = 3,
    ARM_FAULT_SRC_SERVO = 4,
    ARM_FAULT_SRC_IK = 5,
    ARM_FAULT_SRC_TIMEOUT = 6,
} arm_fault_source_t;

typedef enum {
    ARM_DIAG_OK = 0,
    ARM_DIAG_BUSY = 1,
    ARM_DIAG_PARAM_ERROR = 2,
    ARM_DIAG_IK_UNREACHABLE = 3,
    ARM_DIAG_SERVO_FAULT = 4,
    ARM_DIAG_SERVO_BUS_TIMEOUT = 5,
    ARM_DIAG_MDL_FAULT = 6,
    ARM_DIAG_TASK_TIMEOUT = 7,
    ARM_DIAG_GRIP_EMPTY = 8,
    ARM_DIAG_GRIP_TIMEOUT = 9,
    ARM_DIAG_GRIP_FEEDBACK = 10,
    ARM_DIAG_HOME_REQUIRED = 11,
} arm_diag_code_t;
```

`GRIP` 命令的结果处理规则：

| `result` | `reject_reason` | 含义 | 上位机处理 |
| --- | --- | --- | --- |
| `ARM_RESULT_ACCEPTED` | `CTRL_ARM_REASON_NONE` | 自主夹取已启动 | 继续等待相同 `request_seq` 的终态 |
| `ARM_RESULT_COMPLETED` | `CTRL_ARM_REASON_NONE` | 已检测到物体并完成稳定保持 | 可以继续抬升或搬运 |
| `ARM_RESULT_FAILED` | `CTRL_ARM_REASON_GRIP_EMPTY` | 到达闭合边界仍未检测到有效接触 | 可由上位机退回、重新定位后发起一次新请求 |
| `ARM_RESULT_FAILED` | `CTRL_ARM_REASON_GRIP_TIMEOUT` | 自主夹取未在规定时间内结束 | 停止本次抓取并检查执行器状态 |
| `ARM_RESULT_FAILED` | `CTRL_ARM_REASON_GRIP_FEEDBACK` | 夹爪反馈缺失或不可信 | 停止自动重试并检查舵机通信 |

上位机必须同时校验 `request_cmd=CTRL_ARM_CMD_GRIP` 和原请求的 `request_seq`。下位机不保存业务重试次数，也不负责退回、视觉重新定位或生成下一次抓取位姿。

固定夹爪位置后，如果物品滑出但夹爪角度没有变化，仅靠当前舵机位置、电流和负载反馈无法可靠识别该事件；需要上位机视觉或额外传感器完成搬运过程中的掉落检测。

`RESULT` 完整帧长度为 `68` bytes：`2` bytes 帧头 + `5` bytes 头字段 + `60` bytes payload + `1` byte CRC8。

## 9. ARM 控制规则

- `STOP`：任何来源允许，立即停止机械臂当前运动目标，保持当前姿态，并释放当前控制来源
- `DISABLE_TORQUE`：任何来源允许，关闭机械臂舵机扭矩，并释放当前控制来源
- `CLEAR_FAULT`：`BT` 和 `HOST` 均允许，不改变当前控制来源；在故障状态或扭矩关闭状态下触发恢复流程
- `HOME`：`BT` 和 `HOST` 均允许，作为显式恢复请求，须先结束旧请求，可从故障和扭矩关闭状态发起
- `MOVE_XYZ`、`MOVE_POSE`、`GRIPPER`、`GRIP`：`BT` 和 `HOST` 均允许，但需要通过控制来源仲裁
- `MOVE_XYZ` 和 `MOVE_POSE` 不改变夹爪目标角；`GRIPPER` 不改变机械臂末端目标位置
- `GRIPPER` 的 `COMPLETED` 只表示夹爪角度目标完成；`GRIP` 的 `COMPLETED` 表示自主夹取和稳定保持成功
- `GRIP` 的 `FAILED` 不等同于机械臂硬件故障，上位机应结合 `reject_reason` 和 `fault_source` 决定重试或停止
- 无当前控制来源时，发送方成为当前控制来源
- 当前控制来源未释放或未超时前，普通运动类命令只接受同来源请求；同来源新运动命令会覆盖当前执行命令。显式 HOME 走上述恢复接管流程
- 机械臂执行运动目标时，同一控制来源的新合法目标必须立即覆盖旧目标；旧 active 命令上报 `ARM_RESULT_SUPERSEDED`，新命令上报 `ARM_RESULT_ACCEPTED`
- 新目标不可达或 IK 失败时，旧目标仍被废弃；机械臂保持当前位姿，进入 `ARM_TASK_WAIT_TARGET`，新命令上报 `ARM_RESULT_REJECTED`
- `STATUS` 只描述机械臂当前状态；`RESULT` 只描述某条命令的处理结果，上位机调度应使用 `RESULT.request_seq` 关联命令
- 每次接受运动类命令后刷新控制时间
- 目标到达且任务状态为 OK 后，释放当前控制来源
- 控制超时：10000 ms 内当前控制来源未刷新控制命令，机械臂自动 `STOP`，并释放当前控制来源

## 10. POWER

`POWER` 只上报 3S 电池电压及测量状态，不接收控制命令。目标号仍为 `0x04`；旧版 12 字节 PERIPHERAL 状态帧已移除。

### 10.1 CMD 与状态

```c
typedef enum {
    CTRL_POWER_RPT_STATUS = 0x80,
} ctrl_power_cmd_e;

typedef enum {
    CTRL_POWER_NORMAL = 0x00,
    CTRL_POWER_LOW = 0x01,
    CTRL_POWER_CRITICAL = 0x02,
    CTRL_POWER_FAULT = 0x03,
} ctrl_power_state_e;
```

默认阈值按 3S 锂电设置：`NORMAL >= 10300 mV`，`LOW` 为 `9800..10299 mV`，`CRITICAL` 为 `9000..9799 mV`，低于 `9000 mV` 或 ADC 读取失败为 `FAULT`。异常状态需连续持续 `5000 ms` 才成为当前状态；电压恢复正常时立即恢复为 `NORMAL`。`voltage_valid` 独立反映 ADC 本次读数是否有效。电源状态当前仅用于遥测与 OLED 显示，不自动禁止执行器动作。

PB1 的 ADC 电压经比例 `49 / 10`、校准 `10640 / 9535` 和一阶滤波后形成 `power_mv`。参数以 `mdl_power_config.h` 为准。

### 10.2 STATUS

`PowerTask` 每 `10 ms` 执行一次，按 `50 ms` 周期、`10 ms` 首次提交相位生成状态上报。

| 字段 | 值 |
| --- | --- |
| `SRC` | `CTRL_SRC_MCU` |
| `TARGET` | `CTRL_TARGET_POWER = 0x04` |
| `CMD` | `CTRL_POWER_RPT_STATUS = 0x80` |
| `LEN` | `8` |

```c
#pragma pack(push, 1)
typedef struct {
    uint32_t tick_ms;
    uint8_t voltage_valid;
    uint8_t power_state;
    uint16_t power_mv;
} ctrl_power_status_payload_t;
#pragma pack(pop)
```

完整帧长度为 `16` 字节。旧版上位机若解码 `PERIPHERAL` 状态，需同步改为此格式。


## 2026-10-24 机械臂显式轨迹扩展

本节为新增接口，当前 ARM STATUS 50 字节，RESULT 60 字节。长度为 payload 字节数，浮点仍为 little-endian float32，位置 m、角度 rad。

| TARGET=ARM 命令 | CMD | LEN | payload |
|---|---|---|---|
| MOVE_LINEAR | 0x08 | 24 | x,y,z,tool_roll,tool_pitch,speed_scale |
| MOVE_JOINTS | 0x09 | 24 | J1,J2,J3,J4,J5,speed_scale |
| MOVE_J1 | 0x0A | 8 | J1 绝对角度,speed_scale |
| MOTION 运动状态上报 | 0x82 | 64 | 见下文 |

MOVE_LINEAR 明确指定笛卡尔直线，支持竖直和较长径向回收。起止工具角相同则保姿；工具角是现有 SO101 约定，不能当作任意六维世界 Euler 位姿。MOVE_JOINTS 使用统一进度的关节 PTP，MOVE_J1 固定 J2–J5 的反馈位置目标并仅规划 J1；关节有有限行程，角差不跨越硬限位取短路。三种新命令只接受空闲起点与新鲜关节反馈，整段预检完成后才更新目标，运动中以 STOP 取消后重新调试。

speed_scale=0.1～1.0；时间按比例统一放慢，因此速度约随 scale 缩放、加速度约随 scale² 缩放。速度、加速度、关节余量、轨迹最大时长和完成容差集中在 mdl_so101_arm_config.h。总计划时长上限 30 秒，末端稳定等待上限 2 秒；长轨迹控制权超时按已接受的计划预算延长，普通命令仍有原有 10 秒预算。当前 SO101_ARM_MOTION_FINAL_ERROR_ONLY=1：轨迹结束后，新鲜完整反馈的各关节最终误差不超过 0.05 rad 即完成，不额外要求速度阈值或持续停稳 0.2 s；到位超时仍失败。

旧 MOVE_POSE 的短水平自动选择仅作为兼容入口，内部共用新的直线或同步关节执行器；新动作链应使用显式命令。GRIP 和 GRIPPER 保留原有语义；HOME 的故障恢复和夹爪回位行为见 8.3，其他机械臂运动不主动释放夹持目标。

MOTION 运动状态每 100 ms 提交一次，使用独立遥测状态槽。上位机用它校验关节目标和轨迹到位状态。字段：

```c
uint32_t tick_ms;
uint8_t mode;                 // 0 idle, 1 joint PTP, 2 linear, 3 J1
uint8_t state;                // 0 idle, 1 running, 2 settling, 3 completed, 4 failed
uint8_t request_seq;          // active request or most recently reported result
uint8_t feedback_valid_mask;  // bit0..4: corresponding joint feedback is fresh
float current_joint_rad[5];
float target_joint_rad[5];
float current_roll;           // SO101 tool roll convention
float current_pitch;          // J2+J3+J4
float progress;               // normalized trajectory time, not actual tracking progress
float position_error_m;       // encoder/FK estimate, not externally measured accuracy
```

RESULT 的新增 reason（REJECTED 或 FAILED 解析）：0x0C GOAL_TOLERANCE、0x0D PATH_TRACKING、0x0E FEEDBACK_STALE、0x0F MOTION_LIMIT。旧 RESULT 没有关节角字段：MOVE_JOINTS/MOVE_J1 的 requested_xyz/requested_gripper 为零，accepted/current XYZ 仍是当时的目标/反馈快照；具体关节目标通过匹配 SEQ 的 MOTION 帧校验。上位机须同时校验来源、CMD、SEQ，并在完成后等待新鲜状态。关节状态缺失时，上位机拒绝发送新轨迹命令。

实现分层：协议定义/分发保持于既有文件；FK/IK 在 so101_algorithm；所有轨迹逻辑仍在 mdl_so101_arm，不新增独立轨迹文件；task_arm 处理生命周期和失败结果。当前 PC 调试台的点位与路线在 Tools/arm_debug/profiles.json，模型初值需要实机标定。

## 2026-10-29 顶抓组合 Demo（当前实现）

保留 `A5 5A SRC TARGET CMD SEQ LEN PAYLOAD CRC8`、小端 float32、64 字节 payload 上限。TARGET=ARM(0x02)，HOST=0x02/USART2，BT=0x01/USART3。以下命令均有 **16 字节 payload、24 字节完整帧**：

| CMD | 名称 | 完成语义 |
|---|---|---|
| 0x0B | TOP_PICK_HOLD | 顶抓、竖直抬升、回 top.safe，保持夹持 |
| 0x0C | TOP_PICK_PLACE_LEFT | 完整顶抓后放左平台，竖直退出并回 top.safe，夹爪打开 |
| 0x0D | TOP_PICK_PLACE_RIGHT | 完整顶抓后放右平台，竖直退出并回 top.safe，夹爪打开 |

另外新增两条持物续接命令，**4 字节 payload、12 字节完整帧**：

| CMD | 名称 | 行为 |
|---|---|---|
| 0x0E | PLACE_LEFT | 已确认持物时，仅放左平台并回 safe |
| 0x0F | PLACE_RIGHT | 已确认持物时，仅放右平台并回 safe |

0x0E/0x0F 的 payload 只有 `float expected_lift_z`（小端 float32），不携带 XYZ。正常调度在抓取前已知目的地时直接使用 0x0C/0x0D；需要先持物再选择去向时，等待 0x0B COMPLETED（holding=2），然后发送 0x0E 或 0x0F。所有流程共用同一套抓取/放置动作，不含人工确认。前三条抓取命令的 payload 结构保持如下：

```c
#pragma pack(push, 1)
typedef struct {
    float x, y, z;          // arm_base 下最终 TCP 抓取点，m
    float expected_lift_z;  // 定位完成后的升降行程，m
} ctrl_arm_demo_payload_t;
#pragma pack(pop)
```

不接收相机原始坐标、物品名称或未经工具补偿的物体表面点。K1 负责目标识别、surface-to-TCP、底盘/升降闭环调位、停稳和重新观测；STM32 只控制 ARM/GRIPPER，不主动移动底盘或升降。动态抓取点平移接近/下降/抬升点；safe、左右平台点固定在 arm_base 下。

### 动作、姿态及参数源

唯一点位配置源为 `Tools/arm_debug/profiles.json`，使用 `python -B Tools/arm_debug/export_demo_profile.py` 生成 `Application/Module/mdl_arm_demo_config.h`；`--check` 检查漂移。PC 的 checkpoint 在导出时移除，正式协议中没有回车、确认、继续或人工放行命令。

顶抓为 7 步：open → safe → pick_approach → pick_down → GRIP → pick_lift → safe。下降和抬升为 MOVE_LINEAR；抓取 Pitch=pi/2（1.570796327 rad，90°），接近/抬升 Pitch=pi/2（90°），Roll=0。基准抓取 XYZ=[0.310,0,-0.040]，接近/抬升 Z 比抓取高 0.050 m；safe=[0.240,0,0.180,0,0]。这不是允许任意目标平移的保证，整条路径须通过实时规划。 严格 90° 下，旧 X=0.320 m 的悬停点不能通过当前生产 IK，因此演示参考前伸收回 10 mm 至 0.310 m；保留抓取 Z 和 5 cm 竖直进出，K1 preferred_tcp_x 同步。动态目标不自动裁剪，仍须按最终观测做整链预检。

左右各在顶抓后追加 9 步：高位转 J1 → hover → pre_down → down → open → 300 ms 稳定等待 → hover → high → safe，共 16 步。快速试验版最后 5 mm 下降使用 speed_scale=1/6（配置值 0.16666666666666666），配合基础速度上限提高 20%、加速度上限提高 44%，保持原有慢降的实际速度和加速度；其余 scale=1.0 的普通动作按新限速提速。运行全程按真实动作完成自动推进；保留到位判定、GRIP 反馈及释放稳定等待，不提供跨轨迹段的速度融合保证。放置点仍为当前模型/试调值，协议完成不能作为外部物体稳定支撑或无碰撞的测量结果。

仅放置共 10 步：先保持夹持回 top.safe，再复用上述 9 步。不会执行初始张爪、重新接近抓取点或 GRIP；在放置的 open 阶段才释放物品。起点可来自已完成的 TOP_PICK_HOLD 或已成功的 GRIP，仍需空闲、有效反馈和完整放置路径预检。普通角度合爪不等于确认持物。仅放置 RESULT 的 requested XYZ/gripper 为零（没有对应输入），accepted/current XYZ 为执行器快照。

### 受理、互斥及失败

要求 ARM 就绪、无故障、无在途命令；五关节和夹爪反馈有效。0x0B～0x0D 和启用后的 0x16～0x18 要求无已锁存的 GRIP 持物成功，否则 REJECTED/BUSY；0x0E/0x0F 则要求 GRIP 持物成功，否则 REJECTED/PRECONDITION，拒绝时保持原姿态/夹持。LIFT 已回零、空闲、无故障，expected_lift_z 在 [0.005,0.495] m 内且与 current_z 相差不超过 0.002 m；CHASSIS 当前 IDLE、无堵转且状态不超过 100 ms。上位机负责确认场景、物品和对应起始状态。

expected_lift_z 只锁定本次执行的实际升降行程，不参与 arm_base 下机械臂 IK，不触发升降移动。0x0B 完成后允许继续持物等待；0x0E/0x0F 使用发送时的新鲜升降行程，不能沿用已经变化的旧值。持物是可接受仅放置命令的就绪状态，不等于整项任务仍 BUSY。

受理前在断开所有硬件回调的模型副本上，用生产规划器验证整个动作链；失败零动作拒绝。每个实际运动段仍从新反馈重新规划。reason=0x10 PRECONDITION 表示平台前提不满足、持物前提不成立、固件未启用正抓，或执行中平台条件失效。

执行中保留一个外部请求 CMD/SEQ；普通 ARM 命令和不同请求身份的 demo 返回 REJECTED/BUSY，不覆盖原请求；LIFT HOME/MOVE_Z 返回 BUSY，CHASSIS MOV 忽略。STOP 可由任一有效来源中断，原 demo 返回 ABORTED，STOP 自身返回 COMPLETED。执行中 HOME 返回 BUSY。DISABLE_TORQUE 终止 demo 并关扭矩，持物状态转 unknown。CLEAR_FAULT 在 demo 执行中拒绝。

持续检查底盘/升降状态，变化时停止当前 ARM 运动并 FAILED/PRECONDITION。GRIP_EMPTY/GRIP_TIMEOUT/GRIP_FEEDBACK 原因沿用，失败不自动张爪、不自动回零、不自动重试。每步有独立有限等待预算，长轨迹按当前生产规划预算延长；控制权在内部每步开始时刷新，不要求上位机重复发送整套命令。不得因未收到结果而盲目重发。

### RESULT 和 DEMO 阶段反馈

ARM STATUS 为 50 字节，RESULT 仍为 60 字节，MOTION 仍为 64 字节。STATUS.active_cmd/source/seq 始终关联整个 demo；内部动作不另行发 ACCEPTED/COMPLETED。一个已受理请求仅一次 ACCEPTED 和一次终态 RESULT，COMPLETED 表示整条链完成，不能在内部 GRIP 成功时提前返回。0x0B～0x0D 和 0x16～0x18 的 RESULT.requested/accepted XYZ 表示请求抓取锚点；0x0E/0x0F 的 requested XYZ/gripper 为零，accepted XYZ 为受理时当前位置。current XYZ 始终是生成结果时快照。

新增 ARM 上报 CMD=0x83，payload=16 字节：

```c
uint32_t tick_ms;
uint8_t request_seq;
uint8_t request_cmd;
uint8_t request_source;
uint8_t state;       // 0 idle, 1 running, 2 completed, 3 failed, 4 aborted
uint8_t step;        // 当前/失败/最后完成动作，0 起始
uint8_t step_count;  // HOLD=7，完整抓放=16，存放=10，外放=8，平台取物外放=17
uint8_t holding;     // 0 unknown, 1 empty/open, 2 confirmed, 3 released
uint8_t reason;      // 同 ARM reason
float progress;     // 已完成动作数 / 总动作数，不代表实际空间进度
```

DEMO 快照每 100 ms 进入独立最新状态槽；终态详情走 RESULT FIFO，并先于该请求终态 RESULT 提交。接收端必须同时匹配 request_source、request_cmd、request_seq，不能使用 MCU 外层帧 SEQ 关联。夹取中、张爪释放进行中、HOME/关扭矩或硬件故障后的持物状态为 unknown；GRIP 确认后为 confirmed，张爪完成后为 released。released 不代表已用外部传感器验证物品落稳。

`robo_k1` 上位机的 `ArmCommand` 已定义 `0x0B`～`0x19`（十进制 11～25）及 `CARRY`，通信节点按 `protocol::is_combo()` 统一准入并用 `make_arm_execution()` 编码；接口包、通信节点与 Manager 必须配套构建和部署。组合请求完成后不得再追加原来的 `GRIP` 或 `PLACE_LEFT/RIGHT`；成功判定需匹配终态 `RESULT`、新鲜反馈及对应终态 `DEMO`。仅收到运行中的 `DEMO` 不足以证明最终持物，`REJECTED` 可能没有 `DEMO`；发送端超时或结果缺失时保留未决状态，禁止自动补发。

同来源、同 CMD、同 SEQ 的在途 demo 重发只重送当前 DEMO 详情，不重新执行，也不返回会与原请求混淆的 REJECTED；更改参数必须等旧请求结束并使用新 SEQ。不同请求身份仍按 BUSY 拒绝。DEMO 的终态 holding 是该请求结束时的记录，不用于覆盖后续独立命令产生的持物事实。

### 电脑与串口助手测试

无需 K1/ROS/相机，可由电脑经 USART2（HOST）或蓝牙 USART3（BT）手动提供最终 TCP 与实际升降行程，单帧测试已启用的组合命令。`Tools/arm_debug/serial_frames.py generate` 只生成带 CRC 的 HEX，不连接或发送串口；`decode` 解析 RX 中的状态、RESULT 和 DEMO。接法、步骤、完整示例及结果判据见 [串口助手测试](serial_test.md)。

## 外部放置与平台反向取物

| CMD | 名称 | 起始状态 | LEN | 正式步数 |
|---|---|---|---:|---:|
| 0x10 | TOP_PLACE_FROM_HOLD | 已确认持物 | 16 | 8 |
| 0x11 | TOP_PLACE_FROM_LEFT | 空夹，物品在左平台 | 16 | 17 |
| 0x12 | TOP_PLACE_FROM_RIGHT | 空夹，物品在右平台 | 16 | 17 |
| 0x13 | FRONT_PLACE_FROM_HOLD | 已确认持物 | 16 | 8 |
| 0x14 | FRONT_PLACE_FROM_LEFT | 空夹，物品在左平台 | 16 | 18 |
| 0x15 | FRONT_PLACE_FROM_RIGHT | 空夹，物品在右平台 | 16 | 18 |

六条复用 `ctrl_arm_demo_payload_t` 的 x/y/z/expected_lift_z，完整帧24字节。此处 XYZ 为 arm_base 下最终**外部释放 TCP**，不是原抓取点或承物面。0x10/0x13 要求 GRIP_SUCCESS，否则 PRECONDITION；0x11/0x12/0x14/0x15 起始已有持物确认时拒绝 BUSY。原 0x0E/0x0F 仍是向车载平台存放，4字节 payload 不变。

0x10：持物 safe → 释放点上方50 mm → 上方5 mm → 慢降最后5 mm → open → 等待300 ms → 竖直退出 → 空夹 safe。0x11/0x12 在外放段前，从空夹 safe 经张爪、侧转、平台悬停、pre_down、慢降、GRIP、竖直抬升、高位返回与携物 safe 取出平台物品；衔接处safe只执行一次。接近/下降/抬升/退出 Pitch=pi/2，safe和高位过渡保留原工具角。GRIP_EMPTY 或其他失败立即中止，不搬运、不自动重试或释放。

点位仍唯一来自 profiles.json。`profiles.release` 与 `release.*` 定义动态释放路径；`top.retrieve_left/right_*` 是独立的平台夹取初值，不修改原平台放置点。顶放仅平移 release.* 的动态点。正放只平移 front_place.* 的动态点。复用整链生产规划预检、逐段真实反馈、底盘/升降互锁与控制权预算；expected_lift_z只校验停稳及高度一致，不驱动升降。受理前整链不可达则零动作拒绝，执行中平台条件失效则失败并保持。

0x13～0x15 的 PC 正放默认释放 TCP 为 (358, 0, 92) mm，冻结的固件表仍以 (410, 0, 50) mm 为平移基准。Roll=π/2、Pitch=0。side.safe → 目标前 70 mm、上方 5 mm → 水平送入 → 慢降 5 mm（比例 0.2）→ front_place.open（1.1 rad）→ 等待 300 ms → 水平退出 70 mm → side.safe。左右托盘来源先完成取物前缀（当前 10 步，含 top.safe），再执行上述 8 步。K1 需重新协调正放调位和释放 TCP。

正式链无人工暂停。STATUS/RESULT/MOTION/DEMO 布局不变；顶放成功 DEMO step_count=8/17/17，正放为 8/18/18、progress=1、holding=3。RESULT.requested/accepted XYZ 为请求释放TCP，current XYZ 为快照。初始化张爪后 holding=empty，GRIP成功后confirmed，释放进行中unknown，释放完成后released。STOP在释放前保留已确认夹持目标。

操作、点位调试、上位机分工及逐命令的当前验证状态统一见[外部放置三组 Demo](./external_place_demo.md#验证状态)。

## 正抓组合动作

| CMD | 名称 | 启用后步数 | 成功 holding |
|---|---|---:|---:|
| 0x16 | FRONT_PICK_HOLD | 7 | 2 |
| 0x17 | FRONT_PICK_PLACE_LEFT | 17 | 3 |
| 0x18 | FRONT_PICK_PLACE_RIGHT | 17 | 3 |

三条命令都使用 16 字节 `ctrl_arm_demo_payload_t`，前 3 个 float32 为最终抓取 TCP。第四项是发送前新鲜的实际升降行程，单位 m。K1 负责把视觉表面点转换为 arm_base 下的 TCP，并决定是否需要重新调位。STM32 不叠加相机补偿，不搜索或返回调位建议。

正抓公共段依次为 ready → 独立张爪 → approach → MOVE_LINEAR 到 contact → GRIP 确认 → MOVE_LINEAR 到 retract → carry。本版请求必须携带最终抓取 TCP，固件以它为原点叠加 approach、contact 和 retract 的 XYZ 偏移，分别为沿 X 的 −40、0、−40 mm。冻结的固件表以零为偏移基准。PC 正抓默认抓取 TCP 为 (358, 0, 92) mm，与正放独立配置。两种表示均按基准动作加请求 TCP 与参考 TCP 的差值计算，不限制为固定目标。ready 和 carry 固定，退出不额外上抬。存托盘再经 top.safe 接原 9 步存放。DEMO 步号从 0 开始，GRIP 在 4，转入 top.safe 在 7，存放侧转在 8，托盘张爪在 12。整链先预检，执行失败保留实际步骤和夹爪信息，不自动张爪、重抓或重复释放。

启用正抓后，PC 和 MCU 从 `pose_min_xyz`、`pose_max_xyz` 与三个相对点的偏移计算共同允许的 TCP 范围。当前 X 为 [0.139247, 0.364979] m，Y 为 [−0.3, 0.3] m，Z 为 [−0.10552, 0.440926] m。固件在参数检查时对越界请求返回 REJECTED/PARAM（0x05）。范围内仍需整链预检通过。

`ARM_DEMO_FRONT_PICK_ENABLED=0` 时不导出正抓参考点或动作数组。空闲时 0x16～0x18 直接 REJECTED/PRECONDITION，无 ACCEPTED，不执行动作。实际标定流程见 [PC 调试台](arm_debug_workbench.md#正抓与正放)。

## 当前活动动作表与步数

当前固件的组合动作由 `Application/Module/mdl_arm_carry_config.h` 提供，路线统一以公共 `common.carry` 起止，并包含 0x0E/0x0F 及 0x19 `CARRY`。`RESULT`/`DEMO` 的 `step_count` 取自实际路线长度；上位机与 PC 工具应以收到的 `step_count` 和匹配终态为准，不硬编码历史步数。当前路线步数如下（可由 `python -B Tools/arm_debug/export_demo_profile.py --check` 复核活动表一致性）：

| CMD | 名称 | 当前步数 | 备注 |
| --- | --- | ---: | --- |
| 0x0B | TOP_PICK_HOLD | 7 | |
| 0x0C / 0x0D | TOP_PICK_PLACE_LEFT / RIGHT | 16 | |
| 0x0E / 0x0F | PLACE_LEFT / RIGHT | 10 | 需已确认持物 |
| 0x10 | TOP_PLACE_FROM_HOLD | 8 | |
| 0x11 / 0x12 | TOP_PLACE_FROM_LEFT / RIGHT | 17 | |
| 0x13 | FRONT_PLACE_FROM_HOLD | 10 | 正放默认窗口 X 425～435、Y ±15、Z 35～45 mm |
| 0x14 / 0x15 | FRONT_PLACE_FROM_LEFT / RIGHT | 19 | 含平台取物前缀 |
| 0x16 | FRONT_PICK_HOLD | 10 | 正抓请求窗口同上 |
| 0x17 / 0x18 | FRONT_PICK_PLACE_LEFT / RIGHT | 19 | |
| 0x19 | CARRY | 1 | 4 B 实测升降行程，保持夹持 |

说明：

- 上文 2026-10-29/30 章节中的 7/16/17/18 等步数描述对应冻结旧表 `mdl_arm_demo_config.h` 与当时 PC 序列；当前活动表的正抓/正放步数为 10/19，平台取物前缀随公共 Carry 增加 `common.carry` 步。帧格式、载荷、角度阈值与状态枚举未变。
- 正抓/正放的默认参考 TCP：当前活动表与 PC 公共 Carry 试验默认使用 `[0.430, 0, 0.040]` m（窗口 X 425～435 mm、Y ±15 mm、Z 35～45 mm）；冻结旧表及旧固件使用 `[0.358, 0, 0.092]` m。固件 `firmware.profiles` 区与 PC `carry` 区是两套独立配置，PC 试验参数不得在未经确认时直接导出为固件表。
- 动作点位的唯一配置源为 `Tools/arm_debug/profiles.json`；`export_demo_profile.py --check` 校验活动表与配置一致，`--carry` 重新生成活动表。修改源码、动作表或固件后需重新构建并烧录。
