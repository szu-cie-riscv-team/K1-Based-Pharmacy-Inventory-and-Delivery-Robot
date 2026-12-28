# k1muse_interfaces

`k1muse_interfaces` 定义 K1Muse 上下位机与应用共享的 ROS 2 接口，仅包含消息、Action 与服务定义，没有可执行节点。修改接口后必须同步重建 `k1muse_manager`、`k1muse_web`、`k1muse_communication` 及相关测试，避免新旧生成物混用。

## 目录

| 路径 | 类型 | 内容 |
| --- | --- | --- |
| `action/NavigateToTask.action` | Action | 按命名点位或地图位姿导航 |
| `action/FetchDrug.action` | Action | 多药取送任务（每趟最多 3 盒） |
| `action/SurveyWarehouse.action` | Action | 整仓或指定药品盘点 |
| `action/ArmCommand.action` | Action | 机械臂单步/组合动作 |
| `action/LiftCommand.action` | Action | 升降回零与定高 |
| `action/GraspBox.action` | Action | 旧版兼容类型，当前无独立服务端 |
| `msg/ArmStatus.msg`、`ArmServoStatus.msg` | Message | 机械臂状态、姿态、夹持与舵机遥测 |
| `msg/ChassisStatus.msg` | Message | 底盘状态、速度与原始里程 |
| `msg/LiftStatus.msg` | Message | 升降回零、忙/故障状态与高度 |
| `msg/FetchItem.msg`、`FetchItemResult.msg` | Message | 取药清单项与逐项结果 |
| `msg/WebState.msg`、`WebTeleop.msg` | Message | 网页状态与遥控指令 |
| `srv/WebRequest.srv` | Service | 通用 JSON RPC 请求/响应 |

## Action 定义

### NavigateToTask

- `task_name`：标点名称；`map_id` 为空时绑定 Manager 已加载的地图。
- `use_pose=true` 时要求 `task_name` 为空且提供显式 `map_id` 与 `PoseStamped` 目标。
- 结果 `message` 描述终态；反馈 `distance_remaining`。

### FetchDrug

- Goal：`FetchItem[] items`，每条含规范药名 `drug_name` 与数量 `quantity`；同一单每种药选择一个架层，启用平台交付时整单 1～255 盒，每趟最多 3 盒，关闭时整单最多 3 盒。
- Result：`message`、请求/计划/已取/已交付数量及 `FetchItemResult[] items`；终态以 Action 状态为准。
- Feedback：当前阶段 `stage`、药名、货架/层、计划/已取/已交付数量。

### SurveyWarehouse

- Goal：`map_id`（空为当前地图）、`drug_name`（空为整仓，否则为全部同名架层）。
- Result：`message` 与 `summary_json`（逐层计数摘要）。
- Feedback：`stage`、`shelf_id`、`layer`、`direction`、`attempt`、`provisional_count`。

### LiftCommand

- Goal：`command=HOME(1)` 或 `MOVE_Z(2)`，`target_z_m` 为升降高度（m）。
- Result：`result`、`reject_reason`、`fault_reason`；Feedback 携带最新 `LiftStatus`。

### ArmCommand

- `command` 编号：
  - 单步：`HOME=1`、`MOVE_POSE=3`、`GRIPPER=4`、`GRIP=7`
  - 顶抓/顶放：`TOP_PICK_HOLD=11`、`TOP_PICK_PLACE_LEFT=12`、`TOP_PICK_PLACE_RIGHT=13`、`TOP_PLACE_FROM_HOLD=16`、`TOP_PLACE_FROM_LEFT=17`、`TOP_PLACE_FROM_RIGHT=18`
  - 正抓/正放：`FRONT_PICK_HOLD=22`、`FRONT_PICK_PLACE_LEFT=23`、`FRONT_PICK_PLACE_RIGHT=24`、`FRONT_PLACE_FROM_HOLD=19`、`FRONT_PLACE_FROM_LEFT=20`、`FRONT_PLACE_FROM_RIGHT=21`
  - 托盘独立存放：`PLACE_LEFT=14`、`PLACE_RIGHT=15`；运输保持：`CARRY=25`
- `MOVE_POSE`：`x/y/z` 为 `arm_base` 下 TCP 目标（m，+X 前、+Y 左、+Z 上），`roll/pitch/target_rad` 为姿态角。
- 组合动作：`FRONT_PICK_*` 的 `x/y/z` 为最终抓取 TCP；`TOP/FRONT_PLACE_FROM_*` 的 `x/y/z` 为最终外部释放 TCP；`expected_lift_z_m` 为实测升降行程（仅反馈参考，不是升降请求）。
- Result：`tick_ms`、`exec_state/events/events_valid`、`result/reason/fault_source/diag_code`、`holding/exec_step` 等。
- Feedback：`tick_ms`、`exec_*`、`ArmStatus status`、`holding/exec_step/exec_step_count/exec_progress`。

## Message 字段要点

- `ArmStatus`：时间戳、`tick_ms`、状态/活动命令与序号、`diag_code`、当前/目标笛卡尔 XYZ（`arm_base`，m）、夹爪角、故障位、`extended`、`posture`（`POSTURE_*`）与 `holding`（`HOLDING_EMPTY/CONFIRMED/UNKNOWN`）。`DIAG_HOME_REQUIRED=11` 表示需回零/ HOME。
- `ArmServoStatus`：6 路舵机温度、电压、故障位、电流/负载原始值及反馈年龄与丢帧计数。
- `ChassisStatus`：底盘状态、运动状态码、堵转位与 `wcs_vx/vy/omega`、`wcs_x/y/direction`。
- `LiftStatus`：`is_homed/is_busy/has_fault/fault_reason`、`current_z/target_z`。
- `WebState`：网页会话与导航准备状态快照；`WebTeleop`：带 token、序号的底盘速度指令。

## Service：WebRequest

所有 JSON RPC 共用：

| 字段 | 方向 | 含义 |
| --- | --- | --- |
| `request_id` | 请求 | 调用方关联 ID |
| `client_id`、`token` | 请求 | 客户端身份与控制会话令牌 |
| `operation`、`arguments` | 请求 | 操作名与 JSON 字符串参数 |
| `accepted`、`operation_id`、`error`、`result` | 响应 | 是否受理、操作 ID、错误与 JSON 结果 |

具体操作清单见 `k1muse_manager`、`k1muse_perception`、`k1muse_web` 各自的 README。

## 约定与构建

- 长度单位 m、角度 rad；机械臂命令参考系为 `arm_base`，地图/标点使用 `map` 帧。
- 消息常量与固件协议编号对应；修改前同时核对 `k1muse_communication/src/protocol.cpp` 与上下位机协议。
- 本包只含接口，无运行节点；构建由 `colcon build --packages-select k1muse_interfaces` 完成，接口发布后重建消费者。
