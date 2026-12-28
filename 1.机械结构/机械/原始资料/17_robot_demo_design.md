# robot参数、nav-底盘控制设计

## P7 Source-Backed Status Addendum

This document keeps historical robot-demo design context. The following
source-backed P7 facts supersede older sections where they conflict:

- P2 complete in source/static tests: ai_runtime startup readiness, warmup
  failure reporting, guarded EP scheduling, CPU-worker separation, and
  `custom_yolo` production detector identity are implemented.
- P3 complete/partial in source/static tests: Vision3D uses pointer-backed
  depth views, bbox robust ROI depth, bounded timestamp caches, configurable
  frames, and default non-executable camera/depth-frame output. Base-frame
  output requires TF and, when configured to require lift state, fails closed
  until real lift feedback exists.
- P4/P5 complete in source/static tests: ControlCapabilities, TaskManager
  admission, SystemManager freshness aggregation, stable error mapping, target
  aliases, place aliases, and voice reply policy config are present.
- P6 complete/partial in source/static tests: TaskManager recipe/admission
  helpers and ControlManager capability/manipulation adapter helpers are
  extracted. Fetch/pregrasp/pick recipes or adapters do not prove real grasp or
  lift success; unavailable backends return failure/unsupported.
- P7 complete in this documentation patch only when drift tests pass. It does
  not claim ROS2 `colcon`, board Nav2, `mcu_bridge`, lift, grasp, or full
  camera/audio validation.

本节记录 `历史上位机工程` 中 robot description、
SLAM/Nav、mcu_bridge 对真实机器人运动链路的关键约束。后续设计
`find`、`approach`、`grasp`、`nav`、升降台控制时应以这些参数为基础。

## 参数来源

主要参考文件：

- `k1muse_slam_ros/src/k1muse_description/urdf/musepi_robot.urdf.xacro`
- `k1muse_slam_ros/INTERFACES.md`
- `k1muse_slam_ros/src/k1muse_slam_nav/config/nav2_params.yaml`
- `k1muse_slam_ros/src/k1muse_slam_nav/launch/_sensors.launch.py`
- `k1muse_slam_ros/src/k1muse_slam_nav/launch/nav.launch.py`
- `k1muse_communicate_ros/src/k1muse_mcu_bridge/DESIGN.md`
- `k1muse_communicate_ros/src/k1muse_mcu_bridge/src/cmd_vel_router.cpp`
- `k1muse_communicate_ros/src/k1muse_mcu_bridge/src/odom_publisher.cpp`

## 坐标系与 robot description

当前 URDF 只定义静态 TF 和机器人几何外形，不定义 `ros2_control`、
轮子 joint 或 diff-drive controller。机器人坐标约定符合 REP-103：

```text
+X 前
+Y 左
+Z 上
yaw 逆时针为正
```

当前 TF 链：

```text
map -> odom -> base_footprint -> base_link -> base_laser
                                           -> imu_link
```

发布关系：

- `odom -> base_footprint`：由 `mcu_bridge_node` 根据 MCU 底盘状态发布；
- `base_footprint -> base_link`：由 `robot_state_publisher` 根据 URDF 发布；
- `base_link -> base_laser`：由 `robot_state_publisher` 根据 URDF 发布；
- `base_link -> imu_link`：由 `robot_state_publisher` 根据 URDF 发布；
- `map -> odom`：由 Cartographer 或 AMCL/Nav2 定位链路发布。

URDF 中的关键外参：

```text
base_footprint -> base_link:
  x = 0
  y = 0
  z = 0.07825 m

base_link -> base_laser:
  x = 0.164284 m
  y = 0
  z = 0.084 m
  rpy = 0 0 0

base_link -> imu_link:
  x = 0.164284 m
  y = 0
  z = 0.016 m
  rpy = 0 0 0
```

机器人 footprint：

```text
[[0.198, 0.198], [0.198, -0.198], [-0.198, -0.198], [-0.198, 0.198]]
```

因此底盘近似为 `0.396 m x 0.396 m` 方形。

## 底盘真实控制链路

当前底盘控制不通过 URDF controller，也不通过 `ros2_control`。真实链路是：

```text
Nav2 or ControlManager
  -> /cmd_vel
  -> mcu_bridge_node CmdVelRouter
  -> /mcu/chassis/mov or /mcu/chassis/stop
  -> STM32 MCU
```

硬件串口约束：

```text
/dev/mymcu   -> UART4 /dev/ttyS4, STM32 MCU, 115200 8N1
/dev/mylidar -> UART5 /dev/ttyS5, LD06 LiDAR, 230400 8N1
```

`mcu_bridge_node` 必须独占打开 `/dev/mymcu`。其他节点不应直接访问串口，
只能通过 ROS topic/service/action 间接控制底盘、升降台和后续机械臂。

MCU bridge 当前底盘接口：

```text
Published:
  /mcu/chassis/status
  /odom
  TF: odom -> base_footprint

Subscribed:
  /mcu/chassis/mov
  /cmd_vel    # enable_cmd_vel_output=true 时启用

Services:
  /mcu/chassis/stop
  /mcu/chassis/odom
```

`/cmd_vel` 到 MCU MOV 的转换：

```text
vx = cmd.linear.x
vy = cmd.linear.y
omega = cmd.angular.z

direction = atan2(vy, vx)
v = hypot(vx, vy)
move_cs = 0   # LCS, 局部坐标
```

CmdVelRouter 默认安全参数：

```text
vx_limit = 1.4 m/s
vy_limit = 1.4 m/s
omega_limit = 3.7 rad/s
cmd_vel_timeout_ms = 250
cmd_vel_rate_hz = 20
zero_vel_send_stop = true
enable_cmd_vel_output = false
```

实际运行导航或 ControlManager 简单运动时，必须启动：

```text
mcu_bridge_node --ros-args -p enable_cmd_vel_output:=true
```

否则 `/cmd_vel` 不会被路由到 MCU。

## Nav2 关键设定

Nav2 使用 `base_footprint` 作为机器人底盘 frame：

```text
robot_base_frame = base_footprint
odom_topic = /odom
global_frame = map
local_costmap.global_frame = odom
```

当前没有 EKF：

- IMU 不融合进 `/odom`；
- `/odom` 来自 MCU bridge；
- IMU 只作为 Cartographer 可选输入。

Nav2 controller：

```text
plugin = nav2_mppi_controller::MPPIController
motion_model = Omni
controller_frequency = 5.0 Hz
```

MPPI 限速：

```text
vx_max = 0.35 m/s
vx_min = -0.05 m/s
vy_max = 0.10 m/s
wz_max = 0.80 rad/s
```

Goal checker：

```text
xy_goal_tolerance = 0.15 m
yaw_goal_tolerance = 0.25 rad
```

Costmap footprint 与 URDF 一致：

```text
[[0.198,0.198],[0.198,-0.198],[-0.198,-0.198],[-0.198,0.198]]
```

Local costmap：

```text
global_frame = odom
robot_base_frame = base_footprint
rolling_window = true
width = 3 m
height = 3 m
resolution = 0.05 m
inflation_radius = 0.30 m
```

Global costmap：

```text
global_frame = map
robot_base_frame = base_footprint
resolution = 0.05 m
track_unknown_space = true
inflation_radius = 0.30 m
```

## 启动顺序约束

推荐顺序：

```text
1. mcu_bridge_node
2. _sensors.launch.py
   - LD06 /scan_raw
   - scan self filter /scan
   - robot_state_publisher
   - optional IMU
3. nav.launch.py or slam.launch.py
```

`_sensors.launch.py` 默认会检查 `/odom`。如果 MCU bridge 未启动，传感器
launch 可能失败。`nav.launch.py` 默认跳过该检查以避免板端 ROS graph CLI 慢
导致误失败，但实际导航仍要求 `/odom` 持续有效。

`nav.launch.py` 中的 `enable_cmd_vel_output` 只是兼容参数；真正是否把
`/cmd_vel` 发给 MCU，由 `mcu_bridge_node` 参数 `enable_cmd_vel_output`
决定。

## 对本项目 ControlManager / Vision3D 的设计影响

ControlManager 的真实底盘链路应保持：

```text
ControlManager ExecuteMotion
  -> /cmd_vel
  -> mcu_bridge_node
  -> MCU
```

Nav 任务链路应保持：

```text
ControlManager ExecuteTask(navigate)
  -> Nav2 /navigate_to_pose
  -> Nav2 publishes /cmd_vel
  -> mcu_bridge_node
  -> MCU
```

Stop/latch 必须同时处理：

- cancel 当前 Nav2 goal；
- cancel 当前 ControlManager simple motion；
- 发布零速度或调用 `/mcu/chassis/stop`；
- 进入 latch 状态，等待 reset。

`base_footprint` 与 `base_link` 的 `x/y/yaw` 一致，区别主要是 z：

```text
base_link.z = base_footprint.z + 0.07825 m
```

因此：

- Nav2、costmap、底盘导航使用 `base_footprint`；
- Vision3D、抓取、相机和升降台外参更适合使用 `base_link`；
- approach 阶段只使用目标在 base 坐标下的 `x/y` 距离，因此
  `base_link` 与 `base_footprint` 的 xy 差异可以忽略；
- 后续 grasp 需要目标 z 时，应使用 `base_link` 坐标。

当前 URDF 尚未定义 camera/lift frame。后续应二选一：

1. 在 URDF 中追加固定结构：

   ```text
   base_link -> lift_link -> camera_link -> camera_optical_frame
   ```

   其中 lift 的 z 由状态/动态 TF 表达。

2. 在 `vision3d` 内部先用参数计算动态外参：

   ```text
   base_link -> camera_optical_frame
   translation = fixed_xy + lift_z
   rotation = measured camera mounting rpy + optical frame alignment
   ```

PhaseA demo 可以先采用方案 2，等 lift/mcu_bridge 接入稳定后再把动态 TF
正式纳入 robot description 或单独 tf broadcaster。

MCU protocol 已预留：

```text
Target::ARM
Target::LIFT
```

但当前 `mcu_bridge_node` 只实现 chassis。后续升降台和机械臂控制应扩展
`mcu_bridge` 的 LIFT/ARM 分支，不应新节点直接抢 `/dev/mymcu`。

# find-lift_control_desgin

This document records runtime design notes for making the robot move and act in
real demo flows. It is intentionally focused on practical control flow, message
contracts, and implementation decisions that affect real robot behavior.

## Goal

The `find` flow should support a depth camera mounted on a lift platform. The
camera has a fixed `x/y` offset relative to `base_link`, while its `z` offset
changes according to the lift position:

- `high`
- `mid`
- `low`

During object search, `ControlManager` chooses a lift position, controls the
lift, requests 3D target localization, then uses the target position in
`base_link` to approach the target before later entering `grasp`.

## Current Gap

Current `vision3d` already computes a 3D point from:

1. 2D detection bbox center;
2. depth image;
3. camera intrinsics;
4. optional tf transform into `target_output_frame`.

However, `Target3DResponse` currently carries only one coordinate tuple:

```text
coordinate_frame
x
y
z
distance_m
```

That is not enough for the demo flow because downstream code needs both:

- raw target position in the camera frame, useful for debugging projection and
  depth correctness;
- transformed target position in `base_link`, useful for chassis approach and
  future grasp planning.

## Design Judgment

The design is reasonable and necessary, but the transform must not be
implemented as only `z += lift_height`.

Most depth cameras publish points in an optical frame where axes are usually:

```text
x = right
y = down
z = forward
```

Robot `base_link` is usually:

```text
x = forward
y = left
z = up
```

Therefore the transform from camera to `base_link` must include rotation as well
as translation. The lift only changes the vertical translation component; the
camera mounting orientation and fixed `x/y` offset should remain configured
parameters.

## Recommended Topic Split

The original idea says `ControlManager` publishes:

```text
lift_position: high | mid | low
```

That is workable only if the topic means confirmed current lift state. For real
motion it is safer to separate command and state:

```text
/control/lift_command
/control/lift_position
```

Recommended semantics:

- `/control/lift_command`: desired position published by `ControlManager`;
- `/control/lift_position`: settled/current position published after the lift
  controller or mcu bridge confirms arrival.

If PhaseA cannot yet implement a separate lift controller, then
`/control/lift_position` may be published by `ControlManager`, but it must mean
"the lift is considered settled at this position", not merely "the requested
position".

## Lift Position Message

Prefer a typed manager message rather than `std_msgs/String`.

Recommended message:

```text
std_msgs/Header header
string position        # high, mid, low
float32 z_m            # camera z offset relative to base_link
bool settled           # true only when height is ready for vision3d use
```

If a custom message is too much for the first patch, `std_msgs/String` can be
used temporarily, but the final real path should include `z_m`, timestamp, and
settled state.

## Vision3D Parameters

`vision3d` should declare parameters like:

```yaml
base_frame: "base_link"
camera_fixed_x_m: 0.0
camera_fixed_y_m: 0.0
camera_fixed_z_offset_m: 0.0
camera_roll_rad: 0.0
camera_pitch_rad: 0.0
camera_yaw_rad: 0.0
lift_low_z_m: 0.30
lift_mid_z_m: 0.55
lift_high_z_m: 0.80
lift_position_timeout_ms: 500
```

The exact values must be measured on the robot. The transform used for
localization is:

```text
base_link -> camera_optical_frame
translation = [camera_fixed_x_m, camera_fixed_y_m, camera_fixed_z_offset_m + lift_z_m]
rotation = configured camera mounting roll/pitch/yaw plus optical-frame alignment
```

## Target3DResponse Extension

`Target3DResponse` should keep existing fields temporarily for compatibility,
but add explicit camera and base coordinates:

```text
string camera_frame_id
float32 camera_x
float32 camera_y
float32 camera_z
float32 camera_distance_m

string base_frame_id
float32 base_x
float32 base_y
float32 base_z
float32 base_distance_m
float32 base_xy_distance_m

string lift_position
float32 lift_z_m
bool lift_position_valid
```

Compatibility rule:

- existing `coordinate_frame/x/y/z/distance_m` should represent the transformed
  base-frame output when base transform succeeds;
- camera-frame fields always carry the raw back-projected point.

## Vision3D Runtime Flow

1. Subscribe `/control/lift_position`.
2. Cache latest lift state with timestamp.
3. On `/vision/target_request`, choose the best matching 2D detection.
4. Read registered depth at bbox center/ROI.
5. Back-project depth into camera frame:

   ```text
   camera_x, camera_y, camera_z
   ```

6. Validate lift position freshness:

   - no lift state: fail with `lift_position_unavailable`;
   - stale lift state: fail with `lift_position_stale`;
   - not settled: fail with `lift_not_settled`.

7. Build dynamic transform from configured camera extrinsics plus lift z.
8. Transform camera point into `base_link`.
9. Publish `Target3DResponse` with both camera and base coordinates.

## ControlManager Find Flow

Recommended first real flow:

```text
Find target
  -> choose lift position, default mid
  -> command/wait lift settled
  -> publish TargetRequest
  -> receive Target3DResponse
  -> if not found, try other lift positions if configured
  -> if found, return base-frame target result to TaskManager
```

Lift search order can be configurable:

```yaml
find_lift_search_order: ["mid", "high", "low"]
```

This allows the robot to first try the most generally useful height, then search
from alternate viewpoints.

## Approach Before Grasp

After `find` succeeds, `ControlManager` should use base-frame coordinates:

```text
d_xy = hypot(base_x, base_y)
```

Approach target range:

```text
stop distance: 0.4m - 0.5m
recommended setpoint: 0.45m
```

If `d_xy > 0.5m`, compute a relative base motion:

```text
move_x = base_x * (d_xy - 0.45) / d_xy
move_y = base_y * (d_xy - 0.45) / d_xy
```

Then execute relative chassis motion through the real motion backend. After
motion completes, run `find` again to refresh the target pose before `grasp`.

This second find is important because target position relative to the robot
changes after approach, and odom/control error can accumulate.

## Failure Handling

Stable reasons to add or preserve:

```text
lift_position_unavailable
lift_position_stale
lift_not_settled
camera_transform_unavailable
camera_transform_failed
target_not_found
depth_unavailable
camera_info_unavailable
invalid_depth
projection_failed
approach_distance_invalid
approach_motion_failed
```

`ControlManager` should not continue to approach or grasp if:

- base-frame transform is invalid;
- `base_xy_distance_m` is missing or non-positive;
- lift position is stale;
- target response epoch/request id does not match;
- target is already too close for safe chassis motion.

## Open Decisions

These values must be measured or confirmed before board execution:

- fixed camera `x/y` offset relative to `base_link`;
- lift `low/mid/high` z values;
- camera roll/pitch/yaw mounting orientation;
- whether the camera frame published by the driver is optical frame or already
  robot-aligned;
- exact grasp-ready distance, currently assumed `0.4m - 0.5m`;
- whether lift command/status should be owned by `ControlManager` directly or
  routed through future `mcu_bridge`.

# intent 与模式、提醒、时间问答设计

本节记录语音 intent 体系在机器人实际运行 demo 中的调整方向。当前阶段暂不扩展
TaskManager 的复杂小任务编排，优先把 intent 边界整理干净，让模式切换、提醒、
时间问答、基础动作能够稳定进入各自真实链路。

## 当前阶段原则

- 暂时删除语音关机、语音重启 intent。
- 模式切换成为一等 intent，不再混入 `system_shutdown` / `system_reboot` 这类系统维护语义。
- `reminder` 和 `query` 不进入 TaskManager 运动任务编排。
- 时间、日期、星期、年份问答必须走本地系统时间，不等待 LLM。
- 提醒创建、提醒查询继续由 `reminder_node` 独立订阅 `/voice/intent` 处理。
- TaskManager 当前只处理 action、mode 以及任务语音门控，不做 fetch/grasp 等复杂步骤编排。

语音关机、重启风险较高，且不是 V2 demo 的核心能力。后续如果需要保留，应该作为
SystemManager 的维护接口，并要求更严格的本地确认机制，而不是直接作为普通语音 intent。

## intent 大类

保留 6 个高层 intent 大类：

```text
action      运动、查找、导航、停止、升降台
mode        切换机器人运行模式
query       时间、日期、介绍、简单状态查询
reminder    创建提醒、查看提醒、取消提醒
chat        问候、闲聊
unknown     无法理解、需要重说、不支持
```

其中 `mode` 是新增的一等大类。模式切换属于机器人运行中的正常业务能力，不应和
关机、重启这类系统维护命令混在一起。

## action intent

当前阶段建议保留的 action：

```text
move
rotate
stop
reset
find
navigate
lift
```

暂时不向用户暴露这些 action：

```text
approach
rotate_search
grasp
place
fetch
return_to_user
```

这些属于 TaskManager 后续复杂任务编排内部 step，不应在编排器还没有落地前提前暴露。
例如“去厨房帮我拿瓶子”未来应由 TaskManager 编排为导航、查找、旋转搜索、靠近、
抓取、返回、播报等多个内部 step，而不是让 intent 层直接输出一串底层动作。

## mode intent

用户说法示例：

```text
切换普通模式
进入正常模式
进入警戒模式
打开摔倒检测
进入防火模式
切换低电量模式
```

标准化后的 `IntentLite` 建议为：

```text
intent_name = "mode"
action = "set"
target = "runtime_mode"
value = "normal" | "pose" | "low_power"
```

推荐别名映射：

```text
普通模式 / 正常模式 -> normal
警戒模式 / 看护模式 -> pose
摔倒检测模式 / 姿态检测模式 -> fall
防火模式 / 火焰检测模式 -> normal
低电量模式 / 省电模式 -> low_power
```

如果 ai_runtime 内部仍使用 `pose` 表示摔倒/姿态检测模式，可以在 mapper 或
SystemManager 适配层做别名转换：

```text
fall -> pose
```

语音 intent 层应优先使用用户可理解的 `fall`，不要把用户口径暴露成内部模型名。

TaskManager 收到 `mode` intent 后不执行运动任务，而是转发给 SystemManager 或
runtime mode controller。模式切换结果由 SystemManager 发布状态，TaskManager 再决定是否
允许对应 TTS 播报。

## 删除 shutdown / reboot intent

以下 kind 应从当前语音 intent 白名单中删除：

```text
system_shutdown
system_reboot
```

需要同步更新的位置：

```text
k1muse_voice_intent/src/llm_response_validator.cpp
k1muse_voice_intent/src/llm_intent_mapper.cpp
k1muse_voice_intent/src/fast_intent.cpp
k1muse_voice_intent/config/intent.real_k1.yaml
k1muse_voice_intent/test/*
```

删除后，用户说“关机”“重启”时不得执行真实系统操作。建议输出：

```text
intent_name = "unknown"
action = "unsupported"
target = "system_power"
reply = "当前不支持语音关机或重启。"
```

该回复可由 intent node 或 query responder 直接进入 TTS，不进入 TaskManager 运动任务链。

## reminder intent

提醒能力保留并增强。推荐格式：

```text
intent_name = "reminder"
action = "create" | "list" | "cancel"
target = 提醒内容
value = 时间表达或完整原句
```

示例：

```text
三分钟后提醒我关火
十分钟后提醒我喝水
明天上午提醒我吃药
下午三点提醒我开会
查看提醒
取消提醒
```

处理边界：

- `intent_node` 负责从语音中提取 `reminder` intent。
- `reminder_node` 订阅 `/voice/intent`，负责解析时间、写入数据库、到时发布 TTS。
- TaskManager 不参与提醒计时和提醒触发。

需要增强的解析能力：

```text
N 分钟后
N 秒后
N 小时后
今天/明天/后天
上午/中午/下午/晚上
几点
几点几分
```

如果没有明确时间表达，当前可继续默认 5 分钟后提醒，但 TTS 应明确告知：

```text
好的，我会在五分钟后提醒你。
```

## query intent：时间、日期、星期、年份

时间日期问答必须走本地系统时间，不应等待 LLM，也不应进入 TaskManager。

推荐 query action：

```text
time       现在几点
date       今天几月几号
weekday    今天星期几
year       今年几年
datetime   当前完整日期时间
introduce  自我介绍/能力介绍
```

标准化后的 `IntentLite`：

```text
intent_name = "query"
action = "time" | "date" | "weekday" | "year" | "datetime" | "introduce"
target = "system_clock" 或 "self"
```

示例回答应由本地 query responder 根据系统时间生成：

```text
现在是 14 点 35 分。
今天是 2026 年 6 月 28 日。
今天是星期日。
今年是 2026 年。
现在是 2026 年 6 月 28 日星期日，14 点 35 分。
```

注意：系统部署时应保证板端时区为 `Asia/Shanghai`，否则提醒和时间问答都会出现偏差。

## intent kind 白名单建议

替换当前包含关机/重启的 kind 列表，建议为：

```text
move
stop
reset
rotate
lift
find
navigate
mode_set
query_introduce
query_time
query_date
query_weekday
query_year
query_datetime
reminder_create
reminder_list
reminder_cancel
chat
ask_repeat
unsupported
unknown
```

其中：

- `mode_set` 映射为 `intent_name=mode, action=set`；
- `query_*` 映射为 `intent_name=query`；
- `reminder_*` 映射为 `intent_name=reminder`；
- `unsupported` 用于明确不支持的高风险请求，例如语音关机、语音重启；
- `unknown` 用于模型无法理解或槽位不足。

## 路由建议

推荐运行路由：

```text
ASR text
  -> fast_intent first
  -> local query/reminder/mode/action rules
  -> LLM fallback only for ambiguous natural language
  -> IntentLite
```

各类 intent 的后续链路：

```text
action(move/rotate/stop/reset/find/navigate/lift)
  -> TaskManager
  -> ControlManager

mode(set)
  -> TaskManager 或 SystemManager adapter
  -> SystemManager / ai_runtime mode controller

reminder(create/list/cancel)
  -> ReminderNode
  -> /voice/tts/text

query(time/date/weekday/year/datetime/introduce)
  -> local query responder
  -> /voice/tts/text

chat
  -> intent node 或 TTS path

unknown/unsupported
  -> short TTS reply
```

## 实施顺序

推荐先做 intent 清理，不做 TaskManager 复杂编排：

1. 删除 `system_shutdown`、`system_reboot` 的 fast rule、LLM kind、mapper、prompt 和测试。
2. 增加 `mode_set`，支持普通、警戒、摔倒检测、防火、低电量模式。
3. 增加 `query_date`、`query_weekday`、`query_year`、`query_datetime`。
4. 增强 reminder parser，覆盖常用中文相对时间和日历时间。
5. 增加本地 query responder，直接读取系统时间并发布 TTS。
6. TaskManager 暂时只接 action/mode，不实现 fetch/grasp 等复杂任务编排。

# manipulation/grasp 接入与 mcu_bridge 统一设计

本节记录 `历史抓取工程` 中机械臂、升降台、夹爪控制能力如何对齐当前
`final` 项目。目标不是把该目录整体覆盖进当前工程，而是吸收其中已经验证过的真实控制能力、
标定参数和规划逻辑，并让它服从当前项目的 TaskManager / ControlManager / Vision3D /
mcu_bridge 架构。

## 结论

可以接入，并且应该接入，但必须做结构调整：

```text
当前项目保留：
  TaskManager
  ControlManager
  Vision3D
  SystemManager
  历史上位机工程/mcu_bridge

从 grasp 吸收：
  机械臂/升降台/夹爪协议
  已标定 grasp profile
  lift z 换算规则
  pick/place 任务执行顺序
  STM32 result/status 等待与容错策略
```

不应直接合并的部分：

```text
grasp/k1muse_task_manager
grasp 里的旧 find topic 设计
grasp 里的旧 k1muse_control_manager 包整体
grasp 里的 mock-first launch/config
```

当前项目已有真实 TaskManager、ControlManager、Nav2、mcu_bridge、Vision3D 链路。`grasp`
目录中的同名或相近包只应作为能力来源，不应替换当前项目已有架构。

## 分阶段接入策略

推荐两阶段迁移。

### Phase 1：ControlManager 直接集成 manipulation 能力

短期为了尽快让 demo 跑通，可以在当前 `k1muse_control_manager` 内部加入 manipulation
backend：

```text
ControlManager
  -> ManipulationTaskExecutor
  -> DirectStm32ManipulationClient
  -> SerialTransport
  -> STM32
```

该阶段允许复用 `grasp` 当前 direct UART 能力，但必须满足：

- direct UART backend 只能作为临时 backend；
- 不能和 `mcu_bridge` 同时打开同一个物理串口；
- launch/yaml 中必须能显式选择 backend；
- 默认真实机器人长期配置不应依赖 direct UART。

推荐参数：

```yaml
manipulation_backend: direct_stm32_uart
manipulation_serial:
  port: /dev/ttyS2
  baud_rate: 115200
```

如果确认 ARM/LIFT 和底盘 MCU 使用同一个串口，则 Phase 1 只能用于单独 bring-up，不应和
正式底盘运行同时启动。

### Phase 2：统一到 历史上位机工程/mcu_bridge

长期正式架构必须由 `mcu_bridge` 独占 STM32 串口，ControlManager 不再直接打开串口：

```text
ControlManager
  -> McuBridgeManipulationClient
  -> mcu_bridge ROS action/service/topic
  -> STM32
```

`mcu_bridge` 负责：

- 串口独占；
- ARM/LIFT/CHASSIS 协议帧编码；
- seq 匹配；
- status/result 解码；
- 超时、fault、stop_all；
- 向上层提供稳定 ROS 接口。

ControlManager 负责：

- 任务决策；
- find/lift 搜索顺序；
- grasp profile 选择；
- 坐标转换；
- 调用 mcu_bridge 完成 lift、arm、gripper 动作；
- 调用 Nav2 或底盘 motion 完成靠近/对齐。

## mcu_bridge 需要扩展的接口

当前 `历史上位机工程` 的 mcu_bridge 已承担底盘 `/cmd_vel`、`/odom`、chassis stop 等能力。
后续应扩展 ARM/LIFT/GRIPPER，而不是让 ControlManager 直接访问串口。

推荐接口：

```text
Actions:
  /mcu/arm/home
  /mcu/arm/move_pose
  /mcu/arm/gripper
  /mcu/lift/home
  /mcu/lift/move_z
  /mcu/lift/clear_fault

Services:
  /mcu/stop_all
  /mcu/arm/stop
  /mcu/lift/stop
  /mcu/chassis/stop

Topics:
  /mcu/arm/status
  /mcu/lift/status
  /mcu/chassis/status
  /odom
```

`move_pose` goal 至少包含：

```text
float32 x
float32 y
float32 z
float32 roll
float32 pitch
builtin_interfaces/Duration timeout
```

`gripper` goal 至少包含：

```text
float32 angle_rad
builtin_interfaces/Duration timeout
```

`lift/move_z` goal 至少包含：

```text
float32 z_m
builtin_interfaces/Duration timeout
```

状态 topic 应保留下位机关键字段：

```text
is_busy
has_fault
is_homed
current_z
target_z
current_x/current_y/current_z
current_gripper_rad
active_cmd
active_seq
diag_code
fault_flags 或 fault_reason
```

`mcu_bridge` 内部可以吸收 `grasp/k1muse_control_core` 里的协议编码/解码逻辑，但对外不应暴露
裸协议帧。对上层只暴露 ROS action/service/topic。

## find 阶段的 lift 搜索流程

find 阶段由 ControlManager 控制升降台高度，再请求 Vision3D。默认先高视角找目标：

```text
find target
  -> lift high 0.45 m
  -> wait lift settled
  -> publish /control/lift_position
  -> publish /vision/target_request
  -> wait /vision/target_3d_response
  -> found: return target result
  -> not found: lift mid 0.26 m
  -> repeat
  -> not found: lift low 0.08 m
  -> repeat
  -> still not found: fail target_not_found
```

推荐配置：

```yaml
find_lift_search_order: ["high", "mid", "low"]

lift_positions:
  high: 0.45
  mid: 0.26
  low: 0.08

find_lift_settle_timeout_ms: 8000
find_vision_timeout_ms: 3000
```

`/control/lift_position` 表示当前已确认的升降台位置，不表示单纯命令：

```text
std_msgs/Header header
string position        # high, mid, low
float32 z_m
bool settled
```

Vision3D 只应使用 `settled=true` 且时间新鲜的 lift position 计算相机外参。这样可以避免
相机还在升降过程中就计算 3D 坐标。

## grasp 阶段的 base_link 坐标输入

目标设计是：ControlManager 在 grasp/pick 时只需要接收一个基于 `base_link` 的目标坐标，
即可完成抓取。

推荐扩展当前 `ExecuteTask` goal：

```text
bool has_target_pose
string target_frame_id      # expected: base_link
float32 target_x
float32 target_y
float32 target_z
float32 place_x
float32 place_y
float32 place_z
```

pick 示例：

```text
task_type = "pick"
target_class = "bottle"
target_id = "side"
has_target_pose = true
target_frame_id = "base_link"
target_x = ...
target_y = ...
target_z = ...
```

ControlManager 内部流程：

```text
base_link target xyz
  -> tf2 转到 base_footprint / chassis ground frame
  -> 选择 object profile: bottle.side / box.top / umbrella.top
  -> k1_plan_pickup(target_in_chassis, geometry, profile)
  -> 得到 lift_target_z、pregrasp_pose、grasp_pose、retreat_pose
  -> 如需要，执行小范围底盘最终对齐
  -> lift_move_z
  -> arm pregrasp
  -> arm grasp
  -> gripper close
  -> carry pose
```

注意：`grasp` 原文档里的 `target_z` 是目标 TCP 相对地面的高度；Vision3D 输出的
`base_link.z` 是相对 `base_link` 原点。ControlManager 必须用 tf2 或已知外参转换到
`base_footprint`/地面坐标，不应直接把 `base_link.z` 当作地面高度。

如果临时使用固定偏置，可按当前 robot description：

```text
base_footprint -> base_link z = 0.07825 m
target_ground_z = target_base_link_z + 0.07825
```

正式实现应优先使用 tf2。

## grasp 内部底盘对齐边界

`k1_plan_pickup()` 能计算 `chassis_delta_x/y`，但不应让 grasp 阶段承担长距离导航。

推荐边界：

```yaml
grasp_final_align_enabled: true
grasp_final_align_max_distance_m: 0.20
grasp_final_align_max_yaw_rad: 0.35
```

语义：

- 大范围移动由 nav 或 approach 阶段完成；
- grasp 只允许最后 20 cm 内的小范围对齐；
- 如果目标超出范围，grasp 返回 `target_out_of_grasp_range`；
- 失败后由 TaskManager/ControlManager 上层决定是否重新 find 或重新 approach。

## 包名与节点名调整方案

`grasp` 作为目录名和功能名过于笼统，且容易让人误解为只包含夹爪动作。实际内容包含：

- 机械臂；
- 升降台；
- 夹爪；
- STM32 协议；
- object profile；
- pick/place 规划；
- 执行策略。

推荐统一改为 `manipulation` 命名。

迁移命名表：

```text
原名称                                  新名称
grasp/                                  manipulation/
k1muse_control_core                     k1muse_manipulation_core
grasp_profiles.yaml                     manipulation_profiles.yaml
GraspProfileStore                       ManipulationProfileStore
GraspTaskExecutor                       ManipulationTaskExecutor
Stm32ActuatorClient                     DirectStm32ManipulationClient
DeviceSession                           ManipulationDeviceSession
control_manager_real.launch.py          不保留独立 launch，合入 robot bringup
control_manager_mock.launch.py          不保留真实链路，测试中使用 test double
grasp task_type                         pick 的兼容 alias，正式接口不用 grasp
release task_type                       debug/manual only，正式放置使用 place
```

当前项目中已有 `k1muse_control_manager`，因此不应引入另一个同名 control manager 包。
机械臂/升降台能力应作为当前 ControlManager 的一个内部模块：

```text
k1muse_control_manager/
  include/k1muse_control_manager/manipulation/
  src/manipulation/
  config/manipulation_profiles.yaml
```

如果需要保留纯算法/协议核心包，使用：

```text
k1muse_manipulation_core
```

该包只放无 ROS 或弱 ROS 依赖的内容：

```text
profile validation
pickup/place planner
pick/place FSM
geometry helpers
```

当 Phase 2 统一到 mcu_bridge 后，协议编码/解码应迁移到 `mcu_bridge` 或其内部共享库。
`k1muse_manipulation_core` 应保留抓取规划，不再直接拥有串口协议所有权。

## 与当前项目接口的最终目标

最终外部调用只需要面对当前项目的统一 ControlManager：

```text
TaskManager
  -> ExecuteTask(find)
  -> ControlManager performs high/mid/low lift search
  -> Vision3D returns base_link target
  -> TaskManager or ControlManager sends ExecuteTask(pick) with target pose
  -> ControlManager executes manipulation through mcu_bridge
```

对外不暴露 `grasp` 旧包、不暴露裸 STM32 串口、不暴露下位机协议帧。

## 推荐实施顺序

1. 将 `grasp` 的核心规划和 profile loader 按 manipulation 命名迁入当前项目。
2. 扩展 `ExecuteTask` goal，支持 `target_frame_id`、`target_x/y/z`、`place_x/y/z`、`has_target_pose`。
3. 为 ControlManager 增加 `ManipulationTaskExecutor`，先接 direct STM32 backend。
4. 实现 find 阶段 high/mid/low lift 搜索，并发布 settled `/control/lift_position`。
5. 让 Vision3D 使用 settled lift position 计算 base_link 目标坐标。
6. 实现 pick 接收 base_link 坐标并调用 planner 计算 lift/arm/gripper 动作。
7. 在 历史上位机工程/mcu_bridge 中加入 ARM/LIFT/GRIPPER action/service/status。
8. 将 ControlManager manipulation backend 从 `direct_stm32_uart` 切换为 `mcu_bridge`。

# intent vNext：导航、复合任务与提醒 LLM 设计

本节记录对当前 intent 能力的补充研究。当前实现已经有 `IntentLite.location` 字段，
TaskManager 也能把 `action=navigate` 发送给 ControlManager，但 voice intent 侧尚未完整支持
“去厨房”“去客厅”等导航命令，也不能表达“去厨房帮我拿瓶子”这种包含地点、目标物和后续动作的
复合命令。

## 当前限制

当前 LLM intent 输出 schema 只有：

```json
{"kind":"","direction":"","target":"","reply":""}
```

这导致几个问题：

- 没有 `location` 字段，无法表达“厨房”“客厅”等导航目标。
- 没有 `object` / `target_object` 与 `location` 的分离，无法表达“厨房里的瓶子”。
- 没有 high-level task kind，无法表达“拿来”“取回”“送过去”这类复合任务。
- `reminder_create` 只有一个 `target` 文本，当前很多提醒创建来自 fast intent 的原句抽取，确认话术和提醒内容都比较生硬。
- fast intent 的 extractive find 会把“帮我拿瓶子”映射成 `find`，这对 PhaseA 可接受，但未来会压制真正的 fetch 任务。

因此，下一版 intent 需要从“单动作分类器”升级为“高层任务语义解析器”。LLM 仍不直接编排底层步骤，
只负责输出稳定结构化意图。

## 可行性判断

### 简单导航命令可直接支持

“去厨房”“去客厅”“到卧室”这类命令可以直接映射成：

```text
intent_name = "action"
action = "navigate"
target = normalized_location
location = normalized_location
value = original_location_text
```

示例：

```text
用户：去厨房
IntentLite:
  intent_name = action
  action = navigate
  target = kitchen
  location = kitchen
  value = 厨房
```

当前 ControlManager 已支持 `ExecuteTask(task_type=navigate)`，并能从 nav region map 中解析
`kitchen`、`living_room` 等目标点。因此简单导航 intent 的实现难度较低。

### 复合命令需要高层 task intent

“去厨房帮我拿瓶子”不应让 LLM 输出多个底层步骤，例如 `navigate -> find -> approach -> pick`。
这会把任务编排责任错误放到语音模型里，且无法可靠处理中途失败、重试、alert、stop/reset。

正确做法是让 intent 输出高层复合任务：

```text
intent_name = "task"
action = "fetch"
target = bottle
location = kitchen
value = original_user_text
```

TaskManager 后续再把 `fetch` 编排为：

```text
navigate_to(kitchen)
-> find_target_3d(bottle)
-> approach_target
-> pick
-> return/report
```

当前阶段 TaskManager 暂不实现复杂编排，因此 `fetch` 可以先进入“已识别但暂不支持”的受控路径：

```text
intent_name = "task"
action = "fetch"
target = bottle
location = kitchen
reply = "我理解你想让我去厨房拿瓶子，但当前版本还不能完成拿取任务。"
```

这样做的价值是：先把语义识别体系设计正确，后续 TaskManager 编排落地时不用重新改 intent。

### reminder 可从 fast-first 改为 LLM semantic-first

提醒创建当前 fast intent 的优点是快、离线、确定；缺点是内容抽取和回复都生硬。

下一版建议：

- `reminder_list`、非常短的“查看提醒”继续走 fast；
- `reminder_create` 默认进入 LLM semantic path；
- LLM 输出结构化时间、提醒内容和自然确认语；
- 如果 LLM 不可用或输出无效，再回退到 fast extractive reminder。

这不会破坏提醒的可靠性，因为最终写库和到时提醒仍由 `reminder_node` 和本地 parser 执行。LLM 只做
语义抽取和话术优化，不直接负责计时。

## vNext LLM schema

建议把 LLM 输出 schema 扩展为固定 JSON：

```json
{
  "kind": "",
  "action": "",
  "target": "",
  "location": "",
  "time_text": "",
  "reminder_text": "",
  "reply": ""
}
```

字段语义：

```text
kind           action | task | mode | query | reminder | chat | unsupported | unknown
action         move | rotate | stop | reset | find | navigate | fetch | set | create | list | cancel | time | date | weekday | year | datetime | introduce
target         object id or general target, e.g. bottle, cup, medicine
location       normalized location id, e.g. kitchen, living_room, bedroom
time_text      reminder time expression, e.g. 三分钟后, 明天下午三点
reminder_text  reminder content after removing time and command words, e.g. 关火, 喝水, 吃药
reply          short Chinese reply for TTS
```

对当前 `IntentLite` 的映射：

```text
IntentLite.intent_name = kind
IntentLite.action = action
IntentLite.target = target
IntentLite.location = location
IntentLite.value =
  reminder: time_text + "|" + reminder_text, or original utterance if compatibility is needed
  navigate/fetch: original user text or normalized auxiliary value
```

如果不想在 `value` 中复用字符串拼接，后续应新增专门消息字段或新增 `IntentSemantic.msg`：

```text
string time_text
string reminder_text
string normalized_target
string normalized_location
string original_text
```

短期为了减少接口改动，可以先用 `IntentLite` 现有字段承载。

## 导航地点归一化

地点不应完全写死在 prompt 中，应由配置提供别名表，并与 nav region map 保持一致。

推荐配置：

```yaml
location_aliases:
  kitchen: ["厨房", "厨区", "做饭的地方"]
  living_room: ["客厅", "大厅", "沙发那边"]
  bedroom: ["卧室", "房间", "睡觉的地方"]
```

LLM 可以输出中文地点，但 mapper 必须归一化：

```text
厨房 -> kitchen
客厅 -> living_room
living room -> living_room
```

如果地点无法归一化：

```text
intent_name = unknown
action = ask_repeat
reply = "我还不知道这个地点，请换成厨房、客厅或卧室。"
```

如果地点已归一化但 nav map 中没有该 region：

```text
intent_name = action
action = navigate
location = normalized_location
```

由 ControlManager 返回 `REGION_NOT_FOUND`，TaskManager 再播报“还没有配置这个地点”。

## 复合命令分类规则

推荐分类：

```text
去厨房
  -> kind=action, action=navigate, location=kitchen

去厨房找瓶子
  -> kind=task, action=find_at_location, target=bottle, location=kitchen

去厨房帮我拿瓶子 / 去厨房把瓶子拿来
  -> kind=task, action=fetch, target=bottle, location=kitchen

把瓶子拿来
  -> kind=task, action=fetch, target=bottle, location=""

找瓶子
  -> kind=action, action=find, target=bottle
```

`find_at_location` 是一个可选高层任务，后续可编排为 `navigate -> find`，不包含抓取。
`fetch` 包含抓取和返回，是更高风险、更复杂的任务。

在 TaskManager 复杂编排未实现前：

- `navigate` 可以真实执行；
- `find` 可以真实执行；
- `find_at_location` 和 `fetch` 应被识别，但返回“当前版本暂不支持完整任务”，不能 fake success。

## reminder vNext 设计

提醒创建推荐从当前 fast-first 调整为：

```text
ASR text
  -> safety fast rules first
  -> reminder_list fast
  -> if reminder_create candidate:
       route to LLM semantic reminder parser
  -> if LLM valid:
       publish reminder intent with time_text/reminder_text
  -> if LLM invalid/unavailable:
       fallback to fast extractive reminder
  -> reminder_node parses/stores/reminds locally
```

LLM 输出示例：

```json
{
  "kind": "reminder",
  "action": "create",
  "target": "",
  "location": "",
  "time_text": "三分钟后",
  "reminder_text": "关火",
  "reply": "好的，我会在三分钟后提醒你关火。"
}
```

复杂示例：

```json
{
  "kind": "reminder",
  "action": "create",
  "target": "",
  "location": "",
  "time_text": "明天下午三点",
  "reminder_text": "开会",
  "reply": "好的，我会在明天下午三点提醒你开会。"
}
```

`reminder_node` 仍应基于本地 parser 计算 `run_at_iso`。LLM 不输出绝对时间，避免模型产生错误日期。
如果后续需要 LLM 输出标准时间，也必须由本地代码二次校验，不可信任模型直接写库。

提醒到期播报仍由本地模板或预置 wav/TTS 生成：

```text
提醒您：{reminder_text}
```

LLM 只优化创建时的确认语，不参与到期提醒触发。

## fast intent 与 LLM intent 的职责边界

fast intent 继续负责：

```text
stop / 急停
非常短的 move/rotate/lift
query_time/date 等本地问答
reminder_list
chat greeting/thanks/bye
```

LLM intent 负责：

```text
navigate with location
find with flexible object wording
find_at_location
fetch
mode_set 的自然语言变体
reminder_create 的时间与内容抽取、确认语润色
```

关键安全规则：

- 长文本里出现 move/rotate/lift，不应直接执行简单动作；
- stop 永远 fast 优先；
- fetch/find_at_location 在 TaskManager 未实现前不能执行假成功；
- reminder LLM 失败时允许回退 fast，但必须保留本地 parser 校验。

## 实施顺序建议

1. 扩展 LLM validator schema，允许 `action/location/time_text/reminder_text`。
2. 增加 location alias config，并在 mapper 中归一化中文地点到 nav region key。
3. 增加 `navigate` LLM/fast 支持，使“去厨房”输出真实 `action=navigate`。
4. 增加 `task/fetch` 和 `task/find_at_location` 识别，但先走 unsupported/待实现路径。
5. 调整 reminder route policy：`reminder_create` 优先 LLM，失败再 fast fallback。
6. reminder intent 映射时保留 `time_text` 与 `reminder_text`，由 reminder_node 本地解析时间并写库。
7. 后续 TaskManager 编排落地后，再让 `fetch` 进入真实任务链。

# fetch object 动作编排历史评审（已由后文收敛版覆盖）

本节用于评审外部参考方案《Fetch Object Task 任务编排与 Control 执行编排设计 V0.1》，并将其中可落地的部分改写为 K1MUSE 当前项目适用的动作编排设计。

## 总体结论

参考方案方向正确，可以作为 `fetch_object` 大任务的上层骨架，但不能原样接入当前项目。

可保留的核心思想是：

- LLM 只负责语义理解，不直接输出底盘、升降台、机械臂等底层动作；
- TaskManager 负责任务级编排、任务锁、任务上下文、异常恢复和语音反馈；
- ControlManager 负责真实执行能力，将任务步骤转化为 nav、vision3d、lift、base、manipulation、mcu_bridge 的具体调用；
- `find`、`approach`、`grasp` 必须闭环执行，不能出现 fake success；
- 所有真实动作必须有 timeout、cancel、failure reason、retry limit；
- search angle、lift height、approach distance、retry count 等策略应配置化。

需要重构的部分是：

- 不新增独立 `/skills/*` action server 层。当前项目已经有 ControlManager，新增 SkillExecutor 会重复一层执行框架，增加接口和调试成本；
- SystemManager 不作为普通任务 gatekeeper。SystemManager 负责发布系统模式、健康状态、运行状态，TaskManager 根据这些状态决定是否接受任务、是否请求模式切换确认；
- `AcquireObject` 不作为一个大黑盒交给 ControlManager。TaskManager 负责大流程编排，ControlManager 只提供可验证的真实执行原子能力或小型复合能力；
- `ApproachObject` 的目标距离不能固定为 `0.70m`，应由 manipulation profile、目标类别、base_link 坐标、机器人几何和抓取方式共同决定；
- `stable_frames=3` 不能作为硬要求。K1 板端 vision EP 串行运行时，连续多帧确认可能显著增加 find 耗时，应作为可配置项，MVP 默认 1-2 次确认。

## 与当前项目边界的最终匹配

当前项目采用以下边界：

```text
voice intent / LLM intent
  -> TaskManager
       - 任务准入
       - 模式确认
       - 大任务 recipe
       - TaskContext
       - stop/reset/alert latch
       - TTS 反馈控制
  -> ControlManager
       - navigate
       - find_target_with_lift_search
       - approach_target
       - refine_target_pose
       - pick_at_base_pose
       - return_to_pose
       - place_or_hold
  -> nav / vision3d / mcu_bridge / manipulation
```

TaskManager 不直接控制底盘、升降台、机械臂。

ControlManager 不理解完整自然语言任务，也不决定“去厨房帮我拿瓶子”这种高层目标的步骤顺序。

SystemManager 不直接阻止普通任务，但会发布模式、健康、fault、emergency 状态。TaskManager 使用这些信息做任务准入和确认。

## TaskManager 的 fetch recipe

`fetch_object` 应作为 TaskManager 内部的 recipe 状态机，而不是单个 action。

推荐状态如下：

```text
PREPARE_TASK
NAVIGATE_TO_SOURCE
SEARCH_OBJECT
APPROACH_OBJECT
REFINE_TARGET_POSE
PICK_OBJECT
RETURN_TO_RECIPIENT
DELIVER_OBJECT
CLEANUP
```

异常状态沿用 manager 顶层任务状态：

```text
IDLE
PENDING_CONFIRM
EXECUTING
CANCELLING
LATCHED
ALERT_HANDLING
RECOVERING
DONE
FAILED
```

也就是说，`fetch_object` 的细节步骤不替代现有 TaskManager 顶层状态机，而是作为 `EXECUTING` 内部的 recipe step。

### TaskContext

`fetch_object` 需要持久化一个任务上下文，用于恢复、失败诊断和跨步骤传递结果。

建议字段：

```text
task_id
trace_id
request_id
epoch
intent_text
task_type = fetch_object
current_step
target_text
target_class_candidates
source_location_text
source_location_key
return_pose
recipient_mode
active_target_3d
active_target_frame
active_target_distance_m
active_detection_id
active_track_id
lift_position
search_retry_count
approach_retry_count
pick_retry_count
object_held
latched_reason
last_failure_code
last_failure_reason
```

`return_pose` 在任务开始时记录。MVP 不依赖动态 person tracker，先返回任务开始时的用户附近位置。

`active_target_3d` 必须来自当前 request/epoch 对应的 vision3d response。不能用历史缓存伪造当前目标。

## ControlManager 原子能力

ControlManager 应暴露或内部实现以下真实执行能力。

### navigate

输入：

```text
location_key: kitchen / living_room / bedroom 等
```

行为：

- 从 nav map json 或 ControlManager region alias 中解析目标点；
- 调用 nav action；
- 监控导航状态；
- 超时、失败、取消时返回明确 result code；
- 不负责后续找物和抓取。

中文地点归一化仍由 TaskManager 或 intent mapper 完成，例如：

```text
厨房 -> kitchen
客厅 -> living_room
```

### find_target_with_lift_search

输入：

```text
target_class_candidates
source_location_key
search_policy
```

行为：

1. 发布 lift position：`high`；
2. 等待升降台到位或等待配置的 settle 时间；
3. 发布 vision3d target request；
4. 如果找到目标，返回 `Target3DResponse`；
5. 如果未找到，执行 yaw scan；
6. high 搜索失败后切换到 `mid`；
7. mid 搜索失败后切换到 `low`；
8. 所有策略失败后返回 `NOT_FOUND`。

推荐高度：

```text
high = 0.45m
mid  = 0.26m
low  = 0.08m
```

MVP yaw scan 不宜过多，建议默认：

```text
0, -45, 45, 90, -90
```

后续可以扩展到更完整扫描，但必须受 timeout 和 retry limit 约束。

### approach_target

输入：

```text
target base_link x/y/z
target distance_m
target class
approach_profile
```

行为：

- 根据目标在 `base_link` 下的 x/y 计算底盘靠近策略；
- 靠近目标到抓取可达范围；
- 目标距离不能写死为 `0.70m`；
- 默认距离应来自 grasp/manipulation profile；
- 当前没有 profile 时，可使用保守默认距离 `0.45m-0.55m`；
- 到位后必须停止底盘并返回真实状态。

`approach_target` 不做抓取。

### refine_target_pose

输入：

```text
target_class_candidates
current robot pose
current lift_position
```

行为：

- 靠近目标后重新发起 vision3d request；
- 获取新的 `base_link` 下目标坐标；
- 校验 request_id/epoch；
- 返回新的 target pose。

这里不恢复旧的“全局 detection 过期删除”设计。vision pipeline 不应因为通用过期策略丢弃正常结果。

但抓取前必须使用当前请求的新结果，不能用靠近前的旧坐标直接抓取。

### pick_at_base_pose

输入：

```text
target_class
target_x_base
target_y_base
target_z_base
target_distance_m
grasp_profile_key
```

行为：

- ControlManager 将 base_link 目标坐标交给 manipulation；
- manipulation 根据 target class/profile 选择机械臂、夹爪、升降台动作；
- 底层 actuator 指令最终应统一走 mcu_bridge；
- 抓取成功必须来自真实反馈或保守验证，不能直接假定成功。

MVP 如果还没有可靠抓取验证，可以返回：

```text
PICK_UNVERIFIED
```

但不能返回 success。

### return_to_pose

输入：

```text
return_pose
```

行为：

- 调用 nav 回到任务开始时记录的位置；
- 不依赖动态用户跟踪；
- 失败时返回明确错误。

### deliver_object / place_or_hold

MVP 不建议直接实现复杂 handover。

推荐顺序：

1. 如果已有经过标定的安全放置点，执行 `place_near_user`；
2. 如果没有安全放置点，回到用户附近后保持夹持，并播报“已返回，请取走物品”；
3. 不允许在未标定位置随意释放物体。

`handover`、人手检测、动态递交属于后续版本。

## LLM TaskSpec 与 intent 输入

LLM 不输出底层动作序列，只输出语义任务。

推荐 fetch intent 结构：

```json
{
  "kind": "task",
  "action": "fetch",
  "target": "瓶子",
  "location": "厨房",
  "class_candidates": ["bottle", "cup"],
  "reply": "好的，我去厨房找瓶子。"
}
```

TaskManager 接收后做：

```text
location 中文归一化
target class candidates 归一化
模式与能力检查
创建 TaskContext
创建 FetchObjectRecipe
```

LLM 不允许输出：

```text
rotate 45 degrees
lift high
move forward 0.5m
gripper close
```

这些动作只能由 TaskManager/ControlManager 根据策略和传感器反馈生成。

## 与模式和安全的关系

普通 fetch/find/approach/grasp 任务默认需要 `normal` 模式。

如果当前在 `pose`、`low_power` 等模式，TaskManager 应：

1. 判断当前模式是否支持任务；
2. 不支持时设置 TTS gate 为 `refuse`；
3. 播放预置 wav：“当前模式不支持，是否切换普通模式？”；
4. 进入问答管线等待确认；
5. 用户确认后请求 SystemManager 切换模式；
6. 切换成功后再开始 recipe；
7. 用户未确认或拒绝则取消任务并播放“未确认，已取消任务”。

SystemManager 只发布当前模式和健康状态，不直接替 TaskManager 决定 fetch 是否执行。

## stop、reset、alert 对 fetch 的影响

### stop

用户说“停止”时：

- TaskManager 立刻进入 `LATCHED`；
- ControlManager cancel 当前动作；
- 当前 TaskContext 保留；
- 底盘、升降台、机械臂进入安全停止；
- 不丢弃任务上下文。

### reset

用户后续说“继续任务”或等价表达时：

- TaskManager 使用 reset 语义恢复锁存任务；
- 从可恢复 step 继续；
- 如果当前 step 不可安全恢复，则回退到上一个安全 step，例如重新 `SEARCH_OBJECT` 或 `REFINE_TARGET_POSE`。

项目中不再单独设计 continue 指令，避免 reset/continue 语义重叠。

### alert

检测到摔倒或火焰 alert 时：

- 如果存在当前任务，TaskManager 锁存原任务；
- 进入 alert handling；
- 询问用户是否需要帮助；
- 用户说不需要帮助后，询问是否继续原任务；
- 用户无回复时，播报检测到的危险信息，并保留后续报警接口。

## 配置建议

TaskManager 配置：

```yaml
fetch_object:
  default_timeout_s: 240
  source_navigation_timeout_s: 90
  return_navigation_timeout_s: 90
  max_recipe_retries: 1
  unsupported_actions_fail_real: true
```

ControlManager 搜索配置：

```yaml
find_target:
  lift_order: ["high", "mid", "low"]
  lift_heights_m:
    high: 0.45
    mid: 0.26
    low: 0.08
  yaw_scan_deg: [0, -45, 45, 90, -90]
  per_request_timeout_s: 3.0
  stable_confirmations: 1
  max_total_search_s: 45
```

Approach 配置：

```yaml
approach:
  default_desired_distance_m: 0.50
  tolerance_m: 0.08
  max_approach_s: 20
  require_refine_after_approach: true
```

Deliver 配置：

```yaml
deliver:
  default_mode: "hold_and_prompt"
  allow_place_near_user: false
```

当后续完成安全放置点标定后，再将 `allow_place_near_user` 切换为 true。

## MVP 分期

### V0.1：真实 find + approach 闭环

目标：

```text
用户说：去厨房找瓶子
机器人：导航到厨房 -> lift/yaw 搜索 -> vision3d 返回坐标 -> 播报距离 -> 靠近 -> 重新识别
```

必须真实实现：

- `task/find_at_location` intent；
- 中文地点到 nav region 的归一化；
- TaskManager recipe runner；
- ControlManager navigate；
- ControlManager find_target_with_lift_search；
- Target3DResponse camera/base/distance 字段使用；
- approach 后 refine；
- 失败返回真实原因。

不做：

- 抓取；
- 返回用户；
- 放置；
- handover。

### V0.2：加入 pick

目标：

```text
find + approach + refine -> pick_at_base_pose
```

必须真实实现：

- manipulation profile；
- base_link 坐标输入；
- mcu_bridge actuator 接入；
- 夹爪闭合、升降台、机械臂动作；
- 抓取验证结果。

如果验证不足，只能返回 `PICK_UNVERIFIED`，不能返回 success。

### V0.3：完整 fetch

目标：

```text
去厨房帮我拿瓶子
导航到厨房 -> 找瓶子 -> 靠近 -> 抓取 -> 返回用户 -> 保持夹持/安全放置 -> 播报结果
```

必须真实实现：

- return_pose 记录；
- return_to_pose；
- hold_and_prompt 或标定后的 place_near_user；
- stop/reset/alert 对完整 fetch 的锁存恢复；
- 任务结果日志。

### V0.4：增强版本

后续再考虑：

- 动态 person tracker；
- handover；
- 多 search pose；
- counter/table/fridge_area 语义区域；
- object memory；
- 多目标消歧；
- 行为树引擎。

## 推荐实施顺序

1. 扩展 intent schema，支持 `task/find_at_location` 与 `task/fetch`，但 fetch 初期可返回 unsupported。
2. 在 TaskManager 增加 `TaskContext` 和 recipe runner。
3. 在 TaskManager 实现 `find_at_location` V0.1 recipe。
4. 在 ControlManager 实现 `navigate(location_key)` 的稳定 result code。
5. 在 ControlManager 实现 `find_target_with_lift_search`。
6. 确认 `Target3DResponse` 包含 camera xyz、base xyz、distance_m、track_id、detection_id。
7. 实现 `approach_target` 和 approach 后 `refine_target_pose`。
8. 加入 stop/reset/alert 对 recipe 的锁存和恢复。
9. 接入 manipulation，扩展 `pick_at_base_pose`。
10. 接入 return/deliver，形成完整 `fetch_object`。

## 计划书内容的最终取舍

保留：

- `TaskSpec` 思想；
- recipe 状态机；
- TaskContext；
- search/retry/timeout/failure reason；
- closed-loop perception/approach/grasp；
- YAML 策略配置。

重构：

- `/skills/*` action layer 改为 ControlManager 内部执行能力；
- SystemManager gate 改为 TaskManager admission；
- `AcquireObject` 大黑盒改为 TaskManager recipe + ControlManager 小能力；
- 固定 approach distance 改为 profile/config 驱动；
- stable frame 硬要求改为配置项。

暂不做：

- handover；
- 动态找人；
- 复杂语义搜索区；
- object memory；
- behavior tree engine；
- 让 LLM 输出动作序列。

这个版本更贴合当前项目：先把真实 `find_at_location` 和 `approach` 跑通，再逐步接入 `pick`、`return`、`deliver`，避免在底层能力尚未稳定时搭建过重的动作框架。

# stretch_ai 参考取舍历史记录（已由后文收敛版覆盖）

本节记录对 `hello-robot/stretch_ai` 的参考取舍。当前项目已经有独立设计好的 SLAM/Nav 包和机械臂抓取控制包，短期不重新设计这些底层包内部逻辑。因此，`stretch_ai` 只作为外层任务编排、控制边界、调试工具和可观测性的参考，不作为底层算法或控制栈替换方案。

参考地址：

- `https://github.com/hello-robot/stretch_ai`
- `https://github.com/hello-robot/stretch_ai/blob/main/docs/llm_agent.md`
- `https://github.com/hello-robot/stretch_ai/blob/main/docs/adding_a_new_task.md`
- `https://github.com/hello-robot/stretch_ai/blob/main/src/stretch/core/task.py`
- `https://github.com/hello-robot/stretch_ai/blob/main/src/stretch/agent/task/pickup/pickup_task.py`
- `https://github.com/hello-robot/stretch_ai/blob/main/src/stretch/agent/operations/grasp_object.py`

## 取舍原则

可以加入当前项目的内容必须满足：

- 不重写现有 SLAM/Nav 包；
- 不重写现有机械臂抓取包；
- 不引入 fake success 或 dry-run success；
- 不让 LLM 输出底层运动指令；
- 不增加额外远程 GPU client/server 架构；
- 不破坏当前 TaskManager / ControlManager / SystemManager 边界；
- 只通过 ControlManager 适配现有 nav、vision3d、lift、grasp、mcu_bridge 能力。

最终目标是：

```text
voice / LLM structured intent
  -> TaskManager OperationSpec recipe
  -> ControlManager capability adapter
  -> existing nav / vision3d / lift / grasp / mcu_bridge packages
  -> unified result / status / debug
```

## 可吸收设计 1：OperationSpec

`stretch_ai` 中 `Task` 由多个 `Operation` 组成，每个 operation 有 `can_start()`、`run()`、`was_successful()`、`on_success`、`on_failure`、`on_cannot_start`。

当前项目不照搬其阻塞式 Python FSM，但可以吸收其语义，作为 TaskManager 的 recipe step 描述。

建议定义概念：

```text
OperationSpec
  step_name
  capability
  owner
  precondition
  command
  timeout
  retry_policy
  success_condition
  on_success
  on_failure
  on_cannot_start
  cancel_policy
  resume_policy
```

其中：

```text
owner = task_manager / control_manager / voice / system
```

`OperationSpec` 不直接执行动作，只帮助 TaskManager 清晰描述复杂任务链。

示例：

```text
FETCH_OBJECT recipe
  PREPARE_TASK
  NAVIGATE_TO_SOURCE
  FIND_TARGET_WITH_LIFT_SEARCH
  APPROACH_TARGET
  REFINE_TARGET_POSE
  PREGRASP_OBJECT
  PICK_OBJECT
  RETURN_TO_RECIPIENT
  DELIVER_OR_HOLD
  CLEANUP
```

## 可吸收设计 2：ControlManager capability adapter

`stretch_ai` 的 operation 直接调用 robot client。当前项目不能这样做，因为我们已有 ROS2 manager 分层。

K1MUSE 应采用 ControlManager 适配层：

```text
TaskManager OperationSpec
  -> ExecuteTask / ExecuteMotion
  -> ControlManager capability adapter
  -> concrete backend package
```

推荐 ControlManager 内部能力：

```text
navigate(location_key)
  -> existing nav package

find_target_with_lift_search(target_class_candidates)
  -> lift_position + vision3d target request/response

approach_target(base_xyz, distance_m)
  -> mcu_bridge / cmd_vel backend

refine_target_pose(target_class_candidates)
  -> vision3d target request/response

pregrasp_object(target_base_xyz, target_class)
  -> existing grasp/manipulation package prepare interface

pick_at_base_pose(target_base_xyz, target_class)
  -> existing grasp/manipulation package

return_to_pose(return_pose)
  -> existing nav package

deliver_or_hold(delivery_policy)
  -> existing grasp/manipulation package, or hold-and-prompt fallback
```

ControlManager 只统一：

- action/service/topic 调用；
- timeout；
- cancel；
- result code；
- failure reason；
- single execution lock；
- safety latch；
- debug state。

Nav 和 grasp 包内部保持各自设计，不被 TaskManager 直接调用。

## 可吸收设计 3：控制域互斥

`stretch_ai` 明确区分 navigation mode 和 manipulation mode。当前项目应在 ControlManager 层吸收这个思想，形成控制域互斥，不要求修改底层 nav/grasp 内部。

推荐 ControlManager 控制域：

```text
IDLE
NAVIGATION_ACTIVE
BASE_MOTION_ACTIVE
VISION_TARGETING_ACTIVE
LIFT_ACTIVE
MANIPULATION_ACTIVE
LATCHED
FAULT
```

规则：

- `NAVIGATION_ACTIVE` 时不能启动相对移动、抓取、lift 搜索；
- `BASE_MOTION_ACTIVE` 时不能启动 Nav2 goal 或 manipulation；
- `VISION_TARGETING_ACTIVE` 可短时间占用 lift/vision3d，但不能和 grasp 并发；
- `LIFT_ACTIVE` 不与 grasp 并发，除非 grasp 包明确声明接管 lift；
- `MANIPULATION_ACTIVE` 时底盘控制必须进入安全限制；
- `LATCHED` 时所有新动作拒绝，直到 reset；
- `FAULT` 时只允许 stop/reset/diagnostic。

这与当前 single execution lock 设计兼容，是对 ControlManager 状态可观测性的加强。

## 可吸收设计 4：PREGRASP_OBJECT 作为外层步骤

`stretch_ai` 在抓取前有 `PreGraspObjectOperation`。当前项目不复刻其机械臂算法，但应吸收“抓取前准备步骤”这个边界。

建议在 fetch recipe 中加入：

```text
PREGRASP_OBJECT
```

职责：

- 确认目标仍有有效 `base_link` 坐标；
- 请求 ControlManager 切换到 manipulation control domain；
- 调用现有 grasp/manipulation 包的 prepare/pregrasp 接口；
- 将升降台、机械臂、夹爪移动到抓取准备状态；
- 返回真实结果。

非职责：

- TaskManager 不计算机械臂关节角；
- TaskManager 不直接控制夹爪；
- ControlManager 不重写抓取算法；
- pregrasp 不报告 pick success。

`PREGRASP_OBJECT` 成功后才能进入 `PICK_OBJECT`。

## 可吸收设计 5：真实能力独立调试工具

`stretch_ai` 提供多个独立 app 用于验证相机、夹爪、简单动作、抓取、mapping 等能力。当前项目也需要真实调试工具，但必须保持 real-only，不走 mock。

建议后续增加 `k1muse_robot_tools` 或 `k1muse_demo_tools`，提供命令行工具或 ROS launch：

```text
k1muse tool mode normal
k1muse tool mode pose
k1muse tool navigate kitchen
k1muse tool move forward 0.2
k1muse tool rotate 45
k1muse tool lift high
k1muse tool lift mid
k1muse tool lift low
k1muse tool find bottle
k1muse tool vision3d bottle
k1muse tool pregrasp bottle x y z
k1muse tool pick bottle x y z
k1muse tool gripper open
k1muse tool gripper close
k1muse tool alert status
k1muse tool debug status
```

要求：

- 所有工具调用真实接口；
- 后端未连接时返回明确 unavailable；
- 不允许工具绕过 ControlManager 直接控制底盘或机械臂；
- 可用于板端验收、竞赛前排错和日志记录。

## 可吸收设计 6：轻量 ObjectMemory

`stretch_ai` / DynaMem 有完整语义记忆和 voxel memory。当前项目不引入这类重系统，但可以加入轻量短时目标记忆。

建议数据结构：

```text
ObjectMemoryEntry
  class_name
  detection_id
  track_id
  camera_id
  camera_frame_id
  base_frame_id
  camera_x
  camera_y
  camera_z
  base_x
  base_y
  base_z
  distance_m
  score
  last_seen_time
  source_task_id
  source_request_id
```

用途：

- `find` 到 `approach` 之间传递目标；
- `approach` 后与 `refine` 结果对比；
- stop/reset 恢复时知道上一个目标；
- debug overlay 显示当前目标；
- 任务失败时记录最后目标位置。

限制：

- 不作为长期语义地图；
- 不跨启动持久化；
- 不替代 vision3d 当前请求结果；
- 抓取前必须重新 `refine_target_pose`，不能只使用 memory 结果。

## 可吸收设计 7：状态与可视化增强

`stretch_ai` 使用 Rerun 显示机器人、地图、点云和实例。当前项目短期不引入完整 Rerun，但应增强现有 `/debugimage` 和状态 topic。

推荐增强：

```text
/debugimage
  bbox
  class_name
  score
  detection_id
  track_id
  distance_m
  current_task_step
  runtime_mode
  lift_position

/manager/task_status
  task_id
  task_type
  current_step
  target
  location
  distance_m
  result_code
  failure_reason

/control/motion_state
  active_control_domain
  active_backend
  latch_state
  last_command
  last_result

/system/state
  runtime_mode
  ai_ready
  vision_ready
  nav_ready
  control_ready
  alert_active
  fault_source
```

这部分不改变核心功能，但能显著提升调试效率和真实运行可观测性。

## 不吸收内容

以下内容短期不加入当前项目：

- `stretch_ai` 的远程 GPU client/server 架构；
- blocking Python `Task.run()` 执行模型；
- dry-run 成功路径；
- 完整 DynaMem / voxel semantic memory；
- EQA 问答探索系统；
- AnyGrasp 或其他重型抓取模型；
- 重新设计 Nav2/SLAM 内部；
- 重新设计机械臂抓取内部；
- LLM 输出 `pickup()`、`place()` 文本函数后再 regex parse；
- 让 LLM 生成底盘、升降台、机械臂底层动作。

## 对当前 fetch 设计的修正

基于以上取舍，`fetch_object` 的长期 recipe 调整为：

```text
PREPARE_TASK
NAVIGATE_TO_SOURCE
FIND_TARGET_WITH_LIFT_SEARCH
APPROACH_TARGET
REFINE_TARGET_POSE
PREGRASP_OBJECT
PICK_OBJECT
RETURN_TO_RECIPIENT
DELIVER_OR_HOLD
CLEANUP
```

其中：

- `NAVIGATE_TO_SOURCE` 调用现有 nav 包；
- `FIND_TARGET_WITH_LIFT_SEARCH` 调用 lift + vision3d；
- `APPROACH_TARGET` 调用底盘相对移动后端；
- `REFINE_TARGET_POSE` 重新请求 vision3d；
- `PREGRASP_OBJECT` 调用现有 grasp/manipulation 包准备接口；
- `PICK_OBJECT` 调用现有 grasp/manipulation 包抓取接口；
- `RETURN_TO_RECIPIENT` 调用现有 nav 包；
- `DELIVER_OR_HOLD` 优先使用已标定的放置策略，否则 hold-and-prompt。

## 推荐加入优先级

近期优先：

1. `OperationSpec` 概念加入 TaskManager 设计；
2. ControlManager 增加控制域互斥状态；
3. fetch recipe 加入 `PREGRASP_OBJECT`；
4. ControlManager capability adapter 明确对接现有 nav/grasp 包；
5. 状态 topic 和 `/debugimage` 增强；
6. 真实调试工具设计。

中期再做：

1. 轻量 `ObjectMemoryEntry`；
2. grasp profile 与 pregrasp profile 的配置化；
3. pick/return/deliver 的完整任务恢复；
4. 可选 Rerun/Foxglove 可视化。

长期再考虑：

1. 语义地图；
2. 动态 object memory；
3. EQA；
4. open-vocabulary mobile manipulation。

本节的核心结论是：当前项目不需要向 `stretch_ai` 靠拢底层实现，而是吸收它成熟的外层工程结构。K1MUSE 应保持现有 ROS2 分层和 real-only 原则，通过 TaskManager recipe、ControlManager capability adapter、控制域互斥、真实调试工具和状态可视化来提高复杂任务的可靠性与可交付性。

# fetch / operation 编排实现准备：代码复查后的收敛版本

本节是对前面 `fetch object 动作编排历史评审` 和 `stretch_ai 参考取舍历史记录` 的收敛结果。后续实现动作编排时，以本节为准；前两节只保留为设计推导与参考来源。

本节约束：

- `real-only`、`no fake success`、`no dry-run`、`no target-manager` 优先级最高；
- `MANAGER_DESIGN.md` 仍是 manager ownership 和 behavior 的最高优先级；
- 本文只细化机器人 demo 运行、find、nav、lift、approach、grasp 的落地顺序；
- 当前代码已实现的能力必须按真实状态记录，未实现能力不能写成已完成；
- 不替换现有 SLAM/Nav 包、机械臂抓取包、mcu_bridge 包，只设计 manager 侧如何接入。

## 代码复查结论

状态标记说明：

- `[已完成]`：当前仓库已有实现或最小可验收实现；
- `[部分完成]`：入口、结构或显式失败路径已实现，但真实后端尚未接入；
- `[未完成]`：仍只保留设计，不应按已实现能力使用。

当前实际代码已经具备的内容：

| 模块 | 已具备能力 | 代码状态判断 |
| --- | --- | --- |
| TaskManager | 订阅 `/voice/intent`，发布 task status / voice decision / voice reply，向 ControlManager 发送 `ExecuteTask` goal | `[已完成]` 可用 |
| TaskManager 状态 | `IDLE / PENDING_CONFIRM / EXECUTING / CANCELLING / LATCHED / ALERT_HANDLING / RECOVERING / DONE / FAILED` | `[已完成]` 可作为大任务状态基础 |
| ControlManager | `ExecuteTask` action server | `[已完成]` 可用 |
| ControlManager | `find` 通过 `/vision/target_request` 等待 `/vision/target_3d_response` | `[已完成]` 可用 |
| ControlManager | `navigate` 读取 nav region map，调用 Nav2 `/navigate_to_pose` | `[已完成]` adapter 可用，运行时仍依赖 Nav2 action server |
| ControlManager | `ExecuteMotion` 相对移动后端，真实后端为 `mcu_bridge_cmd_vel` | `[已完成]` 基础可用，运行时依赖 `/cmd_vel` 到 mcu_bridge 和 fresh odom |
| ControlManager | stop/reset latch，单执行槽 `ExecutionSlot` | `[已完成]` 可用 |
| Target3DResponse | 包含 `distance_m`、`track_id`、`detection_id`、`camera_id`、`coordinate_frame`、`x/y/z` | `[已完成]` 最小兼容坐标策略 |
| ExecuteTask result | 已能把 vision3d 结果复制到 task result 中 | `[已完成]` 可用 |

当前实现进度（原缺口复查）：

| 能力 | 当前真实状态 | 实现判断 |
| --- | --- | --- |
| 多步 recipe runner | `TaskPlan.steps`、`current_step_index`、`TaskContext` 已落地 | `[已完成]` |
| `find_at_location` | TaskManager 已按 recipe 编排 `navigate -> find_target_with_lift_search -> report` | `[已完成]` |
| `fetch_object` | TaskManager 已有 `navigate -> find -> approach -> refine -> pregrasp -> pick -> return -> deliver` recipe；未接真实后端的危险步骤返回 failure/unsupported | `[部分完成]` recipe 已完成，真实抓取/交付仍未完成 |
| lift search | ControlManager 已有 `find_target_with_lift_search` 入口、配置和真实 unavailable 失败路径；真实 lift 后端未接入 | `[部分完成]` 不假成功 |
| approach target | `ExecuteTask` goal/result 已支持目标位姿，ControlManager 已实现基于 base_link 目标位姿的 approach | `[已完成]` |
| refine target pose | ControlManager 已实现 approach 后重新请求 vision3d 的 refine 能力 | `[已完成]` |
| pregrasp / pick adapter | 已有 adapter 边界和 `MANIPULATION_UNAVAILABLE` / `UNSUPPORTED` 失败路径；尚未接入真实 grasp/manipulation 后端 | `[部分完成]` 显式 unsupported |
| camera/base 双坐标 | 未采用新 `camera_* / base_*` 字段；已完成最小兼容策略：只有 `coordinate_frame == "base_link"` 才可执行 motion/manipulation | `[部分完成]` 最小兼容已完成，双坐标字段暂缓 |
| control domain observability | `MotionState` 已增加 active domain/backend/operation/last command/result；`TaskStatus` 已增加 current step/result/failure 字段 | `[已完成]` |
| object memory | 完整 ObjectMemory 未做；当前以 `TaskContext.latest_target_3d` 保存短时目标上下文 | `[部分完成]` |
| demo tools | 已有 `tools/k1muse_demo.py` 和 `tools/k1muse`，提供 navigate/find/status/stop/reset 等 real-only 入口 | `[已完成]` V0 最小工具 |

### 2026-06-30 fixplan 完成标记

| 项目 | 当前状态 |
| --- | --- |
| fastintent 边界收缩 | `[已完成]` 仅保留 stop/reset、简单移动/旋转/升降、模式切换、本地时间日期/介绍/寒暄、提醒等确定性短指令；找物/拿物/地点任务交给 LLM。 |
| LLM JSON schema 与 prompt | `[已完成]` real config 强制 `json_schema`，输出六字段 `kind/action/target/location/value/reply`，prompt 保持短格式。 |
| 语音 reply ownership | `[已完成]` action/task/mode/system 走 TaskManager/voice_flow_controller gate，动作成功/失败后才播报；preset audio 通过显式配置映射。 |
| wakeword / ASR / TTS 延迟配置 | `[已完成]` wakeword worker 支持 CPU affinity，real config 使用 `4-7`；wakeword/asr/tts 线程数可配置，ASR `ep` 归一到 SpaceMIT provider。 |
| vision job gap / tracker 影响 | `[已完成]` V2 vision driver 增加 no-work reason 统计、事件唤醒和语音空闲低等待；normal mode detection 支持 tracker passthrough，输出 QoS 保持可靠默认。 |
| nav bringup 接入 | `[已调整]` Nav2/SLAM 由外部 `k1muse_slam_nav/nav.launch.py` 单独启动；robot bringup 不再 include Nav，只通过 `enable_nav_adapter:=true` 让 ControlManager 连接已运行的 Nav2 action，并按需启动 `mcu_bridge_node`。 |
| return/startup pose | `[已完成]` ControlManager 通过真实 TF `map -> base_footprint` 捕获 map pose；TaskManager fetch recipe 使用 `capture_robot_pose -> navigate_to_pose` 返回。 |
| runtime 日志 | `[已完成]` TaskManager/ControlManager 增加 plan、step、intent、navigate/find/capture/return 等关键运行日志；voice/vision latency 增加 `[voice_latency]` 和 `[stats] vision` 观测。 |
| 板端验证 | `[待验证]` Windows 环境已完成静态合同测试；ROS2 colcon build/test、真实 Nav2/mcu_bridge/lift/grasp/vision 链路仍需在板端执行。 |

## 有价值并应保留的设计

1. TaskManager 负责大任务与小任务编排。

   复杂任务如“去厨房拿瓶子”必须由 TaskManager 拆成 recipe。ControlManager 不应该理解自然语言任务，也不应该决定“去哪里、找什么、失败后是否回到用户身边”。

2. ControlManager 负责原子能力适配与真实执行。

   ControlManager 对外暴露稳定 action/service，对内接入 nav、mcu_bridge、vision3d、lift、grasp。这样 TaskManager 不直接碰底盘、导航、机械臂，也不会绕过 safety latch。

3. `TaskStep` 扩展为 operation 语义，而不是新增一套公开 `OperationSpec` 消息。

   前文从 `stretch_ai` 借鉴了 Operation 概念。结合当前代码，最省改动的方式是扩展现有 C++ `TaskStep`，让它具备 operation 字段，例如 `step_id/type/target/location/timeout/retries/preempt_policy/requires_vision3d/requires_actuator/result_policy`。不要再新增一套与 `TaskStep` 并行的 public `OperationSpec`，否则会让文档和代码分裂。

4. Pregrasp 应作为独立步骤保留。

   `PREGRASP_OBJECT` 不做抓取成功判定，只负责让外部 grasp 包进入可抓取准备状态，例如升降台、机械臂预姿态、夹爪准备。它成功后才允许进入 `PICK_OBJECT`。这能减少“抓取失败时不知道失败在准备还是闭合”的问题。

5. 控制域互斥应保留，但初版不需要新建复杂 FSM。

   当前 `ExecutionSlot` 已经能保证单任务占用。下一步只需要把占用原因暴露出来，例如 `NAVIGATION_ACTIVE / BASE_MOTION_ACTIVE / VISION_TARGETING_ACTIVE / LIFT_ACTIVE / MANIPULATION_ACTIVE / LATCHED / FAULT`。不要先做一个独立大状态机包。

6. `find` 到 `approach` 之间需要短时 TaskContext。

   不需要立即做完整 ObjectMemory。只需要在当前任务上下文中保存最近一次 `Target3DResponse`，包含目标类别、track_id、detection_id、camera/base 坐标、distance_m、时间戳、request_id，用于后续 approach/refine/pregrasp。

## 应删除或延后的设计

以下内容短期不进入实现计划：

- 不引入 `/skills/*` 动作层；
- 不引入 Behavior Tree 作为第一版 recipe runner；
- 不引入完整语义地图、voxel memory、DynaMem、EQA；
- 不引入 Rerun 作为硬依赖，优先增强 `/debugimage` 和状态 topic；
- 不让 LLM 直接生成底盘、升降台、机械臂底层动作；
- 不做 `dry-run success`、`PICK_UNVERIFIED success` 或任何假成功；
- 不做完整 handover/person tracking 交付流程，初版可以 `hold-and-prompt`；
- 不要求 `stable_frames=3` 作为第一版强约束，真实 demo 下优先降低延迟，后续按抖动情况再加。

## 坐标与 vision3d 收敛设计

当前 `Target3DResponse` 已有 `distance_m`，但只有一组 `x/y/z` 和 `coordinate_frame`。这不足以同时表达“相机坐标”和“base_link 坐标”。

当前实现状态：`[已完成]` 最小兼容坐标策略已经落地；完整 camera/base 双坐标字段暂缓，避免与板端旧 msg 生成结果不兼容。

1. `[已完成]` 最小改动方案：

   - 规定 manager 可执行 motion 的 `Target3DResponse.coordinate_frame` 必须是 `base_link`；
   - `x/y/z/distance_m` 均表示 base_link 下目标坐标；
   - 相机坐标只保留在 vision3d 内部 debug，不进入 manager；
   - 如果 `coordinate_frame != base_link`，ControlManager 必须拒绝 `approach/pregrasp/pick`，只能报告“目标不是 base 坐标，不能执行运动”。

2. `[未完成 / 暂缓]` 完整接口方案：

   扩展 `Target3DResponse`：

   ```text
   string camera_frame_id
   float32 camera_x
   float32 camera_y
   float32 camera_z

   string base_frame_id
   float32 base_x
   float32 base_y
   float32 base_z

   float32 distance_m
   ```

   同步扩展 `ExecuteTask` result，把 base 坐标和 camera 坐标都传回 TaskManager。

当前代码采用最小改动方案。后续若确实需要同时输出 camera/base 双坐标，必须同步更新 `k1muse_vision_msgs`、ControlManager、TaskManager、测试和板端生成文件；在此之前不得在 C++ 中访问 `camera_* / base_*` 字段。

## lift search 收敛设计

升降台高度用于寻找目标，不应该由 vision3d 自己决定。推荐职责如下：

```text
TaskManager
  -> 发送 find 或 fetch recipe

ControlManager
  -> 根据 recipe 进入 find_target_with_lift_search
  -> 发布 lift_position: high / mid / low
  -> 等待 lift 到位确认或固定 settle time
  -> 发送 TargetRequest
  -> 等待 Target3DResponse

vision3d
  -> 订阅 lift_position 或 lift state
  -> 根据 high/mid/low 更新相机相对 base_link 的 z 偏置
  -> 执行 depth + tf 计算
  -> 发布 Target3DResponse
```

默认搜索顺序：

```yaml
find_lift_search:
  lift_order: ["high", "mid", "low"]
  heights_m:
    high: 0.45
    mid: 0.26
    low: 0.08
  settle_ms: 300
  per_position_timeout_ms: 2500
  min_score: 0.35
  stop_on_first_valid_target: true
```

说明：

- `high` 优先，符合“先扩大视野找目标”的 demo 目标；
- 每个高度只请求真实 vision3d，不允许无检测时返回假坐标；
- 找不到时返回明确 `TARGET_NOT_FOUND` 或 `TIMEOUT`；
- 如果 lift 后端未接入，ControlManager 返回 `ACTUATOR_UNAVAILABLE`，不能假装升降台已到位；
- vision3d 的 z 偏置必须来自配置或 lift state，不允许硬编码在算法中。

## approach / refine 收敛设计

ControlManager 靠近目标时，不能只用 `distance_m` 直线减法。应使用 base_link 下的目标 `x/y` 计算目标方向与距离。

第一版 approach 规则：

```text
input:
  target_base_x
  target_base_y
  target_distance_m
  desired_distance_m: 0.40
  tolerance_m: 0.08

if target_distance_m <= desired_distance_m + tolerance_m:
  no base motion
else:
  move_distance = target_distance_m - desired_distance_m
  clamp move_distance to max_single_approach_m
  use ExecuteMotion / mcu_bridge backend
```

建议限制：

```yaml
approach:
  desired_distance_m: 0.40
  tolerance_m: 0.08
  max_single_approach_m: 0.40
  max_attempts: 2
  require_refine_after_move: true
  refine_request_timeout_ms: 1500
  yaw_tolerance_rad: 0.08
  min_depth_valid_ratio: 0.30
  min_depth_valid_count: 20
```

流程：

```text
APPROACH_TARGET
  -> 使用 target lock 重新请求 Target3DResponse
  -> 要求 base_link 坐标和满足阈值的 ROI 深度质量
  -> 若 yaw 偏差过大，先用真实底盘旋转对准目标
  -> 再次请求 target3d 后执行受限前进
  -> 循环 refine/approach，直到距离约为 0.40m
  -> 若目标锁丢失，返回 APPROACH_TARGET_LOST
```

这比“一次性走到目标前”更稳，也适合当前机器人底盘、升降台、相机安装都还需要实测标定的状态。

进入 `PREGRASP_OBJECT` / `PICK_OBJECT` 前，ControlManager 还必须检查最终
target3d 的深度证据没有过期，并且 ROI 深度质量满足配置阈值。`PICK_OBJECT`
在发送机械臂 pose 前还要确认 MCU lift state 新鲜、已停稳且位于 pickup plan
计算出的 lift_target_z 附近；否则返回真实失败，不向机械臂发送过期目标。

`DELIVER_OR_HOLD` 的当前闭环语义是 hold-and-prompt：只有 `PICK_OBJECT`
返回真实 `pick_succeeded` 后才以 `holding_object` 结束任务。它不声称已经完成
人员递交或未标定放置动作，`PICK_UNVERIFIED` 也不能进入成功终态。

## recipe 最终收敛

短期先实现两个可真实交付的 recipe。

### Recipe A: find_at_location

用途：

- “去厨房找瓶子”
- “去客厅看看杯子在哪里”
- 不抓取，只完成导航、寻找、播报距离。

步骤：

```text
PREPARE_TASK
NAVIGATE_TO_LOCATION
FIND_TARGET_WITH_LIFT_SEARCH
REPORT_TARGET_DISTANCE
CLEANUP
```

失败策略：

- location unknown: 直接失败并播报地点未知；
- nav unavailable/failed: 失败，不继续 find；
- target not found: 播报没找到，不 fake success；
- vision3d response 坐标系不是可执行坐标系: 只播报“看到目标但无法用于运动”，不进入 approach。

### Recipe B: fetch_object V0.1

用途：

- “去厨房帮我拿瓶子”
- 初版目标是跑通完整链路，但每一步必须真实。

步骤：

```text
PREPARE_TASK
NAVIGATE_TO_SOURCE
FIND_TARGET_WITH_LIFT_SEARCH
APPROACH_TARGET
REFINE_TARGET_POSE
PREGRASP_OBJECT
PICK_OBJECT
RETURN_TO_RECIPIENT
DELIVER_OR_HOLD
CLEANUP
```

阶段约束：

- 在 grasp 包接口稳定前，`PREGRASP_OBJECT` 和 `PICK_OBJECT` 可以保留为 unsupported，但不能返回成功；
- 如果只实现到 `REFINE_TARGET_POSE`，TaskManager 应明确把任务结果标记为“已定位目标，抓取未接入”，不能说“已拿到”；
- `RETURN_TO_RECIPIENT` 初版可使用任务启动时记录的 robot pose 或固定用户区域；
- `DELIVER_OR_HOLD` 初版优先 hold-and-prompt，不做未标定的递交动作。

## 需要同步的接口变更

### TaskManager 内部结构

当前：

```text
TaskPlan
  TaskStep step
```

需要改为：

```text
TaskPlan
  vector<TaskStep> steps
  size_t current_step_index
  TaskContext context
```

`TaskStep` 建议字段：

```text
step_id
type
target_class
target_id
location
timeout
max_retries
requires_actuator
requires_vision3d
requires_runtime_mode
resumable
preempt_policy
result_policy
```

`TaskContext` 建议字段：

```text
task_id
trace_id
epoch
source_location
return_location_or_pose
latest_target_3d
lift_position
last_error_code
last_error_reason
```

### ExecuteTask goal

当前 goal 只有 `task_type / target_class / target_id / timeout`，不够表达 approach/pick。

建议增加：

```text
string step_id
string location

bool has_target_pose
string target_frame_id
float32 target_x
float32 target_y
float32 target_z
float32 target_distance_m

string lift_position
string grasp_profile
string delivery_policy
```

说明：

- `find/navigate` 可以继续使用现有字段；
- `approach/pregrasp/pick` 必须使用 `has_target_pose=true`；
- 如果目标坐标不是 `base_link` 或明确可执行坐标系，ControlManager 必须拒绝 motion/manipulation。

### MotionState / TaskStatus

当前 `MotionState` 可表达 idle/executing/latched，但不能说明正在占用哪类后端。建议增加：

```text
string active_control_domain
string active_backend
string active_operation
string last_command
string last_result
```

当前 `TaskStatus` 也应补充：

```text
string task_type
string current_step_id
string current_step_type
string location
uint16 result_code
string failure_reason
```

这些字段对 demo 前排错很重要，价值高于引入复杂可视化系统。

## intent 与任务入口收敛

当前 `IntentLite` 已支持 `intent_name / action / target / location / value`，但 TaskManager 只真实处理 `intent_name == "action"`。

下一步 intent 设计：

| 用户话语 | intent_name | action | target | location | TaskManager 处理 |
| --- | --- | --- | --- | --- | --- |
| 找瓶子 | action | find | bottle | 空 | 单步 find |
| 去厨房 | action | navigate | 空或 kitchen | kitchen | 单步 navigate |
| 去厨房找瓶子 | task | find_at_location | bottle | kitchen | Recipe A |
| 去厨房帮我拿瓶子 | task | fetch | bottle | kitchen | Recipe B |
| 前进一点 | action | move | 空 | 空 | ExecuteMotion |
| 左转一点 | action | rotate | 空 | 空 | ExecuteMotion |

重要约束：

- `task/find_at_location` 可以先实现；
- `task/fetch` 如果底层 grasp 未接入，应返回 unsupported 或 partial capability，不允许假成功；
- 中文地点到 nav key 的映射继续由 ControlManager 的 place alias 处理，例如 `厨房 -> kitchen`、`客厅 -> livingroom`；
- class candidates 可以延后，第一版只传一个 `target_class`。

## 调试与验收设计

竞赛前最有价值的不是重型 GUI，而是真实链路可独立验证。

建议后续新增 `k1muse_demo_tools` 或等价工具入口：

```text
k1muse demo navigate kitchen
k1muse demo find bottle
k1muse demo lift high
k1muse demo vision3d bottle
k1muse demo approach bottle
k1muse demo pregrasp bottle
k1muse demo pick bottle
k1muse demo status
k1muse demo stop
k1muse demo reset
```

要求：

- 所有命令只调用真实 ROS 接口；
- 后端未接入时明确返回 unavailable；
- 不绕过 ControlManager；
- 输出必须包含 task_id、trace_id、result_code、failure_reason；
- 可用于录制前逐项排查 nav、vision3d、lift、approach、grasp。

## 实现顺序

推荐按以下顺序 patch：

1. `[已完成]` 扩展 TaskManager 内部 `TaskPlan` 为多步 recipe，不改外部消息；
2. `[已完成]` 增加 `task/find_at_location` intent 路由，先实现 `navigate -> find -> report`；
3. `[部分完成]` 在 ControlManager 增加 `find_target_with_lift_search`，入口、配置和真实 unavailable 失败路径已完成；真实 lift 后端尚未接入；
4. `[已完成]` 明确 `Target3DResponse` 坐标策略；当前采用最小兼容方案，未补齐 camera/base 双坐标字段；
5. `[已完成]` 扩展 `ExecuteTask` goal/result，支持 `approach/pregrasp/pick` 所需目标坐标；
6. `[已完成]` 实现 `APPROACH_TARGET -> REFINE_TARGET_POSE`；
7. `[部分完成]` `PREGRASP_OBJECT` 和 `PICK_OBJECT` adapter 边界已落地，真实 grasp/manipulation 后端未接入时返回 unsupported/unavailable；
8. `[部分完成]` 实现 `task/fetch` recipe；未接入真实后端的步骤会返回真实 failure/unsupported，不能报告“已拿到”；
9. `[已完成]` 扩展 `MotionState / TaskStatus`，补齐 control domain 与 current step observability；
10. `[已完成]` 增加 real-only demo tools 和最小回归测试入口；当前最小工具覆盖 navigate/find/status/stop/reset，更多 actuator 项可后续扩展。

## 当前文档冲突处理结论

如果旧章节和本节冲突：

- 以本节的“代码复查结论”和“实现顺序”为准；
- 以 `MANAGER_DESIGN.md` 的 manager ownership 为准；
- `OperationSpec` 只保留为设计思想，代码实现应落到现有 `TaskStep` 扩展；
- `ObjectMemory` 延后，第一版只做 `TaskContext.latest_target_3d`；
- `Target3DResponse.distance_m` 已满足，当前采用 `coordinate_frame == "base_link"` 的最小兼容坐标策略，camera/base 双坐标字段暂缓；
- `find_at_location` 已完成 recipe 链路；`fetch_object` recipe 已创建，但真实抓取/交付仍受 lift、grasp/manipulation 后端未接入限制；
- 任何未接入真实后端的步骤都必须返回 unavailable/unsupported，不能返回 success。
