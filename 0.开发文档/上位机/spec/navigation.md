# 建图、定位与统一导航规范

## 概述

K1Muse 使用 slam_toolbox 完成建图，使用 Nav2 的 map_server、AMCL、DWB 控制器、NavFn 全局规划器、behavior server、bt_navigator 和 velocity_smoother 完成定位与点到点导航。网页控制台负责模式切换、地图保存、初始位姿设置和导航生命周期管理；TaskManager 通过统一导航客户端提交业务目标，并由 `web_operator` 维护最终速度来源和业务占用门。所有普通导航、取药、盘点和补货的导航腿共享同一套 Nav2 接口与速度交接机制。

## 1. 功能与范围

- 建图模式提供 SLAM、激光扫描输入、地图保存和点位保存；新图以机器人当前位置为零点，保存地图时同步生成建图起点侧文件。
- 导航模式提供地图选择、AMCL 定位、显式初始位姿、Nav2 目标执行、取消和状态查询；支持普通命名点、地图位姿和业务内部导航目标。
- 导航计算支持按段暂停和恢复：到达货架后只暂停导航计算、保留定位，局部抓取或盘点扫描期间可继续运行；返回导航或换架时恢复导航组；正常结束后进入待机状态。
- 局部运动由 TaskManager 产生的 `/k1muse/task/cmd_vel` 与 Nav2 产生的 `/cmd_vel_nav_smoothed` 共用 `web_operator` 速度门；最终仅由 `web_operator` 发布 `/cmd_vel`。
- 不负责仓库布局、抓取动作、语音意图和库存结算；这些分别由[仓库规范](warehouse.md)、[抓取规范](grasp.md)、[语音意图规范](voice_intent.md)和[数量规范](inventory.md)定义。

## 2. 实现结构

### 2.1 组件与调用关系

| 位置 | 职责 |
| --- | --- |
| `ros2_ws/src/k1muse_bringup/launch/slam_mapping.launch.py` | 启动 slam_toolbox 建图，叠加项目 `slam_mapping.yaml` 和 `use_sim_time`；RViz 默认关闭 |
| `ros2_ws/src/k1muse_bringup/launch/navigation.launch.py` | 以同一九节点表启动定位组和导航组；默认使用 `component_container_isolated`，`use_composition:=false` 时回退多进程 |
| `ros2_ws/src/k1muse_bringup/config/nav2_navigation.yaml` | AMCL、DWB、NavFn、costmap、BT、velocity_smoother 等项目参数覆盖 |
| `ros2_ws/src/k1muse_web/src/web_operator.cpp` | 模式切换、地图/点位文件操作、初始位姿、生命周期管理和导航计算暂停/恢复；速度门与最终 `/cmd_vel` |
| `ros2_ws/src/k1muse_web/scripts/map_helper.py`、`map_store.py` | 地图文件读写、地图身份计算、点位读写和原子保存 |
| `ros2_ws/src/k1muse_manager/src/task_manager_node.cpp`、`task_manager_navigation.cpp` | 导航上下文配置、业务目标准入、Nav2 Goal 生命周期、速度门交接、计算模式请求与异步回执 |
| `ros2_ws/src/k1muse_manager/src/task_manager_motion.cpp` | 局部运动、停车和 odom 到位判断 |
| `apps/k1muse_web/src/main.ts`、`map.ts`、`core.ts` | 地图选择、点位拖动、模式切换、状态展示和操作查询 |

### 2.2 模式与状态所有权

模式 `IDLE`、`MANUAL`、`MAPPING`、`NAVIGATION` 与网页操作状态、速度门状态、TaskManager 活动任务是不同层次的事实，不能用网页 `ready` 布尔值代替。`IDLE` 不提供手动控制；`MAPPING` 与导航定位栈互斥；纯遥控和建图不需要 TaskManager，进入或退出导航需要完成 TaskManager 上下文交接。

```text
网页 set_mode
  → 必要时 suspend 当前导航上下文
  → IDLE / MANUAL：停止旧业务和导航栈
  → MAPPING：启动基础驱动和 SLAM，准备建图原点
  → NAVIGATION：启动 map_server/AMCL，等待初始位姿，再 configure 业务导航上下文

业务导航
  TaskManager admit
  → accepted 提交活动任务
  → 必要时 RESUME 导航计算
  → set_gate(starting) → send_nav → set_gate(running)
  → Nav2 真实终态 → set_gate(终态) → 停稳反馈
  → PAUSE 导航计算 → 业务终态或局部动作
```

## 3. 关键行为与接口

### 3.1 坐标系、建图原点与地图文件

- 建图时 `map→odom` 由 slam_toolbox 发布；导航时由 AMCL 发布。`odom→base_link` 默认由底盘轮式里程计发布；启用 EKF 时由 EKF 发布，原始轮式里程计改为 `/odom/raw`。`base_link→base_laser` 为 LD06 安装外参，当前配置为 `(0.164284, 0, 0.084)` m，安装变化后需重新标定。
- LD06 在驱动发布 `/scan` 时屏蔽后方 90° 本体遮挡区，保留前方 270° 有效观测；建图、AMCL 和两层 costmap 共用该扫描输入。屏蔽区不提供测距或清障射线，不新增第二个过滤节点。
- `slam_mapping.yaml` 设置 `start_new_map_at_robot_origin: true`：只有在正常处理且地图为空的第一个成功扫描帧上，以 `base_link` 位姿为零点建立地图；首个扫描失败时继续等待，恢复已有地图时不修改坐标。Ceres 求解器固定首节点锚点，清除或缺失锚点时按既有错误处理。
- 网页发起建图时会临时确认 `/pose` 为 `map` 坐标系、源时间不早于本次准备、位置与四元数接近零位；随后等待 `/map`、`/scan` 和建图节点停止状态全部满足后才进入 ready。该检查是起点确认，不代表运行期定位精度。
- `save_map` 仅在 MAPPING ready 且通过名称与覆盖校验时执行：保存 P5 PGM 和 YAML，重读文件计算地图 ID；缺少点位侧文件时写入建图起点 `(0,0,0)`。仅调用 SLAM 或 `save_map.launch.py` 不自动创建点位文件。
- 地图 ID 由 PGM 像素、宽高、分辨率和 origin 计算，并把 `mode`、`negate`、`occupied_thresh`、`free_thresh` 的归一化解释纳入身份。标准 `map_saver` 组合 `(trinary, false, 0.65, 0.25)` 保留旧 ID；非默认解释组合附加域标记。地图内容或解释变化后不自动沿用旧侧文件。
- 点位文件为 `<地图名>.<map_id 前 12 位>.points.yaml`，正文中的 `map_id` 为完整 64 位值，`tasks` 为名称到 `{x, y, yaw}` 的映射。坐标单位为米，角度为弧度；最多 100 个点，文件工具名称限 1～64 个字符，Manager 内部另限 256 字节。缺少侧文件视为空点表；文件损坏或 ID 不符时明确失败。
- PGM 只支持 P5、最大 255 灰度、最多 16,000,000 像素。地图 origin 可以非零；网页角度输入以度显示，传输和保存使用弧度。

### 3.2 Nav2 配置与先转向、后平移

`nav2_navigation.yaml` 的关键参数如下，均按启动配置读取：

| 模块 | 参数与行为 |
| --- | --- |
| AMCL | `OmniMotionModel`；`update_min_d=0.05 m`、`update_min_a=0.05 rad`；`transform_tolerance=0.2 s` |
| DWB 控制器 | 15 Hz；`vx`、`vy` 各 ±0.25 m/s，合速度上限 0.35 m/s，角速度上限 0.6 rad/s；线加减速度 0.4 m/s²，角加减速度 0.8 rad/s²；15×15×15 采样 |
| 目标容差 | DWB 与 GoalChecker 的 XY 容差均为 0.12 m，初始/目标朝向容差为 0.15 rad；GoalChecker `stateful=true` |
| critics | `rotate_before_translation=true`；`RotateToGoal.scale=32`、`Twirling.scale=5`；保留 Oscillation、BaseObstacle、PathDist、GoalDist，不使用 PathAlign/GoalAlign；轨迹和评价记录关闭 |
| 进展检查 | `SimpleProgressChecker`：0.05 m / 10 s |
| 全局规划 | NavFn Dijkstra；`allow_unknown=false`；`use_final_approach_orientation=false`；`tolerance=0.5 m` 仅作为不可达时替代终点搜索，不是到点精度 |
| 局部 costmap | 0.1 m 分辨率；odom 下 3×3 m 滚动窗；更新 5 Hz、发布 2 Hz；障碍源为 `/scan`，mark/clear；障碍最大 2.5 m、清除 3.0 m |
| 全局 costmap | map 下 1 Hz 更新与发布；0.1 m 分辨率；同一障碍源；静态层启用 `footprint_clearing_enabled` |
| 机器人轮廓 | base_link 下 `±0.198 m` 矩形；膨胀半径 0.35 m，`cost_scaling_factor=5` |
| 速度平滑 | OPEN_LOOP，15 Hz；轴向速度和加速度限制与 DWB 匹配；`velocity_timeout=0.2 s` |
| 行为树 | `bt_loop_duration=50 ms`，内部服务回执 1000 ms；使用 `navigate_to_pose_w_replanning_and_recovery_no_spin.xml`，不使用会原地 Spin 的默认恢复树 |

`FollowPath.RotateToGoal.rotate_before_translation=true` 将每段路径分为两个阶段：初始只生成原地旋转候选，直到当前朝向与目标最终 `yaw_goal_tolerance`（0.15 rad）对齐；对齐后只生成角速度为 0 的平移候选。目标最终朝向取路径终点的目标 yaw，不取路径切线方向。对齐状态在每个控制周期按目标最终 yaw 重新判断，不跨周期锁存；恢复行为或扰动导致朝向超差时自动回到纯转阶段。仅在朝向已对齐且位置到目标 XY 距离不超过 `xy_goal_tolerance` 时加入全零停止样本。该逻辑位于 `third_party/patches/nav2-dwb-heading-first.patch` 及 `dwb_core`、`dwb_critics` 中，需与 bringup 的 no-spin 行为树和 launch 配置配套部署。

### 3.3 导航生命周期、计算模式与速度门

九个 Nav2 顶层节点为 `map_server`、`amcl`、`lifecycle_manager_localization`、`controller_server`、`planner_server`、`behavior_server`、`bt_navigator`、`velocity_smoother` 和 `lifecycle_manager_navigation`。定位组管理 `map_server` 与 `amcl`；导航组管理后五项。默认使用 `component_container_isolated`，各组件保留原节点名、参数作用域和速度重映射；静态类型或容器启动成功不等于生命周期已激活。

导航计算模式由 `TaskManager → /k1muse/web/navigation/control → web_operator → 两个生命周期组` 的链路控制：

| 状态 | 含义 |
| --- | --- |
| `active` | 定位组和导航组均活跃，可接收导航目标 |
| `paused` | 定位组活跃、导航组停算；适合到架后的局部抓取或盘点扫描 |
| `parked` | 两个组均停算；适合空闲待机和长时间非导航阶段 |

`set_navigation_compute` 请求携带 `manager_instance`、`context_id`、可选的 `business_id` 和 `state`。切换到 `paused` 时先停导航组；切换到 `parked` 时先停导航组再停定位组。从 `paused` 恢复到 `active` 只恢复导航组；从 `parked` 恢复到 `active` 同时恢复定位组和导航组，两组均真实成功且原定位 TF 条件满足后回执。`paused` 或 `parked` 仍表示上下文已准备，不视为未准备；显式重定位前先恢复定位组。切换使用独立 15 s 异常等待上界，不改变 1 s 速度门短 RPC 和取药 3 s 服务期限。

组切换返回失败或超时记为 `unknown`，按原任务错误或未决状态收尾；不自动重发结果未知的切换，不自动 `RESET`、重启容器或重放 Goal。并行恢复中一组失败或整体超时只回一次失败，另一组仍在途的标记保留至真实回执；匹配的迟到回执只记录实际状态，待所有已发组回执退出后清理本次 pending，不恢复为已准备状态，也不能让旧上下文或旧实例的回执覆盖当前状态。已确认的 Nav2 真实结果独立保留，不应因后续组切换错误改写成 Nav2 行驶失败；未准备、未知或未决状态不能伪装为 `paused`。

速度门按以下状态推进：

```text
starting：记录唯一匹配目标，关门并解除遥控
running：目标、上下文和速度来源一致，允许开门
stopping：关门、发零，保留占用并等待原目标真实结果
succeeded / canceled / failed：关门、发零，清理本段占用，ACK 后由 Manager 结束上层
```

Nav2 分支经 `/cmd_vel_nav` 到 velocity_smoother，再输出 `/cmd_vel_nav_smoothed`；Manager 局部分支发布 `/k1muse/task/cmd_vel`；`web_operator` 是 `/cmd_vel` 的唯一发布者。局部速度来源只在完整业务占用期间允许，检查 `base_link`、开门后的源时间、0～200 ms 源龄、有限平面速度和合速度不超过 0.20 m/s、角速度不超过 0.6 rad/s；200 ms 未收到有效局部命令即关门。普通 Twist 不携带 Goal 身份，不能据此推断单个延迟包的归属；Nav2 分支也不做与局部分支相同的源时间检查。

`web_operator` 的停稳判据为 odom 接收年龄不超过 250 ms、平移速度小于 0.02 m/s、角速度小于 0.05 rad/s并持续 300 ms。Manager 在每次局部段关门后要求源时间晚于关门时刻的 odom 和新鲜底盘状态：`/k1muse/chassis/status` 的 `state==IDLE`、`motor_block_flags==0`，且其消息头不早于 `wait_stopped` 返回的 `odom_stamp_ns`。ARM 组合动作只在该底盘状态下受理。

### 3.4 接口与局部交接

| 接口 | 输入/结果与约束 |
| --- | --- |
| `/k1muse/task/navigate` `NavigateToTask` | 命名目标：`task_name` 必填，`map_id` 可为空并在受理时绑定当前地图；位姿目标：`use_pose=true`、`task_name` 为空、`map_id` 必须匹配、位姿为地图下有限平面单位四元数。反馈 `distance_remaining`，结果带 `message`，成败以 ROS status 为准 |
| `/k1muse/task/navigation/control` `WebRequest` | `get_context` 读取 `manager_instance`、`context`、`map`、`ready`、`busy`；`suspend` 使用期望的 `context_id` 与 `web_boot_id` 原子关闭准入；`configure` 提交同地图 `tasks` 和 `ready`，要求实例、上下文一致且无活动任务 |
| `/k1muse/web/navigation/control` `WebRequest` | `set_navigation`、`set_motion` 携带 `manager`、`context`、`business`、`goal`、`sequence`、`source`、`state`；另提供 `set_business`、`wait_stopped`、`confirm_motion_ready`、`set_navigation_compute`；内部接口由 Manager 调用 |
| `/k1muse/web/request` `WebRequest` | 浏览器操作：`set_mode`、`list_maps`、`save_map`、`get_points`、`save_points`、`set_initial_pose`、`navigate`、`cancel_navigation`、`get_operation` 等；沿用控制会话鉴权 |
| `/k1muse/task/cancel` `Trigger` | 请求取消当前完整任务；`success=true` 只表示请求已记录，不代表动作已停止或任务已结束 |

`accepted` 回调之后才把 `prepared_goal` 提交为活动任务；预检不启动动作。Manager 保存当前最多 100 个点的快照和单个活动目标，不建立任务队列；空点表允许显式位姿目标，命名未知点时拒绝。

保存点位时先暂停导航上下文，原子写盘后再配置；如果保存回执未确认，导航门保持关闭，不假定文件未保存或 Manager 未提交。`get_points` 为只读查询，不替换 Manager 的快照。Manager 重启后，仅在明确空闲且返回 `navigation_context_changed` 时重新握手一次；超时或活动任务期间不自动重试接管。机械臂持物禁止状态不由重定位清除。

初次进入 NAVIGATION 时只等待定位组 active 和地图可用；用户提交初始位姿要求当前空闲、无任务和无未决 handle、底盘已停稳。系统会等待本次提交之后的新鲜 `map` 坐标系定位和 `map→base_link` TF，首次 `STARTUP` 必须收到真实成功回执且导航组 active；准备完成后由统一助手进入 `parked` 待机。后续空闲重定位接受已确认的 `active` 或 `paused` 状态，跳过 `STARTUP`，不把预期的 `paused` 当作生命周期退化。

取消只向当前目标发送，不使用 `cancel_all_goals`。目标 handle 尚未返回时先锁存取消，返回后再取消；门关闭和取消 ACK 不释放真实 Goal。非本方发起的 Nav2 `CANCELED` 映射为失败；真实 `SUCCEEDED` 不因迟到取消改写为取消。发送异常或回执缺失可能已经送达，保持原身份和占用，不重放；终态关门 ACK 不证明已停稳。

### 3.5 可选轮式里程计融合

`stm32_communication.launch.py` 可选择原始里程计模式或 EKF 融合模式：原始模式发布 `/odom` 和 TF；融合模式将原始轮速改为 `/odom/raw`（`frame=wheel_odom`，不发布 TF），USB IMU 输入为 `/imu/data`，由 20 Hz EKF 输出 `/odom` 和 TF。融合只使用轮式 `vx/vy/wz` 与 IMU `wz`，不融合原始位姿或 IMU 绝对 yaw，初始定位不转发给 EKF。启用时须显式提供水平安装的 `imu_xyz`、`imu_rpy` 并标定方差；`odometry.yaml` 中的测试方差不能视为现场实测值。默认关闭，详见[IMU/EKF 规范](imu_ekf.md)。

## 4. 配置与参数

### 4.1 启动参数

`navigation.launch.py` 接受 `map`（必传）、`use_sim_time=false`、`visualize=false`、`navigation_autostart=true`、`navigation_output=/cmd_vel`、`use_composition=true`。网页 `web_operator` 启动导航组时传递 `navigation_autostart=false`、`navigation_output=/cmd_vel_nav_smoothed`，由 `navigation_use_composition` 决定是否使用独立容器；代码默认值为 `true`，当前交付 `config/web.yaml` 显式设为 `false` 以保留多进程模式，实际以启动配置为准。

### 4.2 文件与地图参数

导航参数按“完整上游 `nav2_params.yaml`（重写所有 `use_sim_time`）→ 项目 `nav2_navigation.yaml` → 节点专用覆盖”的顺序组合；内部 costmap 从全局参数读取自己的嵌套块。组合后的完整文件同时提供给容器进程和每个组件节点，不只覆盖父节点，避免 `local_costmap`/`global_costmap` 丢失参数作用域。composable 节点和独立进程保留相同节点名、参数作用域及速度重映射。

| 文件 | 内容 |
| --- | --- |
| `ros2_ws/src/k1muse_bringup/config/slam_mapping.yaml` | `map`/`odom`/`base_link` 帧、`/scan`、`mode: mapping`、`start_new_map_at_robot_origin: true`、0.1 m 栅格、0.02～12 m 激光范围、Ceres 2 线程 |
| `ros2_ws/src/k1muse_bringup/config/nav2_navigation.yaml` | 第 3.2 节的 AMCL、DWB、costmap、规划器、平滑器和行为树参数 |
| `ros2_ws/src/k1muse_bringup/launch/navigation.launch.py` | 地图 YAML、容器/多进程切换、速度输出重映射 |
| `ros2_ws/src/k1muse_web/scripts/map_store.py` | PGM/YAML 解析、地图 ID 计算、点位格式校验和原子写盘 |
| `config/web.yaml` 或 `ros2_ws/src/k1muse_web/config/web.yaml` | 地图目录、导航组合开关、模式准备窗口和 Foxglove 配置 |

整机启动时 `maps_directory` 取仓库 JSON 所在目录，网页独立启动时随仓默认值为 `config/maps`；地图、点位文件遵循[仓库规范](warehouse.md)中的路径约定。地图列表和点位操作以 `map_id` 选择文件，不把“最近修改时间”策略作为唯一选图方式。

### 4.3 时间窗口与诊断

| 项目 | 语义 |
| --- | --- |
| 短交接 RPC | `web_operator` 与 Manager 的 `navigation_control_timeout_ms` 默认 1000 ms，允许 1～2000 ms；不是行程期限 |
| 组暂停/恢复 | 独立 15 s 异常等待上界，单次异步调用；不占用速度门 1 s 回执语义，不逐帧重发；恢复耗时可单独记录 |
| 网页模式/定位准备 | `mode_prepare_timeout_sec` 默认 60 s；等待用户提交初始位姿本身不计时；取消接管使用原窗口 5 s；前端对模式/定位准备等待 90 s |
| 生命周期 change_state | 无显式 timeout 时，服务发现 5 s、回执 15 s 并检查 success；有显式 timeout 时沿传入值。构造期 GetState 发现可能持续等待，不能宣称所有 Nav2 等待都有统一的 15 s 总界 |
| Goal 准入 | 网页 5 s 无 ACK 时标记 `admission_unresolved`，操作保持 running；迟到回执仍处理，不按拒绝重发 |
| 导航行程 | 取药段 `limits.navigation_timeout_sec` 模板为 120 s，超时请求原取消和收尾；普通 `NavigateToTask` 不附加同样的总期限 |
| 末段统计 | 0.30 m 首次进入只记录诊断，离开后累计仍保留；真实终态冻结 `elapsed`、`near_elapsed`；`pose_age` 为最后有效反馈源龄，反馈折线不是物理里程 |

## 5. 验证状态与已知边界

- 当前实现已包含建图原点处理、地图身份、Nav2 九节点启动、先转向后平移补丁、计算模式暂停/恢复、速度门和停稳交接。导航栈、地图和业务目标的实际可用性依赖现场地图、TF、雷达遮挡区、初始定位和底盘状态。
- 已知边界一：默认容器模式与多进程模式共享同一节点表和参数，但容器/组件动态加载、生命周期真实回执和长期负载仍应在目标硬件上验证；静态九节点类型核对不能替代实际加载。
- 已知边界二：`global_costmap.static_layer.footprint_clearing_enabled` 必须作为启动参数加载生效。当前上游实现中运行时动态设置该 BOOL 参数可能返回成功但未改变内部静态层状态，且静态层无更新时不保证清理范围随机器人移动；不能把该开关视为运行期已验证的自体过滤。
- 已知边界三：普通 Twist 消息不携带 Goal 身份，速度门只能依据目标、上下文、速度来源、源龄和状态进行约束；不等同于对每个延迟包做归属认证。局部速度检查与 Nav2 速度输出路径也不同。
- 已知边界四：初始位姿由操作者显式提交，系统不自动猜测或从上次会话恢复；无有效初始位姿时不得进入导航。AMCL、TF 和代价地图的现场参数需按实际安装和地图复核。
- 当前验证覆盖主机配置/参数一致性、导航生命周期和速度交接逻辑；现场闭环仍应结合目标版本核验容器加载、真实定位、转弯与到达、取消/迟到回执、局部扫描、抓取和返航，不应将历史结果外推为所有地图和工位均通过。
