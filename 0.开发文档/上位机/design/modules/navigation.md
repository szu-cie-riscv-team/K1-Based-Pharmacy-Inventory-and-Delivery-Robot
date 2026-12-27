# 建图、定位与统一导航设计

## 概述

本文说明 K1Muse 的建图、定位与导航控制设计。系统使用固定 ROS 2 Humble 版本的 `slam_toolbox`、AMCL、NavFn 与 DWB，项目自身负责受控的新图坐标、地图与标点绑定、单目标上下文、模式与速度交接，以及按阶段启停导航计算。导航组按段 `PAUSE/RESUME` 与默认 `component_container_isolated` 部署已接入源码；现场使用显式多进程，显式多进程下的暂停/恢复、降载及盘点 A/1 闭环通过，默认容器在目标板动态加载失败。实现与关键函数见[导航 Spec](../../spec/navigation.md)，启动准备见[启动模块](startup.md)，资源分配见[系统说明](../system.md)，历史测试条件与后续项见[导航与网页状态分析](../reviews/导航与网页状态分析.md)。

## 1. 边界与责任划分

系统不自建 SLAM 或路径规划器，采用成熟组件并明确所有权：

| 责任 | 所有者 | 关键边界 |
| --- | --- | --- |
| 原始速度、里程计与串口 | `communication` / `chassis_odometry` | 同一 `STATUS` 中的世界速度转换为机体系；默认发布唯一 `odom→base_link` |
| 可选融合 | 一个 `robot_localization` EKF | 仅融合轮式 `vx/vy/wz` 与 IMU `wz`，替代最终 odom/TF 发布者；默认关闭，精度收益未验证 |
| 新图与 `map→odom` | 建图时的 `slam_toolbox` | 使用既有扫描匹配、Ceres 和重处理变换；与 AMCL 互斥 |
| 已有图定位与 `map→odom` | 导航时的 AMCL | `OmniMotionModel`，消费激光与最终 odom；`initialpose` 不重置轮式或 EKF 状态 |
| 地图/标点、模式、定位与最终速度 | `web_operator` 及其文件工具 | 单一模式/操作槽；不能把浏览器会话当作机器人任务所有者 |
| 业务导航目标与取消 | TaskManager | 一个活动目标；取药内部导航段复用同一成员函数，没有自发子 Action |
| 导航计算启停 | `web_operator` | 复用原生命周期客户端，按 Manager 的阶段请求执行 `PAUSE/RESUME`；不拥有业务 Goal |

`map→odom→base_link→base_laser` 是导航所需 TF 链，不新增 `base_footprint`。建图与定位只使用平面底盘，升降和机械臂的安装高度不等于底盘 TF。当前 footprint 为 `base_link` 周围约 39.6 cm 见方的固定矩形，不随机械臂伸出自动扩展；任务仍需按既有机械姿态规则交接底盘。

## 2. 可控的新图坐标

第一帧被 SLAM **成功接纳**的扫描对应的底盘 odom 位姿记为 `T₀`，新空图复用原重处理变换 `C = T₀⁻¹`；该底盘位姿在 map 中为 `(0,0,0)`，初始前方为 `+X`、左方为 `+Y`。归零时刻不是点按钮、收到第一条扫描或保存地图的时刻，也不是雷达光心。

- 只在空图正常处理时初始化，成功入图后才冻结；失败扫描不占用起点机会。已加载非空图或反序列化后不再归零。
- Ceres 保留按稳定节点 ID 查找的首节点约束，避免 `unordered_map` 重排使引用失效；`Clear` 不换锚，`Reset` 清锚，缺失锚点时跳过优化，不默选另一个节点。
- Web 临时监听本次新会话的 `/pose`，确认归零，再等待地图/扫描与停稳后才开放建图遥控。
- 保存后的占据栅格 corner origin 仍由地图范围决定，可以为负值；机器人 map 原点为零不意味着 YAML 的 origin 也必须为零。前端保留地图几何旋转与像素 Y 翻转，不通过旋转 PGM 或画面掩盖误差。初向可控不等于墙体自动轴对齐，也不等于轮滑或漂移被消除。
- 网页保存 PGM/YAML 后计算 `map_id`，再为新 ID 缺失的点文件创建 `建图起点:(0,0,0)`；已有同 ID 点表不覆盖。直接由 `map_saver` 或 SLAM 保存不会自动创建该点。返航仍是普通命名点解析；旧图缺点应按实际位置补标，不猜测为零位。

## 3. 上下文与速度的分别交接

地图与标点只在加载或保存边界校验和复制，Manager 不逐 Goal 读文件或计算图哈希。Web 先 `suspend` 关闭准入，再准备地图、定位和点表，最后通过 `configure` 提交完整快照；新 Goal 与换图等操作竞争原单槽，不排队。

启动定位分两段：`map_server`/AMCL 处于 active 且地图到达后，可以提交 `initialpose`；收到本次新 AMCL 位姿与新 TF 后，再确认 Nav2 各组件和 `STARTUP` 的真实回执，最后提交 Manager 上下文。首次准备保持原 `STARTUP→active` 建立上下文的方式，在统一准备助手交接前再进入 `parked` 待机；后续按第 5 节恢复或暂停。空闲导航可沿同入口重定位；预期 `paused` 允许保留准备状态，旧 Goal 未决、业务在途或未停稳时仍沿原规则处理。重定位不清 `holding`、不重放旧任务、不默认清 odom。

```text
任务：manager接受目标 → 必要时RESUME确认 → starting关门ACK → Nav2受理
    → running开门ACK → Nav2真实终态 → 终态关门ACK
    → 原停稳交接 → PAUSE确认 → 局部业务或上层结束
速度：Nav2/smoother 或 manager-local → web_operator → /cmd_vel → communication
```

- 关门 ACK 确认速度来源已经关闭。Web 以本次关门后的里程计重新计算停稳窗口，并在停稳回执中返回所用帧的源时间。
- Manager 使用已有里程计订阅完成交接，等待沿用本次 RPC 的超时。取消接管手动时需要另等真实终态与新鲜低速反馈；完整取药取消不能只取消其导航子段。
- 原速度门仍使用阶段边界短 RPC；计算启停另作一次异步组切换，不增加逐速度 RPC、额外调度节点或历史任务库。
- 浏览器关闭不取消已受理任务；恢复页面不重发 Goal。

## 4. 全向运动与末段控制

AMCL 使用 `OmniMotionModel`；DWB 保留对称 X/Y 平移和中心点 `PathDist`/`GoalDist`，不使用车头前方点的 `PathAlign`/`GoalAlign`。运动顺序明确为：先原地转到目标点最终朝向，再用零角速度平移到目标 XY。原 DWB 按这两个阶段在轨迹生成之前筛选候选；对齐状态在每个控制周期重新判定，超差即退回纯转阶段，恢复或扰动改变朝向后会重新对齐。系统不等待实测角速度精确归零。

- 远点 `RotateToGoal` 只增加最终 yaw 评分；原近点减速/停止与其他 critic 保留，仅在已对齐且距目标不超过 XY 容差时补一个停止候选，避免远处停止候选与平移竞争。
- 恢复行为树去掉 `Spin`，保留清代价地图、`Wait`、`BackUp`。不新增控制器或导航目标。
- 同目标重规划仍只重置 critic，但对齐状态不跨周期保留：每一步按目标最终 yaw 重新判定，恢复或扰动改变朝向后自动退回纯转，不需要依赖新 plan 或 activate 复位。不比较受定位变换影响的 odom 终点。
- 原开关缺省为 `false`，项目开启；初转与 `GoalChecker` 角容差同为 0.15 rad，DWB 与 `GoalChecker` 的 XY 容差同步为 0.12 m，NavFn 保留目标四元数。保留原速度门、生命周期与碰撞检查，不接入 Rotation Shim；恢复行为树使用 bringup 的 no-spin 版本。
- 上游 Rotation Shim“同目标不重复初转”的做法仅用于对照，实际复用现有 DWB。近点容差、规划替代终点及定位误差仍独立存在；“零角速度”指输出命令，不承诺消除机械或里程计漂移。
- 先转后走及对齐状态重判的修正已在本地实现并通过 K1 局部构建；目标板现场加载与仓库末端复测仍需完成。仓库末端卡死的现场证据见[导航与网页状态分析](../reviews/导航与网页状态分析.md)。

DWB 与 `SimpleGoalChecker` 的位置容差同步设为 0.12 m，角容差同步设为 0.15 rad。控制器按规划路径末端判定到达；原目标不可达时，NavFn 仍可在现有容差范围内寻找替代终点。`stateful` 会锁存本次检查已满足的位置条件。该代码契约差距见[导航与网页状态分析](../reviews/导航与网页状态分析.md)，不能表述为已经解决“精确到架”的能力。

Manager 记录相对原目标的误差、首次进入 30 cm 附近后的耗时、恢复数和反馈折线/转角；这些信息仅用于诊断，不新增近点硬超时或成功判据。反馈 map 位姿受 AMCL 修正和采样影响，不是轮子里程。普通导航没有 Manager 整段 deadline；取药导航段另有任务配置期限。

## 5. 导航计算启停与容器部署

### 5.1 默认部署

默认以官方 `component_container_isolated` 承载同一九个顶层节点，各节点分别使用执行器。navigation launch 的 `use_composition=true` 与 Web 参数/配置的 `navigation_use_composition=true` 保持一致；保留显式 `false` 用于原多进程对照和排错，不同时运行两套。

完整参数同时交给容器和组件，保留内部 costmap 参数、节点名、两组生命周期管理器和原速度路线；不打开 IPC，也不切换 DDS。容器模式只合并部署，不合并定位组与导航组的生命周期。容器崩溃按原所属进程退出收尾，不自动改用多进程重启或重放 Goal。已有入口的静态类型核对不代表 K1 动态加载已通过，也不承诺零拷贝、CPU 降幅或固定恢复耗时。

### 5.2 暂停范围与切换时机

`lifecycle_manager_navigation` 只管理 controller、planner、behavior、bt_navigator、velocity_smoother 五项。对其调用标准 `ManageLifecycleNodes::PAUSE/RESUME`；controller 和 planner 带动内部 costmap 停用/恢复，smoother 取消/重建定时器。局部业务期间定位组的 `map_server`/AMCL 保持 active；正常待机时沿其原生命周期组暂停。雷达、odom 与基础 TF、Web 最终速度门与硬件通信保持常驻。暂停不 cleanup、不退出容器、不重新定位、不清地图或 Manager 上下文。

| 边界 | 确定行为 |
| --- | --- |
| 首次定位准备 | 沿原 `STARTUP` 并确认 active，再提交 prepared 上下文；统一助手交接前暂停导航及定位，进入 `parked` 待机 |
| 普通导航、到架、换架、盘点重定位重扫、返航之前 | 等待原推理许可释放；`parked` 并行恢复定位组与导航组，均成功且原 TF 条件满足后走 starting/Goal 链；`paused` 只恢复导航组 |
| 正常导航段结束 | 等真实终态、原速度门关闭及原停稳反馈，再 PAUSE 一次；到架后才继续局部扫描或抓取，完整业务结束或普通导航结束后进一步暂停定位，进入 `parked` |
| 同架扫描、换层、端点修正、抓取及后撤 | 保持 `paused`；manager-local 及 ARM/LIFT 继续沿原执行链，不因短动作或每层切换恢复导航 |
| 需要 Nav2 才能执行的重试 | 先结束原局部运动，RESUME 后走原 Goal；新导航终态后再 PAUSE |
| 取消、失败或切换模式 | 先处理原 Goal/局部动作的真实收尾；不为取消专门 RESUME，退出导航模式仍由原 Web 停止所属组 |

完整阶段及核心/IRQ 分配见[系统说明](../system.md)。导航组暂停与取送人工 pause、盘点不支持暂停/续扫分别独立；NAVIGATION 模式与业务占用继续保持。空闲重定位允许导航组处于已确认的 `paused`，保留该计算状态；不会因 `paused` 重新 `STARTUP` 或清零 odom。

### 5.3 所有者、状态与回执

TaskManager 只在上述原业务边界调用一个内部计算模式请求；Web 复用既有 `manage_` 和 `localization_manage_` 生命周期客户端执行并回送结果。公共 Nav2 Goal 仍只由 Manager 提交，速度门仍只由 Web 控制。不新建节点、Action 类型、线程、通用资源管理器或空闲扫描器。恢复 active 时两组 RPC 在同一请求内重叠，暂停仍按“导航 → 定位”顺序。

- 并行恢复已接入源码：将 TF 等待从两组 RESUME 之间移到最终回执前，Nav2 内部节点顺序和 bond 均不改。一个 `ComputePending` 保留两组在途位，失败或超时后等待其余回执退出，不用额外线程或新 timer。CPU 与恢复时间收益尚未测量。
- Web 维护小型计算状态 `active/pausing/paused/resuming/unknown`；准备上下文是否存在仍使用原 `prepared/ready` 状态。预期 `paused` 不是 `navigation_not_prepared`，也不是节点消失；只有即将发送 Nav2 Goal 时需要 active。对已处于目标状态的请求立即返回，不重复调用上游。
- 状态转换仅由请求和真实回执驱动，不逐帧或每秒遍历生命周期；首次准备及异常核对复用原查询能力。
- 计算请求复用现有内部 `/k1muse/web/navigation/control`，字段与调用链见[导航 Spec](../../spec/navigation.md)。它独立于 1 s 速度门短 RPC，异步等待整组回执；不在单 executor 回调里阻塞，也不插入固定 sleep。
- 各组上游回执成功后才记录对应的实际 active/paused；全部所需回执及原定位恢复条件通过后才回复成功。取消与迟到回执按原 Manager 实例、context 与请求身份处理，不重发未决请求。
- 组切换失败或超时归原任务错误收尾，保留实际导航终态与未决资源信息，不假称已暂停或恢复，不补发 Goal，也不自动重启。换架或返航前的 RESUME 确认服务于实际运行依赖，不增加新的定位精度、库存、抓取或传感器准入门限。首次准备后的预期 active 与后续 paused 都属于合法 prepared 上下文。

### 5.4 依据、开销与验证

采用固定 Humble Nav2 的 [lifecycle manager](https://github.com/ros-navigation/navigation2/blob/3c3db59d6969d8ecee8e68468693d006397f4a0c/nav2_lifecycle_manager/src/lifecycle_manager.cpp)与 [costmap 停用/恢复](https://github.com/ros-navigation/navigation2/blob/3c3db59d6969d8ecee8e68468693d006397f4a0c/nav2_costmap_2d/src/costmap_2d_ros.cpp)，容器沿 [Humble 动态组合](https://docs.nav2.org/rolling/configuration_and_development/migration_guides/galactic/Galactic/#dynamic-composition)方式；比较过程与历史负载见[导航与网页状态分析](../reviews/导航与网页状态分析.md)，不移植外部业务框架或新增依赖。

保留 15 Hz 控制/smoother、15³ 采样、costmap 原频率、真实障碍和角度判据；不改 controller、雷达频率或默认 EKF。active 无 Goal 时 costmap 仍更新，暂停旨在停止这部分确定的周期工作；进程、配置、部分 TF/DDS 工作仍驻留。恢复需要重新激活与更新，耗时必须实测，不能把 1 Hz 更新直接推算为固定 1 s，也不以设计替代降载结果。

显式多进程下，两组生命周期独立、`PAUSE/RESUME`、原速度链以及同图同相机下 active 无 Goal 与 paused 的 CPU、切换时长测量已经完成。容器加载实测失败，需先修复插件链接依赖，再作容器与多进程对照。到架后 A/1 扫描与返航已有实物证据；同架换层、换架及取送局部业务仍需按实际场景验证。取送保持原抓取流程；深度按需处理尚未纳入本设计。

固定来源：`slam_toolbox` 提交 `1729c0fe5832c796030bf183d0013f7eed594ae7` 及本地原点/Ceres 补丁；Nav2 提交 `3c3db59d6969d8ecee8e68468693d006397f4a0c` 及本地构建/生命周期补丁。全向评分依据为同版本 [RotateToGoal](https://github.com/ros-navigation/navigation2/blob/3c3db59d6969d8ecee8e68468693d006397f4a0c/nav2_dwb_controller/dwb_critics/src/rotate_to_goal.cpp) 与 [Twirling](https://github.com/ros-navigation/navigation2/blob/3c3db59d6969d8ecee8e68468693d006397f4a0c/nav2_dwb_controller/dwb_critics/src/twirling.cpp)，没有引入新 controller 或通用速度仲裁器。

## 6. 可选 USB IMU 与 EKF

融合仅使用轮式 body 系 `vx/vy/omega` 与 USB IMU 的 `omega_z`，保留全向横移能力。官方 `robot_localization` 单 EKF 接管最终 odom/TF，原始发布者退到 `wheel_odom` 速度输入，不重算 MCU 积分，也不重复融合原始 pose。默认关闭，不引入新的估计器管理节点，细节见 [IMU/EKF Spec](../../spec/imu_ekf.md)。

当前驱动/模拟接入与真实角速度输入已有历史证据；实物方向、方差与误差改善尚未验证。无绝对航向时仍会漂移，不能仅由曲线平滑判断精度提高。

## 7. 验证状态与限制

- 建图原点、地图与点位文件、模式与操作槽、速度门、Nav2 目标交接以及按段计算启停已接入源码；现场使用显式多进程。
- 显式多进程下暂停/恢复、降载和盘点 A/1 闭环已有验证；默认 `component_container_isolated` 在目标板动态加载失败，必须先修复插件链接依赖，再作容器与多进程的性能对照。
- 先转后走的两段采样与“每个控制周期重判对齐状态”修正已本地实现并通过 K1 局部构建；目标板加载、仓库末端停走与恢复场景的复测尚未完成。
- 并行恢复定位/导航两组已接入源码，但目标板实测与 CPU/恢复时间收益尚未测量。
- 已知边界仍然存在：DWB/GoalChecker 按路径末端判定到达，与原目标位置存在契约差距；`map_id` 已纳入四项解释参数并为标准 `map_saver` 保留旧 ID，兼容与未部署边界见[导航与网页状态分析](../reviews/导航与网页状态分析.md)；冷启动定位与静态层参数生效问题仍有已知限制。
- 深度按需处理、容器与多进程性能对照、同架换层/换架及取送局部业务场景仍需分别验证；历史结果不自动外推为当前版本通过。
