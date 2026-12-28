# 平台交付契约

## 概述

平台交付在取药任务取得实际药盒后，把药盒从手持、右槽或左槽放回平台，随后恢复机械臂 ready、退出接近位，继续取药或返航。外放转发、交付阶段、动态对齐、交付数量以及调试、网页和语音适配均已接入；现场 YAML 已启用交付并调整释放工作点，安装模板仍默认禁用且释放偏移为空。常规流程已完成实机验证。

设计说明见[平台交付模块](../design/modules/platform_delivery.md)，现场参数与验收分析见[控制与抓取分析](../design/reviews/控制与抓取分析.md)。取药流程归[取药契约](fetch.md)，固件动作与串口载荷归[底层通信](communication.md)，机械臂通用动作边界归[抓取契约](grasp.md)。

## 1. 功能与范围

- 正式入口保持原 `FetchDrug`，语音、网页与调试请求不变：当本趟满三盒，或全部药品项正常结束搜索且仍有载物时，若 `delivery.enabled=true`，则直接进入平台交付。交付仍占用同一任务与推理业务许可；最后完成卸货并返航后才结束 `FetchDrug`。取消或失败不会转入交付；没有药盒时按原路径返航。盘点不调用平台交付。
- `FetchDrug` 的 Goal 不增加目的地、落点、抓法或新的语音意图。Result 与 Feedback 各增加 `uint8 delivered_quantity`，保留原 `requested_quantity`、`planned_quantity`、`fetched_quantity` 以及 `stage`、`message`，默认值为 0。`enabled=false` 时保留原装载返航，不能把 `delivered=0` 解读为失败。
- `FetchDrug` Goal 使用多药清单（见[取药契约](fetch.md)）；全单总量保留，`Result.items` 增加逐药交付数。hand、right、left 槽位同时保存规范药名；`complete_delivery_item` 在来源真实成功时增加对应药品的已交付数并清除槽位身份，不修改原 Holding 真值或动作顺序。
- 启用交付后，有货的正常任务要求本次实际载物全部外放、ARM 恢复 ready、退出接近位并返航全部完成，才返回 `SUCCEEDED`；正常搜索无货时跳过卸货、直接返航，同样如实报告数量。允许 `fetched < planned`，此时 `message` 必须说明不足。已确认失败收尾后为 `ABORTED`，取消完成收尾后为 `CANCELED`；在途命令或资源回执未决时保留业务占用或 `blocked`，不因超时释放所有权。已完成数量不回滚。外放完成但返航失败时仍保留 `delivered=fetched`，终态失败原因是返航，不能错误报告为交付失败。
- 独立调试新增 task/control 操作 `start_delivery`，`task_debug.py` 的 delivery 子命令只转发这个短请求。在交付已启用、Manager 空闲、已有准备上下文、已知实际载物且姿态与硬件满足原运输要求时，受理后立即返回 `goal_id`，执行同一平台交付并返航；结果沿 `inspect`/`last_result` 查询，取消沿原 cancel。短请求 ACK 与调试命令退出只表示受理，不表示卸货完成。它不接受客户端虚构的载物位置或数量，不发送 `confirm_empty`，不跳过导航与定位，也不建立第二个 Action；进程重启后的未知载物不能通过这个入口强行认领。空载没有独立卸货任务。
- 独立调试入口复用公共准备与硬件条件，不套用取药的空载准入；它没有取药过程，不伪造新的 `fetched` 数，也不扣库存。
- 复用原 `before:delivery_navigate` 以及 `before/after:delivery_hand/right/left` 断点，不拆分固件内部步骤。独立调试需要本进程已有可信载物，例如完成取药后停在交付导航前的断点，取消当前任务并等待真实收尾，保留已结算载物后再调用 `start_delivery`。直接继续断点则沿同一 Fetch 执行。调试无需重启 Manager、切换 `enabled` 或增加“确认载物”接口。

## 2. 实现结构

| 实现位置 | 职责与调用 |
| --- | --- |
| Manager `FetchConfig` / `load_fetch_config` 及原加载边界 | 增加 `delivery` 小结构并只解析一次；禁用时不加载物理点位，启用时读取第 4 节字段；错误只影响依赖它的取药或独立 delivery，不阻断独立 survey |
| Manager `task_manager_fetch.cpp` | 原正常返航分叉进入交付；逐盒取药结算不变；最终结果包含交付数；独立调试复用业务占用与收尾 |
| Manager `task_manager_delivery.cpp`、`task_manager_marker_alignment.cpp`、`task_manager_placement.cpp` | `begin_delivery` 初始化实际来源表并导航；`advance_delivery` 推进查码、对齐、逐条外放、恢复与退出；`on_alignment_cv`/`on_delivery_point` 消费原小消息；`complete_delivery_item` 仅在本条整链成功时结算，不另建库或执行节点 |
| Manager 原 Active、advance、硬件回调、导航回调、局部移动及取消入口 | 增加 `DeliveryRun` 与相应路由；独立 delivery 无上层 Action handle 也能进入 advance 与收尾；正常 Fetch 在 DeliveryRun 活动时优先路由交付；导航腿内仍走原导航推进，不因 idle 许可回调提前卸货 |
| interfaces `ArmCommand.action`、communication 原 goal/encoder/执行进度帧匹配 | 增加 16/17/18 与 16 字节编码，沿原单 pending 与真实终态；详见[底层通信](communication.md) |
| interfaces `FetchDrug.action`、Manager、voice、web、调试消费者 | 增加 `delivered_quantity`；`stage`/`message` 显示取送整体结果，voice 不在取完时提前释放业务 |
| web `robot.launch.py` 及原 prepare 能力摘要 | 把 `delivery.enabled` 加入唯一 CV 包含条件；助手沿原 Fetch 准入摘要显示交付配置问题，不新建准备流程 |
| 原 `inspect`/`last_result`、`task_debug.py` | 显示交付阶段、当前来源、交付数与原 transport；增加独立调试操作，不新增后台轮询服务 |

函数名表示实现落点，不要求一个函数对应一层抽象；简单坐标加法与来源筛选留在所属函数内。只在现有硬件完成和导航交接处增加阶段路由，不复制一套 Action 客户端、deadline 或运动执行器。原 `business()` 应覆盖独立 delivery；取药与盘点专属计数器和边界分支不能误作用于它。

## 3. 入口、结果与独立调试

### 3.1 正常取药链路

正式入口仍为 `FetchDrug`。取药任务的正常结束分叉进入交付；交付阶段继续持有原业务占用和推理许可。`business()` 判定覆盖整个取送过程，KWS、ASR、LLM 不在取药与交付之间恢复。最终结果中的 `delivered_quantity` 与逐药 `items[].delivered_quantity` 反映真实外放事实；`message` 使用取送整体结果，`stage` 在交付各阶段保持可查询。

### 3.2 独立调试入口

`start_delivery` 复用同一套 `Active`、准备上下文与硬件条件。它不创建新的 Action，不接受客户端指定的载物数量与位置，不修改 `fetched` 或库存。`task_debug.py` 的短请求返回和命令行退出仅代表任务已受理；实际执行结果通过 `inspect`/`last_result` 查看，取消通过原 cancel 操作发起。独立模式没有 Fetch Action handle，取消不能落入 Fetch 的 handle 解引用，也不能等待 Fetch 取消状态。

### 3.3 接口与客户端配套

接口生成物需要与 Manager、voice、web 及真实客户端一起更新，不混用新旧版本。`FetchDrug` 的清单契约以[取药契约](fetch.md)为准，`delivered_quantity` 与 `delivery_status` 由 Manager 在结果中派生，不另建常驻状态发布者。

## 4. 配置契约

现有 `config/fetch.yaml` 增加一个启动配置段，继续通过 `fetch_config_file` 显式传递。既有文件没有 `delivery` 段时视为 `disabled`；若段存在且启用，必需字段损坏或缺失时报告错误，不静默回退到旧取药路线。所选地图点位于原地图标点文件，仓库 schema 与库存文件不变。

```yaml
delivery:
  enabled: false
  point_name: LandingPlatform
  marker_id: null
  camera_distance_m: 0.50
  preferred_release_z_m: -0.04
  alignment_tolerance_m: 0.01
  marker_search_height_m: 0.60
  retreat_distance_m: 0.15
  release_offsets_m:
    hand: null
    right: null
    left: null
```

以上为安装模板，不是可直接启用的现场标定。`marker_id` 与三个向量必须现场填写；-0.04 只是待调整的工作 Z 初值，不代表平台已标定。初次找码高度固定由 `marker_search_height_m` 配置，卸货高度从平台标记深度计算。三个来源共用一次对齐。

| 字段 | 含义及唯一校验位置 |
| --- | --- |
| `enabled` | 启动开关，缺省 `false`；不支持运行中 reload 热切换 |
| `point_name` | 当前地图已有的接近点名，缺省 `LandingPlatform`；加载时校验字符串，任务准入使用原 resolve 冻结该点与 `return_point` |
| `marker_id` | `DICT_4X4_50` 整数 0～49，0 有效；启用时必填。加载仓库/导航上下文时建立与本图货架 ID 的冲突结果，准入读取该结果一次；冲突只使平台交付不可用，不改货架 ID，也不使盘点全局失效 |
| `camera_distance_m` | 相机相对码的机器人前向距离，正有限，缺省 0.50 m；不是底盘中心距码或欧氏距离 |
| `preferred_release_z_m` | 标记导出的手中释放 TCP 所需 arm_base 工作 Z，有限值；只用于计算共同升降修正，不是离地高度 |
| `alignment_tolerance_m` | 前向距离、相机横向、参考释放 Z 的同一观测误差容限，正有限，缺省 0.01 m；只决定是否再次纠偏，不用于二次复判 MCU 执行器到位 |
| `marker_search_height_m` | 找码时升降平台离地高度，默认 0.60 m；行程为“该值 − `geometry.lift_zero_height_m`”，零位 0.222 m 时为 0.378 m。加载时按原 LIFT 行程范围校验；只决定初次观察高度，最终高度仍由码深度决定 |
| `retreat_distance_m` | 全部卸货并恢复 ready 后沿当时车身后向的退距，单位 m，缺省 0.15；加载时一次校验为非负有限数，0 表示跳过。属启动快照，修改后重启 Manager，不通过 profile reload 热切换 |
| `release_offsets_m.hand/right/left` | 启用时均必填三个有限数，定义码中心到各来源最终释放 TCP 的 arm_base 轴向偏移，单位 m（当前 +X 前、+Y 左、+Z 上），与 `p_A` 使用同一坐标系。手盒取盒中心、右盒取右、左盒取左；实际夹持差异在这三个向量中一次标定，不再叠加间距或抓取补偿 |

- 静态字段校验在加载边界进行一次，运行时不再次判断向量长度或字段存在。交付没有单独配置文件、复制步骤或网页通用 YAML 编辑；当前 `config_dir` 不能隐式替代 `fetch_config_file`。
- 原 `grasp.mode` 只选择取药方式，不改变平台交付固定的顶放姿态；切换取药方式后需要使用匹配该手持夹持关系的 hand 释放偏移，不自动推导新的标定。
- 复用原 `limits` 的源龄、观测、服务、动作与导航期限。原 `framing.timeout_sec` 作为一次查码加对齐的总预算，`limits.max_align_attempts` 作为本次交付的实际纠偏动作预算；原搜索速度与局部移动控制继续使用。
- `DeliveryRun` 计数独立于各盒抓取计数，进入平台交付时清一次，不清除抓取结果；查码观察站由有限行程表约束，不消耗纠偏次数，也不重置总期限。沿用已有合法动作、行程与单步能力，不新增累计距离安全表、二次工作空间矩形或单独看门狗。
- 总预算从进入 `delivery_locate` 起累计，包含视觉/TF 准备、观察、升降、局部移动与停稳交接；查码与对齐切换阶段不清零，不沿用上一盒已消耗的 `framing_elapsed`。使用既有时钟与 deadline 机制计算剩余时间，进入阶段、产生新观测或新服务期限都不能重新获得完整预算。显式调试暂停期间按原规则暂停计时，恢复后继续使用剩余预算；冻结释放点后结束该预算。若期限在不可取消的 LIFT 或未决服务中耗尽，记录错误并等待真实回执，不先发送下一动作或丢弃所有权；不为总预算新建常驻定时器。

### 4.1 平台码号的分配与变更

- 平台 ID 由部署者显式选择并写入 `delivery.marker_id`，Manager 只按启动快照匹配；不在启动、接单、增删货架或扫码时自动选号或改号。`LandingPlatform` 点名与货架排列顺序都不用于推导 ID，也不把点名、坐标或 JSON 写入纸码。
- 本次部署建议选择 49。示例仓库快照中 A/1 使用 0/1、A/2 使用 2/3、B/1 使用 4/5、B/2 使用 6/7；49 在该快照中未被占用。该建议需与部署时的实际配置一致，不代表已经读取板端最新状态、修改现场 YAML 或完成打印贴码。选择高端 ID 可以避开现有网页从 0 向上选择空闲号的常用范围；49 仍是可配置值，不在协议或检测器中固定编码。
- 确定 ID 后打印同一 `DICT_4X4_50` 图案，固定在平台中心对应的远端位置，保持 YAML 值与纸码一致。修改平台 ID 需要显式修改 YAML、替换纸码并重启加载；增删货架不改变已选平台 ID，移除的旧纸码不能留在现场造成歧义。
- 当前网页的“分配空闲 ID”只统计仓库草稿中的货架边界；没有跨文件读取 `delivery.marker_id` 或自动为它保留号码的实现，不能宣称网页会自动避让。操作者分配货架 ID 时应避开已选平台号；不增加跨文件分配器、ID 注册服务或额外网页配置依赖。
- 若配置确实重号，沿既定加载与上下文建立时的一次冲突检查报告交付不可用，不自动替换实体码号，不逐帧重复检查，也不影响无此冲突的盘点层。没有空闲 ID 时需要人工调整实际部署，不能使用字典范围外的号码。

## 5. 状态、观测与坐标

内部 `DeliveryRun` 只保存当前阶段、过滤后的至多三项来源、当前下标、已交付数、纠偏次数、总预算时钟、源时间屏障、最后有效点、冻结释放点、`LandingPlatform` 目标朝向以及冻结退让 odom XY/yaw；不保留已不用的导航接近 XY，不保存图像、逐帧历史或事务日志。独立调试与正常 Fetch 调用同一结构。来源下标表示当前动作，交付数表示成功事实；终态成功到空闲交接之间可以相差一盒，不能把两者当作同一游标提前推进。

| stage | 行为与完成条件 |
| --- | --- |
| `delivery_navigate` | 关闭取药视觉，沿原导航到已冻结的 `LandingPlatform`；成功并停稳后暂停导航计算 |
| `delivery_locate` | 取得 CV 许可，相机对齐，`depth_mode=marker`。先到配置的固定找码高度；停稳后观察，找到唯一正确 ID 后请求同源深度；缺码按原观测期限失败 |
| `delivery_align` | 先纠正底盘朝向，再调整升降和底盘 XY，逐次完成或基于新观测复看；共享总期限与纠偏预算；成功后冻结 `P_hand/right/left` 并关闭视觉 |
| `delivery_unload` | 保持底盘与升降位置；执行前坐标拒绝可进入 `arm_adjust` 一次；按手→右→左跳过空位，按[抓放停稳交接](grasp.md)逐条发送 0x10/12/11；配对的成功终态与更新后的空闲状态到齐后结算并推进下一条。扩展固件还需释放事件、终态空爪以及新 STATUS 确认 Carry 和空爪 |
| `delivery_ready` | 全部外放结束，以原 ARM 动作到选中 `profile.ready`，保持实际升降行程；真实成功且新鲜空闲后冻结一次后退目标 |
| `delivery_withdraw` | 沿原局部控制从冻结的车身后向退 `retreat_distance_m`，保持冻结朝向；0 跳过；超出原单步能力时分段到同一目标，不回到导航接近 XY，不回放历史速度 |
| `return` / `finish` | 恢复导航返回原 `return_point`，再执行原业务收尾；无需人工 `confirm_empty` |

退让目标只在 `delivery_ready` 的匹配成功或新鲜空闲交接处计算一次：由当前 odom 位姿 `(x, y, yaw)` 得到 `(x − D·cos(yaw), y − D·sin(yaw), yaw)`，`D=retreat_distance_m`。暂停恢复及原单步上限分段只追踪同一个目标，不能每次 advance 重新退一份 D；使用原局部速度、位置与朝向容差、deadline 及停稳交接，结束后再决定下一目标。取药本趟交付三盒且有未完成项时，沿用原任务号回到 `Prepare`，继续当前未取齐药品或下一项。没有后续取药目标时返航。每段局部运动在关门后请求一次 `wait_stopped`，结合 Manager 的新鲜里程计和硬件空闲检查推进交付阶段并更新观测源屏障。退让期间视觉保持关闭，不新增定时器、节点、障碍检测或门限；失败或取消仍沿原收尾，不自动返航。

### 5.1 初次观察与深度请求

- 首次进入 `delivery_locate` 只发送一次固定高度 LIFT，目标行程为 `marker_search_height_m − geometry.lift_zero_height_m`；真实结束并有新鲜空闲后开启原 CV/深度观测。找码高度默认指升降平台离地 0.60 m，不是 0.60 m 升降行程，也不保证相机光心恰在 0.60 m。不生成上下遍历站，不保留游标，不做自动整段升降搜索。缺码等待原观测期限后失败；有目标但深度暂缺时保持等待同源点。ARM 保持原运输姿态，未决 LIFT 不重放。固定高度移动与之后的对齐共用原总预算，暂停不重置。
- CV 复用原 observations JSON 与 `DICT_4X4_50`，只消费当前 ID 的唯一完整角点观测，沿原图像 frame、尺寸、源龄与屏障检查；同帧重复 ID 视为本帧无唯一观测。Manager 构造原 `Detection2DArray`，header 为源 RGB，`detection.id` 为 `LandingPlatform/center`（自定义点名时使用该名/center），`class_id=qr_delivery`；原 `qr_depth` 话题名不变。深度保持 ArUco 已有的 5×5 算法、同源配对与空点规则；点须来自当前静止观测阶段，匹配 frame、id、class，源时间晚于运动后屏障及本阶段已接受点，并满足原源龄。空请求用于撤销。
- 静止等待期间可按有效新 CV 帧更新最新请求，复用已有一个待请求槽，不另建请求队列。返回点保留其原 RGB 源时间戳；不要求它恰好等于 Manager 最新 CV 请求的源时间戳，否则后到的 CV 帧会先到达并使仍有效的前一深度被丢弃。深度返回空点时仍保持在固定观察位置等待后续有效观测；深度未配对或量程无效不重新发送找码升降，也不重置观测期限。
- 开始一次运动前撤销请求并作废旧点，动作期间不采纳点；真实动作完成并取得空闲或停稳状态后设置新屏障，只消费之后采集的图像。
- `on_cv`/`on_qr_point` 先路由当前 delivery 阶段，再判断 `fetch.no_qr`、货架 ID 及盘点状态，避免无码取药把卸货码直接过滤。深度通道只复制类别，不新增药盒或平台识别模型；CV 节点不加载 delivery 配置，也不输出运动指令。

### 5.2 一次观测生成一次运动

在本次视觉会话中沿现有 TF 链取得 `T_AC` 并缓存刚性外参，不加载第二套相机安装参数。`T_AC` 表示 camera optical 到 `arm_base`；现有取药字段 `camera_from_arm` 若用于复用，必须取其逆变换，不能把名称相似当作同一方向。`R_BC` 沿已有 optical 到机器人轴的旋转。`p_C` 为本次同源光学点，`q = R_BC · p_C`，`p_A = T_AC · p_C`；`o_s` 与 `p_A` 均以 `arm_base` 表达。升降变化已体现在新的相机观测中，`p_A` 不得再加 `geometry.lift_zero_height_m` 或 `current_z`。该算法使用现有 `arm_base` 三轴与机器人三轴同向的安装约定，不引入支持任意倾斜机械臂的新标定模型。

1. 与盘点相同，把保存的 `LandingPlatform` 最终 yaw 通过首次 `odom ← map` 变换转换为目标朝向并冻结；不锁存实际到达偏角，也不从单个标记中心点推算平台法向。偏差超过原 `search.yaw_tolerance_rad` 时复用 `start_local(0, 0, turn, Qr)` 原地转动；完成并停稳后重新获取深度，不使用转动前的点继续平移或冻结落点。
2. `e_z = p_A.z + o_hand.z − preferred_release_z_m`。若超出容限，请求 `h_goal = h_actual + e_z`；目标不在现有合法行程内时报告不可达，不夹限成另一个位置。一次 LIFT 结束并有新鲜空闲反馈后废弃旧点，再次观察；不能用本次假定行程直接发送外放。
3. 升降满足后，`e_x = q.x − camera_distance_m`，`e_y = q.y`；在已有局部位移能力内计算一次 XY 移动，按当前 odom yaw 旋转为 odom 位移，保持朝向。运动结束后设置屏障、停稳复看。不拿光心平移修正相机对准误差，不在每帧发布新目标。
4. 三轴观测误差和原朝向容差均满足后，`P_s = p_A + o_s`。三个位置来自同一最终观测，逐盒按[工作空间](grasp.md)预解。每盒放完后先恢复工作空间纠偏前的底盘与升降位置，调整和恢复均按实际位移同步换算所有未放点，不再识码。执行前坐标拒绝仍允许单次纠偏。使用已有源龄和总期限，不要求额外的连续 N 帧确认。冻结前检查该源点新鲜；冻结后 `P_s` 是本次静止平台的固定目标，不在第二、三盒再次套用逐帧源龄检查；动作与硬件状态仍沿原要求检查。

最终目标由固件完整链预检与真实 IK 决定；不新增 Manager 整链规划器，也不假设 XYZ 有限就必然可达。外放 Roll/Pitch 使用现有固件值（0、pi/2），不向现有 16 字节载荷加入角度。底盘 yaw 由地图标点的最终朝向及既有局部控制纠正或保持；单码深度只提供中心位置，本版不测量平台法向。现场已使用 0.40 m 初次观察高度完成单盒交付，朝向纠偏分支的独立覆盖见[控制与抓取分析](../design/reviews/控制与抓取分析.md)。

### 5.3 原执行器的阶段路由

不能只在 `phase_name` 或主 switch 中增加几个枚举就视为接入。`begin_navigation`、`navigation_done`、`advance`/`advance_business`、局部移动结束、`settle`、硬件结果与空闲回调、许可回调以及最终收尾，均需按当前业务与 `DeliveryRun` 路由。正常 Fetch 保留原 handle，独立 delivery 没有上层 Action handle；二者共享同一交付函数，独立模式不能落入 `finish_fetch` 的 handle 解引用或等待 Fetch 取消状态。

- 导航腿保持原 Goal 身份、运动源关闭和导航 PAUSE 的真实交接，完成后才进入交付下一阶段；只在正常开始新导航腿时通过原 `begin_navigation` 重置该腿状态，不重建 Active 或清除货物事实。
- 局部对齐与退出必须使用通用定距 Pose/Qr 位移路径，不落入货架搜索、右端边界裁剪或原扫描预算分支。取药使用的 `initialize_search_frame` 依赖货架目标，不能直接拿来初始化卸货坐标。
- 发送 0x10/0x11/0x12 时按原 ARM 运动设置 `motion_inhibited`；成功 RESULT 后仍等待原新鲜空闲交接才解除并推进下一动作，失败不靠 `released` 或超时清除。若有调试暂停，只在边界等待且保持业务占用，不运行原 Fetch 的暂停重获与 YOLO 启动分支；继续后沿原交付阶段推进。取消后再开启新的独立 delivery 必须重新导航与观测，不复用上个任务的冻结点。

## 6. 命令、结算、取消与结果

- 本单来源表只在进入平台交付时从原 `holding_`、`left_holding_`、`right_holding_` 的已知已装载事实过滤，顺序为 hand/right/left。外放前不重查库存或重新盘点，不改变计划数量。每条 ArmGoal 携带对应 `P_s` 和发送时的实际 `expected_lift_z_m`；每次只发一条，沿原 pending、operation 与 Goal 身份匹配真实终态，不能并发 LIFT 与底盘动作。
- 成功条件沿原 Action：匹配本请求的 `SUCCEEDED` 且 MCU `result=3`、`reason/fault=0`。收到该整链终态即调用 `complete_delivery_item`，清除来源与手部状态并令 `delivered_quantity++` 一次；此时保留当前来源下标，进入原 ArmStatus 等待，空闲交接后才推进下标、发送下一条。复用 operation 身份与原硬件结果状态，不增加幂等数据库。
- 若整链成功后空闲反馈丢失或收尾失败，已经交付的数量和空载事实仍保留；不能把“交付成功”延迟到空闲反馈后才记账。执行进度帧缺失不阻止正常成功；没有成功 RESULT 时，不以 `released`、夹爪角度、`busy=false` 或最后步骤号结算。固件 8/17 步不能成为上位机等待固定步数的成功门槛。
- 原 `send_arm` 结果及 `hardware_done` 分派按命令语义明确区分：0x0B～0x0F 仍用于取药/存放结算；0x10～0x12 只进入上述交付结算；普通 `MOVE_POSE` ready 只交接姿态。不得把原 `TOP_PICK_HOLD` 至 `PLACE_RIGHT` 的判断上界扩大到 18 后继续调用 `complete_fetch_item`，否则会误增 `fetched`、改变平台布局并再次扣库存。失败的外放也不得进入原 GRIP 空夹恢复与重抓逻辑。
- 失败仍通过原 ARM 结果、执行进度帧与实际未知语义更新持物和姿态禁止；只处理本次来源，已交付数量和未执行平台不清除。已知零动作拒绝保留已有载物；执行途中失败或断连不能假装来源已空或药已落稳。执行中失败不重放、不换落点、不重新抓取。
- 取消等待已发送的不可取消 ARM/LIFT 真实终态；若成功则先结算，再不发下一条；局部或导航取消沿原路径。独立 delivery 没有 Fetch handle，原 cancel 操作直接标记同一 Active 并推进收尾，不向 Fetch 的 cancel 客户端发送空目标。不新增 ROS 低层取消或重启恢复。
- 超时后迟到的同请求回执仍按原 operation 身份处理：真实成功形成交付事实，已经记录的超时或错误保留，不因此重发动作或将整单改为成功；若原错误与人工取消同时存在，沿现有错误优先的终态口径。已成功结算后发生的空闲或资源收尾失败不再将该来源标记为 unknown，只有尚未形成成功终态的动作才按未知语义处理。
- `inspect`/`last_result` 沿原 `transport` 增加 `delivered_quantity` 与 `delivery_status`：`disabled`、`skipped`（正常无货）、`pending`、`running`、`complete`、`failed`、`canceled`。状态由启用、本次阶段/进度/终态派生，不另建常驻状态发布者；尚未进入平台交付时取药失败或取消沿已有 `failed`/`canceled` 表达，不能据 `pending` 暗示失败后仍会自动卸货；外放全部完成后即保留 `complete`，即使后续 ready、退出或返航失败。`message` 区分失败阶段，只有 ready、退出和返航都完成才报告整单成功。独立 delivery 复用同一结果展示，不伪造 FetchDrug 完成回执。
- 库存仍只在取送取离时扣一次；平台交付不加回、不再次扣，也不增加卸货文件。成功卸空、恢复 ready 并返航后，可直接接受下一单；不发送额外 GRIPPER 或 `confirm_empty` 去重复清锁存，因为成功外放整链已经张爪。

## 7. 启动、资源与验证状态

### 7.1 启动与资源

- CV 包含条件统一为“取药需要实体码 OR `survey.enabled` OR `delivery.enabled`”，只启动原有一份。`delivery.enabled` 独立于 `fetch.no_qr` 与 `survey.enabled`。depth 与 TF 与现有组合共用，不新建独立交付 launch、准备助手或 web 配置服务。准备阶段不提前扫描平台，也不要求库存已经盘点；准入时只在原检查中增加本单已启用交付所需的配置、地图点与标记依赖。
- 资源沿[系统设计](../design/system.md)中的生命周期安排：去平台与返航运行导航；查码与对齐只运行 CV 与 marker 深度；外放阶段 CV、YOLO、深度融合与深度对齐均停止，基础相机取流及硬件状态保留。业务许可覆盖整个取送过程，KWS、ASR、LLM 不在两段中间恢复。三点坐标只在对齐结束时计算一次，无逐帧文件解析、日志序列化或持续 IK。

### 7.2 验证状态与边界

正常流程已完成实机验证；未逐项执行的分支不视为通过。受影响链路的验证范围如下：

1. 配置禁用兼容、启用必需字段、ID 0 及冲突的局部影响；货架无码且盘点关闭时仍包含 CV。
2. 真实源点三轴换算、升降正负号、移动后必须新源帧、不同初始高度有限查码、缺码或失深度有期限；不重复叠加升降或抓取偏置。
3. 0x10/11/12 精确 16 字节、同请求执行进度帧/RESULT、一个 pending、不重发；接口更新消费者一致。
4. 手中 1 盒、左加手 2 盒、左加右加手 3 盒；不足时仅左或左右平台时跳空且落点不重新编号；卸货期间零底盘与升降运动。
5. 一条成功后取消或空闲反馈丢失、超时后迟到成功、已释放但无成功 RESULT、外放完成但返航失败：`fetched`/`delivered`/`transport` 各保真实，不重复扣库存；外放结果不进入取药结算；独立调试与正式调用共用同一执行路径。
6. 实物核对手持正抓→顶放姿态、平台重新顶抓、三个落点及接近/退出路径，再执行完整取药→交付→返航→下一单。记录性能只沿原有临时探针与性能采集路径，不建设监控服务。

相关协议、配置、几何、结算、预算及 launch 回归用例已补充；自动化用例的执行状态与实机验证分开记录，不把实机成功等同于这些自动用例已经运行。现场已确定码 ID、三组释放 TCP 偏移及查码步长与工作 Z，参数、证据与未扩展的验收范围见[控制与抓取分析](../design/reviews/控制与抓取分析.md)。新场地仍需按安装模板填写实测值，不能把本次坐标当作通用标定。

顶放组合命令执行前的坐标拒绝按[单次纠偏](grasp.md)处理，保持当前载位与未放目标的物理落点；已经执行的动作不补发。
