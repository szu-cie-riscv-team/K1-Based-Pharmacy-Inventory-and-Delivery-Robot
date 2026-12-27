# 网页人工恢复规范

## 概述

网页提供三类人工恢复操作：恢复下位机（`recover_lower`）、恢复上位机（`recover_upper`）和原点复位（`recover_origin`）。恢复操作用于在调试或异常场景下，由操作者主动停止当前任务、收回机械臂或恢复推理调度。恢复不是普通业务取消的同义词：它需要真实的 ARM STOP、导航取消、硬件空闲和推理退出回执作为完成依据。

## 1. 功能与范围

| 操作 | 适用场景与行为 |
| --- | --- |
| 恢复下位机 `recover_lower` | 停止旧动作后向机械臂发送一次 HOME，由下位机判断能否执行并等待真实终态；成功后清空手持载物记录，保留左右平台记录。不新增升降 HOME。 |
| 恢复上位机 `recover_upper` | 停止并结束当前旧任务，保留机械臂、左右平台和药名记录；恢复任务与推理调度，机械臂按实际姿态和持物状态重新准入。 |
| 原点复位 `recover_origin` | 仅用于底盘已由现场人员摆回当前地图的建图起点并对准保存朝向的场景。提交一个网页操作，先执行 `recover_lower`，成功后再清零里程计并按当前地图起点重新定位。 |

恢复按钮不重启 STM32、ROS 进程组或模型，不清零 odom（`recover_origin` 除外），不回滚已写库存，不自动卸载左右平台，也不清除已准备的地图和定位上下文。真实硬件故障、设备离线、回执未决或超时都可能使恢复失败，不能仅通过清除布尔标志宣称成功。

入口位于网页“建图与导航”的底盘遥控区和 Debug 页。恢复操作互斥；未结束的建图或配置保存等写操作需要先完成，不能覆盖正在写文件的操作。恢复可接管当前的普通导航、取药、盘点和取消阶段；Manager 收到恢复请求后会停止其活动任务，具体网页准入以当前操作阶段为准。

## 2. 实现结构

| 位置 | 职责 |
| --- | --- |
| `apps/k1muse_web/src/main.ts`：`recover()`、`perform()` | 提交恢复操作，使用原操作槽查询结果；按操作类型设置等待上限 |
| `ros2_ws/src/k1muse_web/src/web_operator.cpp`：`request()`、`tick()`、`navigation_control` | 关闭速度门、替代旧业务操作、转发 Manager；`recover_lower`/`recover_upper` 转发为 Manager 短请求，`.5 s` 轮询 `inspect.operator_recovery`；`recover_origin` 成功后暂挂导航、清零里程计并重定位 |
| `ros2_ws/src/k1muse_manager/src/task_manager_control.cpp`、`task_manager_recovery.cpp` | `start_operator_recovery()`、`advance_operator_recovery()`、`finish_operator_recovery()`：唯一恢复编排，复用 `Active`、Nav2 取消、ARM Action、资源 RPC 和真实反馈 |
| `ros2_ws/src/k1muse_communication/src/stm32_communication_node.cpp` | 串口唯一所有者；新增 `/k1muse/arm/stop` 服务，发送 ARM STOP 并按 SEQ/RESULT 匹配回复；恢复期间拒绝新的 ARM Goal |
| `ros2_ws/src/k1muse_manager/src/inference_control.cpp` | `recover()`、`recover_intent()`、`abandon_recovery()`：暂停采音、关闭 CV/YOLO、等待实际 ASR 结束、取消旧推理 generation 并恢复意图运行状态 |
| `ros2_ws/src/k1muse_manager/src/voice_command_node.cpp`：`recover_runtime` | 取消旧推理 generation、保留模型，等待 worker 真实退出后清除错误和完成槽；旧业务 epoch 和完成 request_id 回调不能污染新任务 |

## 3. 关键行为与接口

### 3.1 停止证明与 ARM STOP

新增标准 `std_srvs/Trigger` 服务 `/k1muse/arm/stop`，不新增消息类型、固件协议或业务 Action。服务发送原 ARM STOP 命令，保持原请求 header 和 SEQ；串口写入成功不立即返回成功。只有收到匹配的 HOST 来源、STOP 命令、SEQ，并且结果为 COMPLETED、无 reason、无 fault 的 RESULT，服务才返回 `success=true`。

原 ARM 动作 RESULT 先到时仍按原关联收尾；若原终态帧丢失，匹配成功的 STOP 结果也可以据实终止旧 ARM Action，解除驱动 pending。其他 SEQ、迟到旧结果或串口失败不能解除新命令；串口失败直接返回失败，不重放。普通 ARM/LIFT Action 取消仍被拒绝，只有显式人工恢复使用 STOP 服务。STOP 在故障状态也能释放控制权，但不替代后续 HOME 对 ARM 故障的清除。

### 3.2 执行顺序

恢复请求设置 `recovery_pending` 后，由 Manager 原执行器和独立恢复定时器推进；网页同时关闭速度门并解除遥控。主要顺序如下：

1. 停止 Manager 局部定时控制，撤销待处理的 QR 深度请求，退休唤醒夹爪回调 epoch；原活动任务保持所有权但标记取消。网页关闭速度门并发送零速度。
2. 发送 `/k1muse/arm/stop` 并等待真实成功回执；如果已有发送的 Nav2 Goal，等待其真实取消终态，已受理但尚未交付的 Goal 等待对应接受回调。原未决服务和升降动作继续等待真实交接，不假定已停止。等待发送之后的新鲜 ARM/LIFT 空闲及底盘停稳反馈。
3. 终结原上层 Action，保留已结算的取送数量和既有诊断；递增旧 operation，退休活动任务，使旧回调不再推进动作。`recover_lower` 发送一次 HOME 并等待真实成功和新空闲反馈；`recover_upper` 保持当前机械臂姿态。
4. 将深度模式置为 `off`；网页释放旧业务占用和运动门；已准备的导航上下文进入 `parked`。等待实际 CV/YOLO 停止、采音暂停及 ASR 结束；意图 worker 取消旧 generation 后真实退出，但不卸载模型。清理旧推理占用和错误，最后恢复 `idle` 或 `wake_wait`。
5. `recover_upper` 保留全部载物记录；`recover_lower` 清除手持记录（`holding` 和手中 `cargo_drugs`），保留左右平台记录。按实际姿态和持物状态决定后续准入并清除断点。只有全部阶段成功才返回 `succeeded`，否则报告具体阶段和错误，保留未决动作的所有权，不重发。

### 3.3 姿态准入与失败语义

扩展固件使用 ARM 回报的 Carry 位姿和持物状态决定任务准备和运输；旧固件沿用配置中的 `ready` 和 `transport` 位姿。HOME 和其他非 Carry 位姿统一报告为 `POSTURE_OTHER`。恢复前已允许运动、恢复后 ARM 空闲空爪且硬件正常时，可以保留原待机准入；恢复前已有的运动禁止仍须通过 Carry 或下位机回零解除。新任务在 `Prepare` 申请 Carry，确认后才发送导航 Goal。

`recover_lower` 的 HOME 成功要求真实终态、更新后的空闲反馈和 LIFT 已寻零；`recover_upper` 不发送 HOME，保留实际姿态、夹爪和左右平台信息。恢复期间 Manager 使用 100 ms 检查；完成或失败后取消该定时器。每条 ARM 和原停止交接复用 `limits.step_timeout_sec`，导航组切换沿用其 15 s 期限，意图 worker 等待 60 s。网页只保留原操作槽，不增加任务队列、恢复记录库或常驻轮询。

### 3.4 原点复位

`recover_origin` 仅允许在 NAVIGATION 模式、已设置初始位姿、当前地图点位包含 `建图起点`、底盘已停稳且 `/k1muse/chassis/reset_odometry` 服务可用时发起。网页记录当前导航准备状态后，向 Manager 提交 `recover_lower` 语义的恢复请求；Manager 成功返回后，网页暂挂导航、调用里程计清零服务，等待发送之后的新零 odom（位置范数小于 5 mm、yaw 绝对值小于 0.01 rad），再按当前地图 `建图起点` 执行原重定位流程。Nav2 确认新的初始位姿后返回成功；任一步失败都结束本次操作并显示错误。

`recover_origin` 仍由现场人员移动底盘至建图起点并朝向保存方向；恢复操作本身不驱动机器人返回原点。成功时只恢复机械臂和定位，左右托盘记录按 `recover_lower` 规则保留。

### 3.5 状态查询

Manager 将恢复进度保存在 `operator_recovery` 结果中，主要字段包括 `status`（`running`、`succeeded` 或 `failed`）、`request_id`、`operation`（`recover_lower` 或 `recover_upper`）、`step`、`error` 以及 ARM 终态摘要。网页通过 `inspect` 读取该对象，并沿用原 `get_operation` 查询当前操作；恢复成功或失败只以服务端真实状态为准，不因前端超时、页面隐藏或连接断开推断实际结果。

## 4. 配置与参数

恢复不新增独立配置文件，使用现有 Manager 和网页参数：

| 参数/接口 | 当前规则 |
| --- | --- |
| `limits.step_timeout_sec` | 每次 ARM 动作或原停止交接的阶段期限，模板为 60 s |
| `limits.status_max_age_sec` | 判断 ARM/LIFT/底盘状态新鲜度的年龄上限，模板为 0.5 s |
| 导航组切换 | 使用导航模块既有的 15 s 异常等待上界 |
| 意图恢复等待 | Manager 等待 voice worker 真实退出，最长 60 s |
| 网页操作槽 | 通用恢复操作等待上限 360 s；`recover_origin` 前端等待上限 540 s；仍以同一操作 ID 查询 |
| 恢复轮询 | 仅恢复期间使用 100 ms Manager 定时器和约 0.5 s 网页查询，不设常驻监控 |

前端从当前操作会话获取结果，不新增恢复专用连接或持久化状态。`recover_origin` 依赖 `/k1muse/chassis/reset_odometry` 和地图点位 `建图起点`；地图、导航和通信接口分别见[导航规范](navigation.md)、[仓库规范](warehouse.md)和[通信规范](communication.md)。

## 5. 验证状态与已知边界

- 当前源码已接入 `/k1muse/arm/stop`、三类恢复操作、Manager 阶段编排、推理 runtime 恢复和网页入口；恢复结果需要串口、ARM、导航和推理实际回执共同成立，不能被前端状态或超时替代。
- 已知边界：`recover_lower` 的 HOME 依赖固件支持及当前姿态/负载条件，HOME 失败时保留原所有权并报告错误，不自动重试；`recover_upper` 不改变机械臂姿态，也不推断夹爪或托盘中未知载物已清空。
- 已知边界：恢复不自动回滚库存，不解除未决的硬件动作，不重发失败命令，也不清理左右平台记录。恢复前存在的硬件故障或通信中断仍可能使恢复失败。
- 现场验证需分别核对：空载 HOME、持物状态保留、导航/取药/盘点中断后的旧 Action 收尾、ARM STOP 回执匹配、原点复位后的新零 odom 与初始定位，以及恢复失败时不丢失未决状态。不同固件版本的姿态报告和 HOME 行程能力应按实际设备确认。
