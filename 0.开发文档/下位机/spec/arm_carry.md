# SO101 公共 Carry 联调说明

## 启动和异常恢复

STM32 每次复位都按载荷未知处理。BOR 标志无法区分上电与运行中欠压。保留原有失能、读取六路反馈、写入当前位置、验证并重新使能流程。掉电或重启期间夹持力可能下降，操作前先托稳物品。

反馈正常后，ARM 空闲且诊断码为 11 表示等待显式 HOME。此时底盘移动、升降运动及普通机械臂命令被拦截。确认空爪和机械臂、升降全程净空后才能执行 HOME。ARM 实际回零成功后才放行原有 LIFT 启动寻零。LIFT STOP 会取消待执行的启动寻零。ARM STOP、清故障和重连都不会代替 HOME，需显式执行 HOME。

K1 的 `robot.launch.py` 中两种带人工摆位确认的启动模式在诊断码为 11 时只申请一次 HOME。普通串口重连不会申请。Web 下位机恢复和原点恢复要求确认空爪，上位机恢复不重置货位。复位、失联或动作结果不完整时，必须核对夹爪、左右托盘和外部目标，不重放动作。

## 协议与调试

| ARM 命令 | 字节 | 约定 |
| --- | --- | --- |
| 0x19 CARRY | 4 | float32 实测升降行程，单位 m。保持夹爪，从 HOME 或已验证 Carry 进入公共位 |
| 0x80 STATUS | 50 | 旧 48 字节后追加 posture 和 holding。姿态 0 未知、1 Carry、2 其他。持物 0 未知、1 空、2 已确认 |
| 0x81 RESULT / 0x82 MOTION | 60 / 64 | 布局不变 |
| 0x83 DEMO | 17 | 旧 16 字节后追加 events。位值 1 开始夹取、2 确认夹取、4 开始释放、8 已张开。holding 的 3 仅表示已经释放 |
| 0x84 SERVO | 64 | 2 Hz，uint32 tick 后接六组小端 4B2H2B。依次为 ID、摄氏温度、0.1 V 电压、故障位、原始电流、原始负载、10 ms 反馈年龄、累计断流次数。年龄 255 表示未知或溢出，次数饱和于 255 |

组合动作按来源、命令、序号、启动时间基线和同一终态 tick 配对。成功后还要等更新的空闲 STATUS 确认 Carry 和夹持结果。张爪完成只表示释放指令已执行，落稳状态需现场确认。新帧支持旧前缀，新客户端能读旧帧，升级时先更新客户端。

PC 调试台使用 status、servo 查询，确认后用 home 回零。fw carry 和 fw front-pick 等命令执行板内动作。旧板使用 fw-legacy。活动动作表为 mdl_arm_carry_config.h，冻结表 mdl_arm_demo_config.h 保留。使用 export_demo_profile.py --check 核对活动表。

K1 正抓和补药正放分别使用 grasp.front.preferred_tcp_xyz 与 release_tcp_xyz。示例模板保持禁用。实机须复核相机外参、表面到 TCP 的偏移、横移空间、升降和放置距离。工作窗口为 X 425–435 mm、Y ±15 mm、Z 35–45 mm。ROS 话题为 /k1muse/arm/servo_status。接口包与依赖节点需要一起重新构建。

## 相关文档

- 协议字节、字段与历史扩展：[通信协议](protocol.md)
- 升降行程定义与标定：[升降标定参考](lift_calibration.md)
- PC 调试台操作与标定流程：[PC 调试台使用说明](arm_debug_workbench.md)
- 抓放点位与验证状态：[外部放置三组](external_place_demo.md)
