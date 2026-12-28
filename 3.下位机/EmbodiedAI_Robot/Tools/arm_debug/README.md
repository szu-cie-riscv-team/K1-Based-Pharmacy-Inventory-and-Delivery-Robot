# SO101 机械臂与升降调试台

本目录是 STM32 机械臂/升降的 PC 调试、标定与协议帧工具，直接读取 `Application/` 下的协议与限位头文件。

- 完整使用说明、命令表、标定流程、路线对照与异常排查：见仓库文档 [PC 调试台使用说明](../../../../0.开发文档/下位机/spec/arm_debug_workbench.md)。
- 动作与点位配置：`profiles.json`；修改后使用 `python -B export_demo_profile.py --check` 校验活动固件表（`Application/Module/mdl_arm_carry_config.h`）。`--check` 只读校验；`--carry` 重写活动表，校验失败时保留现场标定，不覆盖活动表。
- 离线测试：在本目录运行 `python -B -m unittest discover -s tests`。
- 机械臂/升降上电与复位安全约束、协议字段与验证状态：见 [通信协议](../../../../0.开发文档/下位机/spec/protocol.md) 与 [SO101 公共 Carry 联调说明](../../../../0.开发文档/下位机/spec/arm_carry.md)。

实机使用前必须确认空夹、回程和升降路径净空、独立急停可用；串口重连不触发回零，PC 的取消、超时或退出也不自动发送 STOP。
