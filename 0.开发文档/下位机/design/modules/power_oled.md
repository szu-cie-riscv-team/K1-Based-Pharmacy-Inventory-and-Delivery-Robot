# 电源与 OLED 模块

## 概述

电源模块监测 3S 锂电池电压并给出仅用于遥测/显示的 `NORMAL/LOW/CRITICAL/FAULT` 状态；OLED 模块在本地显示底盘、升降、机械臂与电源摘要，按键可翻页。两者均为只读观测功能，不直接限制或停止执行器。

## 1. 电源采样与状态

| 项目 | 值 / 行为 | 源码 |
| --- | --- | --- |
| 输入引脚 | PB1 / ADC3_IN1 单端，采样时间 247.5 周期，参考 2.5 V、满量程 4095 | `Core/Src/adc.c`、`drv_power_voltage.c` |
| 采样与换算 | 每 10 ms 读 16 次，去掉最小/最大后求平均（14 次）；`adc_mv = raw·2500/4095`；`power_mv = adc_mv·49/10`；再乘校准 `10640/9535` | `dev_power_voltage.c`、`mdl_power_config.h` |
| 滤波 | 一阶滤波，右移 4 位（每次变化约 1/16 步进）；首次采样直接作为初始值 | `dev_power_voltage.c` |
| 状态阈值 | `NORMAL ≥ 10300 mV`；`LOW 9800–10299`；`CRITICAL 9000–9799`；`FAULT < 9000` 或 ADC 无效 | `mdl_power.c` |
| 去抖 | 非 NORMAL 目标态需持续 5000 ms 才生效；恢复正常立即生效；`voltage_valid` 独立反映最近一次 ADC 是否有效 | `mdl_power.c` |
| 输出 | 每 50 ms 上报 `POWER STATUS`（0x80，8 B：tick_ms、voltage_valid、power_state、power_mv）；`g_power_state` 供 OLED 读取 | `task_power.c` |

- `POWER` 不接收控制命令；当前状态不触发低电量停机、降速或告警音，仅遥测与 OLED 显示。
- 任务周期 10 ms、状态相位 10 ms；ADC 读取失败（超时/校准失败）使 `voltage_valid=0`，状态在异常持续确认后进入 `FAULT`。
- 参数集中在 `Application/Module/mdl_power_config.h`；如更换电池串数、分压电阻或测量基准，必须同步更新比例与阈值并实测校准。

## 2. OLED 本地显示

- 器件：SSD1306 128×64，I2C1（PA15 SCL / PB7 SDA，Fast Mode Plus，地址 0x3C）；驱动在 `Application/Device/ssd1306.c`。
- 任务：`OledTask` 优先级 Low、栈 128 字、每 100 ms 刷新一次（`OLED_TASK_PERIOD_MS=100`）。
- 四页循环显示（`oled_render_page`，默认第 0 页）：

| 页 | 渲染函数 | 内容 |
| --- | --- | --- |
| 0 | `oled_render_summary`（`P1 SYS`） | 电池电压/状态、USART1/2/3 在线状态、ARM/LIFT 故障指示、ADC 有效 |
| 1 | `oled_render_motion`（`P2 MOTION`） | 底盘当前线速度、角速度与坐标系、升降当前/目标 `z`、已回零/故障 |
| 2 | `oled_render_arm`（`P3 ARM`） | 机械臂当前/目标 XYZ、夹爪当前角度、ARM 故障指示 |
| 3 | `oled_render_power`（`P4 POWER`） | 电池电压（mV）、电源状态、ADC 有效性 |

- 按键：PB0（`KEY_USER`）输入上拉，按下为低；任务层按 100 ms 周期采样并消抖（`OLED_KEY_DEBOUNCE_COUNT=1`），短按切到下一页，循环。
- UART 在线指示：以最近有效帧时间（`g_command_uart_state`）1000 ms 超时判断各串口是否有有效通信。
- OLED 只读取任务快照（临界区复制），不修改任何控制状态；I2C 异常时的重试/超时行为由 `ssd1306` 驱动决定，失败不影响控制任务。

## 3. 边界与验证状态

- 电压换算/门限来自头文件常量与 `dev_power_voltage.c`，未在本次交付重新用万用表校准；3S 电池阈值与实测分压的偏差需现场核对。
- OLED 页面布局、按键与 I2C 通信历史可用，但页面具体键位布局随屏幕与版本可能变化；以 `task_oled.c` 源码为准。
- 离线测试不覆盖 OLED/ADC（`Tools/arm_debug` 仅覆盖协议与动作层）；本次交付未烧录实测。
