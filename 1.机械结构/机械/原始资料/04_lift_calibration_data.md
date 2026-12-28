# 升降机构标定数据

本文档记录升降机构的坐标定义、传感器边沿含义、已测量标定值，以及建议写入
`Application/Module/mdl_lift_config.h` 的配置值。

## 坐标定义

- 本文所有 `z` 均表示：从底部参考平面到升降装置最下方的距离。
- `z = 0 m` 表示升降装置最下方与底部参考平面重合，或软件定义的等效零点。
- `z` 正方向为升降向上。
- 传感器电平定义：
  - 未遮挡：`1`
  - 遮挡：`0`
- 边沿定义：
  - `falling_edge`：`1 -> 0`，进入遮挡区。
  - `rising_edge`：`0 -> 1`，离开遮挡区。

## 软件限位与物理限位

`LIFT_Z_MAX_M` 是正常运动命令的软件上限，不是机械硬限位，也不是 top 传感器触发点。

当前实测：

| 项目 | z / m | 说明 |
|---|---:|---|
| 正常软件上限 | `0.500` | 当前 `LIFT_Z_MAX_M`，用于限制普通 `MOVE_Z` 目标 |
| top 上行触发点 | `0.493` | 向上运动进入 top 传感器遮挡区的位置 |
| 机械顶部余量 | 约 `0.010` | top 触发后到机械顶端仍有约 1 cm 余量 |

工程建议：

- `LIFT_Z_MAX_M` 作为正常工作区软件上限，由软件目标范围约束。
- top 传感器在正常 `MOVE_Z` 中只作为位置参考点；在 HOME 搜索中可以产生一次性换向事件，但不承担硬件冲顶保护职责。
- 如果未来需要扩大正常工作区，应先确认机械余量、制动距离和负载条件，再调整 `LIFT_Z_MAX_M`。

## 基础机械参数

| 数据项 | 当前配置 | 当前值 | 说明 |
|---|---|---:|---|
| 未归零默认值 | `LIFT_Z_UNHOMED_DEFAULT_M` | `0.000f` | home 完成前使用的默认 z，不代表 HOME 完成位置 |
| 最小允许 z | `LIFT_Z_MIN_M` | `0.020f` | 正常运动软件下限 |
| 最大允许 z | `LIFT_Z_MAX_M` | `0.500f` | 正常运动软件上限 |
| 每圈理论行程 | `LIFT_TRAVEL_PER_ROUND_M` | `0.040f` | 当前按 40 mm/round 计算 |
| 行程修正系数 | `LIFT_TRAVEL_CALIBRATION_SCALE` | `1.000f` | 后续可用于修正累计比例误差 |
| 编码器每圈计数 | `LIFT_ENCODER_COUNT_PER_ROUND` | `1584U` | 当前编码器换算基准 |

## Bottom Home 传感器

bottom 传感器不再作为正常运动限位，也不直接写入编码器位置。它只在 HOME 搜索向下运行时提供换向条件；触发后状态机改为向上搜索 middle 的有效边沿。正常 `MOVE_Z` 的下边界由 `LIFT_Z_MIN_M = 0.02 m` 约束。

| 测量项 | 运动方向 | 电平边沿 | 配置项 | 实测值 / m |
|---|---|---|---|---:|
| bottom 进入遮挡区 | 向下 | falling | `LIFT_BOTTOM_DOWN_FALLING_Z_M` | `0.077` |

已有可信位置时重新 HOME，bottom 只有在向下运动、产生新的 falling edge，且编码器位置接近 `0.077 m` 时才允许换向。首次上电绝对位置不可信，bottom 只允许方向匹配的新 falling edge 或连续确认 3 个周期的启动遮挡产生一次换向；持续遮挡不会反复换向。

## Middle 参考传感器

middle 传感器有一段遮挡区，上下两个方向都会经过进入/离开遮挡区的边沿。该传感器适合作为中段位置参考，用于修正编码器累计误差。

| 测量项 | 运动方向 | 物理触发说明 | 电平边沿 | 配置项 | 最终值 / m | 建议配置 |
|---|---|---|---|---|---:|---|
| middle 进入遮挡区 | 向上 | 升降挡片上边沿触发 | falling | `LIFT_MIDDLE_UP_FALLING_Z_M` | `0.246` | `0.246f` |
| middle 离开遮挡区 | 向上 | 升降挡片下边沿释放 | rising | `LIFT_MIDDLE_UP_RISING_Z_M` | `0.341` | `0.341f` |
| middle 进入遮挡区 | 向下 | 升降挡片下边沿触发 | falling | `LIFT_MIDDLE_DOWN_FALLING_Z_M` | `0.337` | `0.337f` |
| middle 离开遮挡区 | 向下 | 升降挡片上边沿释放 | rising | `LIFT_MIDDLE_DOWN_RISING_Z_M` | `0.246` | `0.246f` |

说明：

- 向上进入遮挡区和向下离开遮挡区都在约 `0.246 m`，对应遮挡区下边界附近。
- 向上离开遮挡区和向下进入遮挡区分别为 `0.341 m` 与 `0.337 m`，两者相差约 `4 mm`，可视为传感器迟滞、机械间隙、制动和人工读数误差的综合结果。
- 当前在线校准窗口为 `LIFT_SENSOR_REF_MAX_ERROR_M = 0.030f`。窗口外的边沿直接丢弃，不修改编码器、不停车、不进入故障；只有后续重新产生且落入窗口的有效边沿才执行校准。
- 首次上电 HOME 不使用不可信的绝对编码器位置，而是校验完整遮挡区：向上期望宽度约 `0.095 m`，向下期望宽度约 `0.091 m`，允许误差由 `LIFT_HOME_SENSOR_ZONE_WIDTH_TOLERANCE_M = 0.015f` 配置。
- 已有可信位置时重新 HOME，middle 边沿同样必须落入 `LIFT_SENSOR_REF_MAX_ERROR_M` 窗口；远端误触发会被忽略并继续搜索。

## Top 参考传感器

top 传感器用于正常运动位置校准，并在 HOME 搜索向上运行时提供换向条件。当前实际结构中，可靠使用的是上行进入遮挡区的触发点和下行离开遮挡区的释放点；正常 `MOVE_Z` 的范围仍由 `LIFT_Z_MIN_M` / `LIFT_Z_MAX_M` 约束。

| 测量项 | 运动方向 | 物理触发说明 | 电平边沿 | 配置项 | 最终值 / m | 建议配置 |
|---|---|---|---|---|---:|---|
| top 进入遮挡区 | 向上 | 升降挡片上边沿触发 | falling | `LIFT_TOP_UP_FALLING_Z_M` | `0.493` | `0.493f` |
| top 离开遮挡区 | 向下 | 升降挡片上边沿释放 | rising | `LIFT_TOP_DOWN_RISING_Z_M` | `0.490` | `0.490f` |

HOME 中 top 采用与 bottom 相同的一次性边沿锁存策略；已有可信位置时，还必须接近 `LIFT_TOP_UP_FALLING_Z_M` 才允许向下换向。

## 建议回填配置

```c
#define LIFT_Z_MIN_M (0.02f)
#define LIFT_Z_MAX_M (0.50f)

#define LIFT_BOTTOM_DOWN_FALLING_Z_M (0.077f)
#define LIFT_MIDDLE_UP_RISING_Z_M (0.341f)
#define LIFT_MIDDLE_UP_FALLING_Z_M (0.246f)
#define LIFT_MIDDLE_DOWN_RISING_Z_M (0.246f)
#define LIFT_MIDDLE_DOWN_FALLING_Z_M (0.337f)

#define LIFT_TOP_UP_FALLING_Z_M (0.493f)
#define LIFT_TOP_DOWN_RISING_Z_M (0.490f)
```

说明：

- `LIFT_Z_MIN_M = 0.02f` 作为正常软件下限，避免移动到机械底部附近触发堵转。
- `LIFT_Z_MAX_M = 0.50f` 保留为正常软件上限。
- `LIFT_TOP_UP_FALLING_Z_M = 0.493f` 记录 top 上行位置校准点。
- top 参考点和软件上限相互独立，调整 `LIFT_Z_MAX_M` 不应改变 top 传感器标定值。

## 测试检查项

回填配置并烧录后，建议按以下顺序检查：

1. 上电 HOME，确认 middle 完整进入、离开遮挡区后才完成，`is_homed = 1`。
2. 小范围 `MOVE_Z`，确认 `current_z` 与尺子读数趋势一致。
3. 在远离 middle/top 标定点的位置人工触发传感器，确认编码器不跳变、运动不停、状态不进入故障。
4. 低速穿过 middle/top 的标定位置，确认进入允许窗口后编码器校准生效，运动继续执行。
5. 已有可信位置时重新 HOME，在远离 bottom/top 标定点的位置人工触发，确认不发生换向；释放后在标定位置重新触发，确认换向生效。
6. 首次上电 HOME 中持续触发 bottom/top，确认同一遮挡不会造成反复换向，也不能直接完成回零。
7. 在远离 middle 的位置人工触发后执行 HOME，确认伪边沿不会完成回零；只有绝对位置窗口或完整遮挡区宽度校验通过后才完成。
8. 多次往返后观察 `current_z` 是否有明显累计漂移，必要时再调整 `LIFT_TRAVEL_CALIBRATION_SCALE`。

