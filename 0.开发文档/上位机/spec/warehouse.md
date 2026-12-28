# 仓库布局、坐标与加载规范

## 概述

仓库文件以 JSON 描述货架、层、药品名、ArUco 标记、取药参数和锚定参考，采用 `schema_version=2`。网页负责可视化编辑、校验与原子同步；Manager 在启动时一次性加载并校验仓库，生成目标表、观察位、升降初值和业务准入信息；盘点在同一加载过程中额外生成扫描层表。仓库修订号随同步递增，运行中的 Manager 不热加载新几何，修改后需重新启动才能生效。

## 1. 功能与范围

- 定义货架尺寸与布局位姿、层的层高/药品/左右 ArUco 标记/旧取药字段、锚定参考点及相机标定输入。
- 提供 `warehouse_get`、`warehouse_sync` 文件接口和网页 3D 编辑；提供 `warehouse_status` 与 Manager `inspect` 的运行摘要。
- 根据锚点、观察距离和相机光心在 `base_link` 中的 XY，计算左右观察位和升降初值；按规范药名建立目标索引，并按取药或盘点规则判断每层可执行性。
- 补货复用本次加载的货架、层高、药名、左右码和观察位，与补货 YAML 的放置配置合成可用架层；不新增独立的仓库模型。
- 不维护库存数量、任务进度或地图像素数据；库存见[数量规范](inventory.md)，地图文件和点位见[导航规范](navigation.md)，药品别名/OCR 关键词见[药品目录规范](drug_catalog.md)。

## 2. 实现结构

| 位置 | 职责 |
| --- | --- |
| `apps/k1muse_web/src/warehouse_model.ts` | 前端 `parse`/`validateWarehouseDocument`、`buildWarehouseTargets`、`warehouseLayoutToMap`、`warehouseObservationPose` 与 C++ 同式，仅用于预览和编辑 |
| `ros2_ws/src/k1muse_web/scripts/warehouse_store.py` | `parse_warehouse_document`、`validate_warehouse_document`、`warehouse_get`、`warehouse_sync`、v1 编辑草稿转换与原子保存 |
| `ros2_ws/src/k1muse_web/scripts/map_store.py`、`map_helper.py` | 地图身份与点位读取；`execute` 按 `map_id` 选图并调用仓库工具 |
| `ros2_ws/src/k1muse_manager/include/k1muse_manager/warehouse_config.hpp`、`src/warehouse_config.cpp` | `parse_warehouse_document` → `build_warehouse_table` / `build_survey_layers`；纯坐标与校验函数，无 ROS/文件 I/O |
| `ros2_ws/src/k1muse_manager/src/task_manager_node.cpp` | `load_warehouse()` 启动时读取一次，生成目标表、补货可用层和锚点摘要；维护 `warehouse_context_error()` |
| `src/task_manager_control.cpp`、`task_manager_fetch.cpp`、`task_manager_restock_config.cpp` | `inspect`/`preview`、取药准入、补货工位加载复用目标表 |
| `ros2_ws/src/k1muse_manager/src/inventory_store.cpp` | 与仓库同目录、同地图 ID 的独立库存文件 |

```text
仓库 JSON
  → 严格 schema 2 校验
  → 规范药名、标定几何与任务配置输入
  → 一次计算观察位、升降初值和不可执行原因
  → 按药名建立目标索引
  → 取药：按抓法模式选择首个可执行目标；盘点：生成排序扫描层表
  → 运行期间保持启动时的快照，不热加载
```

## 3. 关键行为与接口

### 3.1 schema 2 字段与约束

根对象仅允许 `schema_version`、`revision`、`map_id`、`layout`，不接受多余字段、重复键、非有限数值或非法 UTF-8。

| 对象 | 字段与约束 |
| --- | --- |
| 根 | `schema_version=2`；`revision` 为 0～9007199254740991 的精确整数；`map_id` 为完整 64 位小写十六进制字符串；`layout` 为对象 |
| `layout` | `anchor` 可为 `null`；`shelves` 为有序数组，可空 |
| `shelf` | `id` 为 1～32 位 ASCII 字母、数字、`_` 或 `-` 且唯一；`name` 为显示名；`width_m`、`depth_m` 大于 0；`pose={x_m, y_m, yaw_rad}`；`levels` 为有序数组 |
| `level` | `layer` 为 1～2147483647 的独立唯一整数 ID，删层不重编号；`height_m` 大于 0，表示层板上表面距地；`drug` 为人工规范药名，一层一种，可为空；`qr` 和 `fetch` 必填但可为 `null` |
| `qr` | 左右两侧各为 `null` 或 `{x_m, z_m}` 或 `{x_m, z_m, marker_id}`；`marker_id` 为空、缺失或 `null` 视为未配置，非空时为 0～49 的整数；Y 坐标固定为 0；`z_m>0`；两侧均存在时 `left.x_m < right.x_m`；允许立柱位置 |
| `fetch` | `null` 或 `{class_id, grasp, roi, search_min_m, search_max_m}`，各字段可为 `null`；`grasp` 仅允许 `front`、`top` 或空；无 `color` 字段 |
| `roi` / 搜索范围 | `roi` 为 `[x1, y1, x2, y2]`，值在 0～1 且左右/上下严格有序；搜索距离满足 `0 ≤ search_min_m ≤ search_max_m ≤ shelf.width_m`，单位为米，不是像素坐标 |
| `anchor` | `null` 或 `{shelf_id, layer, point_name, point_pose, camera_distance_m}`；必须引用存在且带左侧标记的参考层；`point_pose` 为保存的 `base_link` 位姿，`camera_distance_m>0` |

结构合法但字段不完整的数据可以保存，未知药名或缺失配置只会使对应层不可执行，不把 `null` 补为虚构的实测参数。前端 TypeScript、网页 Python 文件和 Manager C++ 都执行校验，三处共享同一字段语义。

### 3.2 锚定与观察位计算

设二维旋转为 `R`，参考架布局位姿为 `(p_a, α_a)`，保存的机器人点为 `(B_a, β_a)`，相机光心在 `base_link` 中的 XY 为 `c`，参考层左码横坐标为 `q_a`，实测相机到立柱距离为 `d_a`：

```text
θ_a = wrap(β_a - π/2)
γ   = wrap(θ_a - α_a)              # layout 到 map 的旋转
t   = B_a + R(β_a)·c - R(θ_a)·(q_a, -d_a) - R(γ)·p_a
θ_i = wrap(γ + α_i)
β_i = wrap(θ_i + π/2)
B_i = t + R(γ)·p_i + R(θ_i)·(q_i, -d_observe) - R(β_i)·c
```

其中各 `B_i` 为底盘停车位，不是相机位置或货架原点；QR 的 `z` 不进入平面 XY 变换。`d_a` 是锚定记录中的实测距离，`d_observe` 来自取药配置 `navigation.observation_distance_m`，两者不能混用。缺少光心 XY 或锚点的层不会生成猜测观察位；Manager 仅在光学旋转标定也存在时向建表提供相机 XY。

初始观察 LIFT 行程为层高减现场升降零位；不把层高直接当作协议行程，也不通过裁剪实际 TCP 或篡改层高补偿参考差。观察初值不等于精确抓取目标：所选层先按抓取 profile 选择合法观察初值并检查 `initial_lift_z_m`，不能先以名义值判定不可执行而跳过合法观察选择。抓取调位与观察初值分开，真实抓取点需重新观测。

### 3.3 目标表、准入与版本

- 每层目标保留 `shelf_id`/`layer`/`drug`、`fetch`、左右标记 ID、派生观察位/升降值和 `unavailable_reasons`。缺少药名或未知规范名、左右码坐标、锚点、相机/升降几何、`class_id`/ROI/搜索范围、抓法标定或升降超限都会给出具体原因，但不整体禁用其他完整层。
- `drug_index` 保留源顺序。Manager 在加载时按启动 YAML 的 `grasp.mode` 在内存中覆盖旧层 `fetch.grasp`，正式取药按该模式选择首个可执行目标；因此同一仓库文件不因层内旧 `grasp` 字段而改变当前抓法。取药有码模式还要求左右标记 ID 非缺失且无冲突。`inspect`、`preview` 和实际受理使用同一选择逻辑。
- 网页预览的 `configured_capabilities` 从有效 `fetch_config_file` 读取 `grasp.mode` 并只读显示，Manager 未启动时也可计算；实际运行能力仍以 Manager 摘要和实时准入为准。旧层抓法字段保留文件兼容，但网页不再提供编辑。
- Manager 从 `warehouse_config_file` 启动读取，单文件上限 65,536 字节；解析后释放源 JSON，仅保留目标表、锚点和能力摘要。加载错误保存在 `inspect` 中，不使普通导航节点退出。
- `fetch_available` 表示配置能力，`fetch_ready` 表示至少一种药的配置与公共运动条件就绪；`fetch_admission` 按药报告配置与执行条件。动作、持物、ready 姿态和硬件后端仍在实际提交时重新检查。
- 仓库和取药配置均在启动时只读。手动同步、导航配置、重连、下一单或机械臂重载不会加载新仓库；旧进程保持已加载修订直到重启。`warehouse_context_error()` 比对当前 `map_id`、锚点 `point_name` 的 XY/yaw（yaw 按等价角容差）和 `route.return_point`；修改锚点后必须同步并重启，不能只读新点表即更新运行仓库。
- 补货共用本次加载的货架尺寸、层高、药名、左右码和派生观察位，并在启动时与 `restock.placement_profile`、各确认架层的 `front_edge_y_m` 合成放置带和升降目标；下次启动读取已同步的新版本并重算。

### 3.4 盘点层表与药品目录

`build_survey_layers()` 在加载时从同一份仓库文档生成扫描层表，不参与取药 profile 校验；它保留层高、药名、左右码、观察位、层原因和 `class_id`，按架 ID 与层高稳定排序。整仓盘点、单药盘点筛选、缺失标记/药名、`class_id` 回退和不可扫描原因见[盘点规范](survey.md)。

药品目录独立维护规范名和别名，schema 2 不增加目录字段，`level.drug` 继续保存规范名。网页候选取保存的目录；Manager 目标表使用本次已加载目录，不伪装热生效。删除目录中的药品名不会自动删除引用层，修改层药名也不会自动继承旧药库存；整仓盘点仍按原扫描条件，不新增目录完整性门槛。

### 3.5 文件同步与 v1 转换

仓库文件位于地图同目录，路径为 `<地图名>.<map_id 前 12 位>.warehouse.json`，正文中的 `map_id` 为完整值。网页 `warehouse_get` 返回文件、点位及 Manager 摘要；Manager 不可达时仍可编辑。`warehouse_sync` 只接受 `{map_id, base_revision, document}`，其中 `document` 为 `{schema_version, map_id, layout}`，不能自填 `revision`。流程如下：

1. 校验 `map_id` 与所选地图一致；读取当前文件或空状态，确认 `base_revision` 等于当前修订，否则返回 `warehouse_revision_changed`。
2. 以 `base_revision + 1` 生成候选修订并执行完整 schema 2 校验；若存在 `anchor`，核对 `point_name` 当前保存点的 XY/yaw 与 `anchor.point_pose` 一致，否则返回 `warehouse_anchor_changed`。
3. 将候选文档压缩序列化到同目录临时文件，写入后 `fsync`，再原子替换目标文件；失败清理临时文件并保留旧文件。请求 JSON 和文件各限 65,536 个 UTF-8 字节，文件工具使用结构化参数、不经过 shell，输出上限 262,144 字节。
4. 返回 `synced_revision` 和 `restart_required=true`；不热切换正在运行的地图或业务，不新增数据库、文件监听或同步历史库。

schema 1 仅可作为网页编辑草稿读取：原单码位置转换为 `left`，`right=null`，并移除 `cell`/`color`。显式同步前保留原字节备份 `<仓库文件>.v1-r<旧revision>.bak`；同名备份若内容不同则拒绝，避免覆盖不同转换来源。Manager 始终拒绝 schema 1，不能把 schema 转换与 `map_id` 修复混为同一操作。

### 3.6 地图身份与版本

地图 ID 由 PGM 像素、宽高、分辨率和 origin 计算，并将 `mode`、`negate`、`occupied_thresh`、`free_thresh` 的归一化解释纳入哈希。标准 `map_saver` 组合 `(trinary, false, 0.65, 0.25)` 保留旧 ID；其他解释组合附加域标记。地图内容或解释变化时旧仓库/点位文件不能自动沿用，首次更新非默认旧图需人工重新绑定标点和仓库，工具不读取旧 ID 文件兜底。地图身份与点位文件详见[导航规范](navigation.md)第 3.1 节。

## 4. 配置与参数

| 参数/项目 | 规则 |
| --- | --- |
| `warehouse_config_file` | Manager 启动时加载的 schema 2 JSON；示例 `config/maps/pharmacy.c9ec58cfa976.warehouse.json` |
| 文件大小上限 | 65,536 个 UTF-8 字节；请求与落盘文件均限制 |
| 层身份 | `shelf_id` 1～32 位 ASCII 标识；`layer` 1～2147483647；删层不重编号 |
| 标记 ID | 0～49 的整数；左右标记均存在时 `left.x_m<right.x_m`；缺失/空值不等同于 0 号标记 |
| 观察距离 | 来自取药 YAML `navigation.observation_distance_m`，当前示例 0.30 m；锚定距离 `anchor.camera_distance_m` 单独保存 |
| 升降参考 | `geometry.lift_zero_height_m`（当前示例 0.222 m）；观察初值由层高减零位得到，固件行程范围由抓取配置校验 |
| 抓法模式 | 启动 YAML `grasp.mode` 为 `front` 或 `top`；运行中覆盖层内旧字段，修改后重启 |
| 补货架层 | `restock.layers[].front_edge_y_m` 等现场字段由补货 YAML 提供，与仓库层身份联合校验 |

整机启动时网页使用 `warehouse_config_file` 所在目录，独立启动时默认读取 `config/web.yaml` 的 `maps_directory`；仓库文件、点位文件和地图 YAML 位于同一目录。具体文件格式和路径约束分别见[启动规范](startup.md)、[导航规范](navigation.md)和[平台回收补货规范](platform_restock.md)。

## 5. 验证状态与已知边界

- 当前实现已覆盖 schema 2 严格解析、三端字段校验、锚定观察位计算、目标表生成、取药/盘点/补货准入、网页编辑草稿、v1 转换备份和原子同步。软件校验通过不代表所有层具备实际抓取或扫描条件。
- 已知边界：锚点和观察位公式对相机光心、旋转标定、货架布局位姿和保存点位敏感；缺少锚点、光心 XY、光学旋转或有效观察距离的层不会生成观察位，不能在未标定条件下按默认值抓取。
- 已知边界：`marker_id` 缺失不是 0 号标记；删除层或修改层 ID 不自动重编号，网页复制架时新边界需重新确认标记和 `fetch` 参数。标记 ID 随货架 ID 变化不会自动重新分配。
- 已知边界：仓库是启动时快照；同步只写文件并要求重启，不热更新运行中的 Map/AMCL/Manager。锚定参考点或回程点在同步后发生变化时，旧上下文按 `warehouse_context_error` 拒绝，不能只刷新点表继续使用。
- 现场核对应覆盖：左右标记 ID 与物理纸码一致、层高与升降零位、观察距离、锚点保存点和回程点、`grasp.mode` 与实际抓法、未知药名/缺失字段的层原因，以及 schema 1 草稿转换备份和同步回执。
