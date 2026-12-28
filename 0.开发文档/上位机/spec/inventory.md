# 药品数量快照、人工改数与结算规范

## 概述

本规范定义机器人药品数量的运行时数据模型、持久化文件、人工修改接口，以及盘点、取药和平台回收补货三类业务对数量的写入规则。数量表由 TaskManager 在内存中维护，网页、语音和调试入口不直接访问库存文件；Manager 未运行时，网页通过文件助手读写同一份数据。所有入口共享同一套字段约束、文件锁和原子保存实现。

## 1. 功能与范围

- 运行时维护“当前已加载地图”的一份层数量表，按 `shelf_id + layer` 定位，同时校验 `drug`。数量用于展示、取药计划计算和逐盒结算，不作为导航、抓取或补货受理的前置条件。
- 仓库 schema 2 继续保存几何、药名、ArUco 标记和取药配置；数量是独立运行数据，保存为仓库旁路文件，不写入仓库 JSON，不改变仓库修订号生成方式。
- 写入路径包括：整层盘点成功、本层盘点未完成、人工绝对设值、取药逐盒扣减、补货确认上架增量。所有修改均只更新对应层，重复扫描覆盖当前快照，不做累加。
- 系统不实现数据库、逐盒台账、事件历史、跨动作事务、掉电自动恢复、后台重试或持久化请求去重库。物理动作已经完成但文件尚未保存时，由人工或重新盘点修正。

仓库布局与层身份见[仓库数据规范](warehouse.md)，盘点流程见[盘点规范](survey.md)，取药与交付见[取药规范](fetch.md)和[交付规范](delivery.md)，补货增量结算见[平台回收补货规范](platform_restock.md)。

## 2. 实现结构

### 2.1 代码入口

| 位置 | 职责 |
| --- | --- |
| `ros2_ws/src/k1muse_manager/include/k1muse_manager/inventory_store.hpp`、`src/inventory_store.cpp` | `InventoryStore`：加载、查询、逐层写入、增量结算、原子保存和文件锁；不包含 ROS 实体，不创建定时器 |
| `ros2_ws/src/k1muse_manager/src/task_manager_control.cpp` | 处理 `/k1muse/task/control` 的 `inventory_get`、`inventory_set` |
| `ros2_ws/src/k1muse_manager/src/task_manager_survey.cpp`、`task_manager_fetch.cpp`、`task_manager_slot_detection.cpp` | 盘点层提交、取药逐盒扣减、补货上架增量的调用点 |
| `ros2_ws/src/k1muse_manager/src/inventory_file_main.cpp` | Manager 未在线时的一次性离线库存读写工具，与 Manager 共用 `InventoryStore`、schema 和锁 |
| `ros2_ws/src/k1muse_web/scripts/map_helper.py` | 网页文件操作入口；库存操作调用上述原生文件助手，不自行维护第二套库存逻辑 |
| `ros2_ws/src/k1muse_web/src/web_operator.cpp` | 在线转发 Manager 短请求；Manager 不可达时调度离线文件助手 |
| `apps/k1muse_web/src/warehouse.ts`、`warehouse_inventory.ts` | 数量展示、人工设值和读写回执处理 |

### 2.2 数据流

```text
盘点提交 / 人工设值 / 取药逐盒扣减 / 补货确认上架
    → 原 TaskManager 执行上下文中更新 InventoryStore 内存行
    → 同目录临时文件写入、fsync、原子替换
    → 返回 persisted、error 与更新后的层记录
    → 业务继续收尾，或网页显示保存状态

数量查询
    → 只读内存投影，不重新读取磁盘，不触发几何刷新
```

数量修改与查询均在现有 Manager 执行器或短文件请求中完成，不新增库存服务节点、后台工作线程或周期落盘机制。

## 3. 关键行为与接口

### 3.1 文件路径、格式与层身份

库存文件与仓库文件位于同一地图目录，由仓库文件路径派生：将 `.warehouse.json` 后缀替换为 `.inventory.json`。对于标准命名，即 `<地图名>.<map_id 前 12 位>.warehouse.json` 对应 `<地图名>.<map_id 前 12 位>.inventory.json`。正文中的 `map_id` 为完整值；浏览器、语音和调试接口不能传入任意文件路径。

文件为 UTF-8 JSON，根对象仅含 `schema_version`、`map_id`、`layers` 三个字段，`schema_version` 固定为 `1`。格式示例：

```json
{
  "schema_version": 1,
  "map_id": "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa",
  "layers": [{
    "shelf_id": "A",
    "layer": 1,
    "drug": "酒精",
    "warehouse_revision": 8,
    "quantity": 4,
    "source": "scan",
    "updated_at": "YYYY-MM-DDTHH:MM:SSZ",
    "observed_at": "YYYY-MM-DDTHH:MM:SSZ",
    "last_scan": {
      "status": "complete",
      "attempted_at": "YYYY-MM-DDTHH:MM:SSZ",
      "reason": ""
    }
  }]
}
```

| 字段 | 约束与语义 |
| --- | --- |
| `shelf_id`、`layer`、`drug` | 与当前仓库层身份一致；同一文件内 `shelf_id + layer` 唯一；`layer` 为 1～2147483647 的整数；`drug` 为该数量的药名来源 |
| `warehouse_revision` | 最近一次形成该数量的 `scan` 或 `manual` 所对应的仓库修订；未知数量为 `null`；按层保存，不能用其他层的新修订覆盖旧层 |
| `quantity` | `null` 或 0～2147483647 的整数，拒绝布尔值、浮点数和负数；`null` 表示未知，`0` 表示已知为零 |
| `source` | `scan`、`manual`、`fetch`、`restock` 或未知时的 `null`，表示当前数量最后一次修改来源 |
| `updated_at` | 当前数量最后修改时间，按 UTC ISO 8601 字符串保存；未知且无有效修改时为 `null` |
| `observed_at` | 最近一次完整实物盘点完成时间，初始为 `null`；人工设值、取药扣减和补货增加不刷新该字段 |
| `last_scan` | `null` 或 `{status, attempted_at, reason}`；`status` 仅为 `complete` 或 `incomplete`，记录最近一次实际盘点结果 |

文件读取执行严格结构校验：拒绝重复键、非 UTF-8、非法字段、重复层身份、未知来源和超限文件；层记录只允许上述九个字段。`updated_at` 与 `observed_at` 按字符串保存，业务写入 UTC 时间，网页按本地时区展示；ROS 源时间戳只用于扫描观测配对，不作为日历时间。

### 3.2 当前快照投影

- 内存以 `shelf_id + layer` 为键；查询时同时比较 `drug`。没有记录、当前 `drug` 为空或药名已变更时，该层当前 `quantity` 为 `null`，不将旧药数量转移给新药；单纯读取不修改旧记录。
- 若某层发生实际修改，可以替换该位置记录；系统不保存历史版本。未完成盘点只在 `drug` 匹配时保留旧数量、来源和时间；`drug` 不匹配时，为当前药名建立未知行。
- `map_id` 不匹配的库存文件不作为当前表加载。同一地图但 `warehouse_revision` 不同，按旧配置记录展示；已有数量与当前加载修订不同的层在查询结果中标记 `stale=true`，未知数量标记 `stale=false`。
- 取药扣减和补货增加保留该层原 `warehouse_revision` 与 `observed_at`，因为两者都没有重新进行几何盘点；只有 `scan` 或 `manual` 才更新数量形成修订。
- 同药分布在多层时逐层保存。展示可计算已知层小计与未知层数；存在未知层时不能把 `null` 当作 0 形成完整总库存，也不能用汇总值决定取药层。
- 若展示“本次单药盘点总量”，只有本单选中的全部匹配位置均成功完成且结果已保存时才可求和；部分失败时只能展示成功层小计、旧值时间和未完成原因。

### 3.3 写入路径与保存结果

| 触发 | 内存修改 | 文件写入 |
| --- | --- | --- |
| 盘点层完整成功 | 覆盖该层 `quantity`；`source=scan`；更新 `warehouse_revision`、`updated_at`、`observed_at`；`last_scan.status=complete` | 每层一次 |
| 盘点层最终失败或取消 | 保留旧数量及其 `source`、`warehouse_revision`、`updated_at`、`observed_at`；`last_scan` 写为 `incomplete` 及实际原因和时间；无旧记录时数量、来源、时间为 `null` | 记录发生真实变化时保存一次；未访问或跳过的层不伪造失败记录 |
| 人工绝对设值 | 覆盖为范围内的非负整数；`source=manual`；更新 `updated_at` 与 `warehouse_revision`；保留 `observed_at`、`last_scan` | 每次实际受理且值发生变化时保存；值未变化时直接返回当前记录 |
| 取药单盒完整成功 | 已知正数减 1，`source=fetch` 并更新 `updated_at`；保留 `observed_at`、`warehouse_revision`、`last_scan` | 仅数量实际变化时保存；已知 0 或未知不产生写入 |
| 补货确认上架 | 已知数量加 1，`source=restock` 并更新 `updated_at`；保留 `observed_at`、`warehouse_revision`、`last_scan`；未知数量保持未知 | 仅已知数量实际变化时保存 |

每次修改先更新内存，再在业务停稳的层提交点、每盒整链完成边界或空闲短请求中同步写整个小文件。写入使用同目录临时文件，完整写入后执行 `fsync`，关闭后原子替换目标文件；失败时删除本次临时文件并保留原目标文件，不回滚已经发生的物理动作。

`InventoryStore` 维护仅内存的 `dirty` 标志和 `load_error`、`save_error`。写失败时保留新的内存值，`persisted=false`；后续真实修改或显式人工设值会再次尝试写入完整快照，成功后清除 `dirty`，不设空闲重试循环、定时落盘、扫描重放或扣数重放。`persisted=true` 表示无加载错误且没有待保存修改，不表示文件必然已经存在；首次缺文件且全部未知时也可以为 `true`。

### 3.4 加载错误、文件锁与离线访问

- 文件不存在是合法首次状态，首次修改时创建。文件存在但损坏、读取失败或 `map_id` 不符时，加载器记录 `load_error`，数量按未知展示，保留原文件不重建、不覆盖；本次新结果可留在内存并显示尚未保存，需要人工处理原文件后重启。系统不提供强制覆盖或修复 RPC。
- `InventoryStore::load_inventory()` 在读取前对稳定的 `<inventory>.lock` 文件执行非阻塞排他 `flock`。Manager 持锁至退出；离线文件助手每次请求创建 `InventoryStore`，持锁至请求结束；锁文件不删除。锁冲突返回 `inventory_owner_active`，不读取被占用的库存。
- 离线工具通过 `inventory_file_main` 执行单次 `inventory_get` 或 `inventory_set`，校验仓库文件和 `map_id`，再复用同一个 `InventoryStore`。在线 Manager 已持锁时离线写入会被拒绝；并发启动 Manager 时，若未取得锁，按加载失败语义运行，数量未知且写盘禁用，待离线操作结束后重启 Manager 再加载。

### 3.5 短请求接口

复用 `/k1muse/task/control` 的 `WebRequest`，不改变服务消息字段，也不新增长任务 Action。

| operation | arguments | 处理条件与结果 |
| --- | --- | --- |
| `inventory_get` | `{map_id}` | Manager 已加载该地图时可读；任务进行中也可读；从内存投影返回，不读盘、不刷新几何 |
| `inventory_set` | `{map_id, shelf_id, layer, drug, quantity}` | 当前层身份和药名匹配，`quantity` 为 0～2147483647 的整数，且当前无活动或预受理业务；绝对设值，不执行或确认任何硬件动作 |

`inventory_get` 结果为对象，包含 `map_id`、`loaded_warehouse_revision`、`persisted`、`load_error`、`save_error`、`layers`。`layers` 按当前仓库目标顺序投影，每项包含第 3.1 节的层字段和派生字段 `stale`；无错误时错误字段为空字符串。完整结果只在显式查询中返回，不进入 1 Hz WebState 心跳。

`inventory_set` 成功时返回更新后的 `layer`、`quantity`、`persisted`、`error`、`save_error`；`persisted=false` 时必须显示“已改内存、尚未保存”，不能视为磁盘成功。Manager 拒绝时使用 `accepted=false` 及简短错误码：`map_changed`、`layer_not_found`、`drug_changed`、`quantity_invalid` 或 `business_busy`。离线文件助手可能返回 `inventory_owner_active`、`inventory_target_changed`、`warehouse_unavailable` 等错误。

网页经 `/k1muse/web/request` 转发同名操作：`inventory_get` 为只读短操作，不占用或覆盖正在运行的盘点长操作槽；`inventory_set` 使用原单操作槽，在线由 Manager 判定，服务不可见时由文件助手执行。离线助手校验地图 ID、架层身份、药名和非负整数数量；请求回执丢失时按原 `request_id` 或 `operation_id` 查询，不自动重发，不持久化 `request_id` 去重库；重复 `inventory_get` 不写盘，未变化的绝对设值可直接回读。

### 3.6 取药计划与逐盒扣减

取药受理按请求数量计划每药盒数，每趟最多三盒，启用交付时可分趟执行；每种药按当前顺序选择一个可执行层。库存数量含零值只用于展示和逐盒结算，不作为是否选择该层的条件。层末实际不足时按实际取药数报告，搜索结束不自动将库存写为零。已有 `stale` 投影继续用于展示；盘点未完成时保留原数量。

扣减挂点为正抓末盒安全收回真实完成，或非末盒独立存放整链完成、回到安全位并收到新鲜空闲反馈之后，且在继续下一盒、返航、暂停或取消收尾之前。取消发生在本盒执行期间而本盒最终成功时，仍先完成本盒结算；取消不清除已取事实，也不回滚此前扣减。内部 `GRIP` 成功或仅张爪不能提前代表整盒完成；安全收回后尚未存放即取消，按实际手持数量结算该盒，不追加存放。

每药已取数量与本单已取数量同步增加，库存对同一盒最多扣减一次。`effective_quantity()` 查询当前层、药名、地图和仓库修订都匹配的有效数量；缺失、损坏或旧修订视为未知。已知正数执行减 1 并下限为 0，未知保持未知。系统不新增持久化 Goal 账本或后台扣数工作线程。

| 实际结果 | 数量行为 |
| --- | --- |
| 未受理、导航失败、明确空夹、抓取或收回未完成 | 不自动扣减；中途已抓但结果不确定时保留旧值并提示人工复核或重新盘点 |
| 本盒完整成功 | 每盒更新对应层一次，数量未变化时不写盘 |
| 后续盒失败、取消或返航失败 | 保留此前真实扣减，不加回、不重扣 |
| 写盘失败 | 保留新内存值和待保存标志，继续业务收尾；不因文件错误取消已执行的抓取 |
| 进程重启或取出与写盘之间掉电 | 不自动补扣、回放或补偿，由人工或重新盘点修正 |

取药 `inspect` 与 `last_result` 保留 `inventory_update` 小摘要，并按每盒结算更新；逐药请求、计划、已取和已交付数量的语义见[取药规范](fetch.md)。交付流程不在外放时二次扣减，也不因交付或返航失败加回。

### 3.7 补货增量结算

补货在确认上架后调用 `InventoryStore::apply_restock_inventory_delta()`，对当前层已知且小于 `INT32_MAX` 的数量加 1，来源记为 `restock`，保留 `observed_at` 与原 `warehouse_revision`。未知数量不推测为 0，保持 `null`，返回结果中 `handled=false`、`quantity=null`，用于提示“已上架但总量待核对”；`quantity` 已达到上限时也不增减。每盒只在确认放置时结算一次，不重复计数；物理上架与库存保存分别报告，保存失败不回滚物理放置。

## 4. 配置与参数

库存功能不增加独立 YAML 参数文件，相关路径和身份来自已加载仓库：

| 项目 | 约束 |
| --- | --- |
| 库存文件位置 | 与仓库文件同目录，后缀由 `.warehouse.json` 替换为 `.inventory.json`；不接受任意路径 |
| 文件大小上限 | 读取时上限 1 MiB；超出或读取失败按 `load_error` 处理 |
| `schema_version` | 固定为 `1`；`map_id` 必须与加载仓库一致 |
| 数量范围 | `null` 或 0～2147483647；拒绝布尔、浮点和负数 |
| 仓库修订 | 0～9007199254740991（2^53−1）的整数，与仓库 `revision` 规则一致 |
| 来源枚举 | `scan`、`manual`、`fetch`、`restock` 或 `null` |
| 保存方式 | 同目录临时文件 + 完整写入 + `fsync` + 原子替换；失败保留原文件 |
| 并发控制 | 对稳定 `.lock` 文件使用非阻塞排他 `flock`；Manager 持锁至退出，离线助手持锁至单次请求结束 |

现场配置目录由启动参数 `config_dir` 指定，库存文件随所选地图目录加载；具体路径派生和文件校验见[仓库规范](warehouse.md)及[启动规范](startup.md)。

## 5. 验证状态与已知边界

- 当前实现已覆盖库存加载、内存投影、人工设值、盘点层覆盖、取药逐盒扣减、补货上架增量和离线文件读写；在线 Manager 与离线助手共享同一 schema、锁和原子写入实现。
- 已知边界包括：不提供历史台账、跨动作事务或掉电恢复；加载错误时拒绝覆盖损坏文件；文件锁冲突时离线请求失败，需要结束占用方或重启；旧修订数量只读展示并在 `stale` 中标出，不参与有效取药扣减。
- 当同一药品分布在多层且存在未知层时，页面和接口只能给出已知层小计，不能据此推断完整总库存；单药盘点部分失败时，旧值不等于本次实测总量。
- 现场验证应重点核对：已知数量与未知数量的区分、逐层修订投影、取药和补货只结算一次、写盘失败后的内存与磁盘状态，以及在线/离线所有权切换。
