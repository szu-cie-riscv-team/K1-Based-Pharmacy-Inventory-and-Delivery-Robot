# 药品知识目录、网页编辑与运行快照契约

## 概述

系统维护一份全局药品知识目录，记录规范药名、同药别名以及可选的 OCR 关键词。网页可以显式读取、编辑和保存该文件；Manager 在启动时加载一次目录，规则、云端和本地模型后端共用同一份运行快照。目录仅用于规范药名、别名归一化和文字识别关键词，不增加语音意图，也不保存库存或架层信息。

OCR 关键词用于两类场景：

1. **补货药名确认**：补货选中目标后，Manager 在抓取前用 OCR 识别药盒文字；命中预期药名、唯一识别出另一个已标定药名，或未能确认时，按既定规则更新或回退药名来源。
2. **盘点/取药的旁路诊断**：OCR 结果只进入终端与网页诊断，不参与任务准入、计数、扣库存或动作终态。

目录编辑、文件读写、运行快照与安装保护已接入源码；真实模型与特定实物场景的增量验收边界见第 7 节。设计说明见[药品目录模块](../design/modules/drug_catalog.md)，意图匹配见[语音意图契约](voice_intent.md)，OCR 与补货确认细节见[文字识别契约](ocr.md)与[推理交接](inference_runtime.md)。

## 1. 功能与范围

- 网页可以增删规范药名、同药别名以及可选 OCR 关键词。
- TaskManager 在启动时加载目录一次；规则、cloud 与 local 后端使用 Manager 的同一目录快照。两种模型后端共用 fetch、survey、unknown 的紧凑输出格式，参见[语音意图契约](voice_intent.md)。
- 目录只保存药名、别名与可选 OCR 关键词，不包含地图、架层、数量或凭据。
- 目录是全局文件，不携带 `map_id`，也不从 `voice_config_dir` 单独推断。

## 2. 实现结构与关键调用

下表为当前实现落点；功能沿现有包组织，不新建节点或通用配置框架。

| 位置/关键函数 | 职责及后续步骤 |
| --- | --- |
| Manager 的 `include/k1muse_manager/drug_catalog.hpp`、`src/drug_catalog.cpp`：`parse_drug_catalog` / `load_drug_catalog` | 复用现有药名与别名的值结构及 YAML 解析，保留顺序；不建立第二套药品类或通用配置库 |
| Manager 构造、`setup_fetch` / `load_warehouse` | 独立于 fetch profile 加载一次完整目录，替换 `setup_fetch` 内的独立 YAML 读取；派生原 `canonical_drugs` 集合与目标表 |
| `InferenceControl::prepare` | 仅在初始 `prepare_runtime` 请求中附加 Manager 目录快照，不改变 restart 许可，也不新增端点或往返 |
| voice 的 `install_drug_catalog` / `canonical_drug` | 安装规则并校验目录；提示词独立读取 YAML，不向模型注入目录，也不新增查询 |
| `ai_inference_main` 的命令重建循环与 voice 工厂 | 原 `work_id` 交接同时携带目录普通值；析构 join、许可与后端准备顺序不变 |
| web 的 `scripts/drug_catalog_store.py`：`load_catalog` / `save_catalog` / `execute` | 仅在显式请求时读取文件、校验并原子保存；复用现有 Child 执行，无后台任务 |
| `web_operator::request` / `file_start` / `poll_file` | 在原操作槽接入目录 get/save；只读路径由节点配置决定，不接受浏览器传入文件路径 |
| 前端 `drug_catalog.ts` 的 `DrugCatalogPanel`、`warehouse.ts` / `main.ts` 接入 | 提供全局目录草稿与保存，沿 `WarehouseOperation` 跟踪原操作 ID；未选择地图时也可编辑 |
| `warehouse_edit` / `warehouse_model` 与 `intent.ts` | 草稿输入建议取自保存目录；意图页展示运行摘要，移除固定药名与旧 survey 说明 |
| `robot.launch.py`、`ai.launch.py`、`web.launch.py` 及安装规则 | 同一个 `drug_catalog_file` 传给 web 与 Manager；默认模板与现场文件分开 |

```text
网页显式 get/save → web 原操作槽 → 一次目录文件助手 → 保存结果
TaskManager 启动时加载目录 → 原目标表 + 推理准备快照
初次 prepare_runtime → voice 安装快照；后续通过原 restart 回调交给新实例
→ 规则匹配或模型单次推理 → 规范药名 → 原 FetchDrug / SurveyWarehouse
```

受管 voice 不再直接使用 `drug_catalog_file` 自行读盘；`ai_inference` 中仅服务旧读盘分支的参数传递与必填检查随之移除，兼容的 `voice_command` 启动入口也使用 Manager 的准备交接。目录为空或延后安装不应导致 Fetch Action 客户端永久缺失，Action 客户端的创建与目录是否非空解耦。

## 3. 持久文件与校验

- `drug_catalog_file` 未显式指定时从 `config_dir` 派生，显式覆盖保留；web 与 Manager 直接读取同一文件，不在启动前复制。首次采用统一目录规则时可沿用原文件，或继续显式传入原现场路径，不能用包模板覆盖已有目录。
- 文件沿用根 `drugs` 结构，不新增 `schema_version` 或 `revision`。文字核验兼容扩展的示例如下（示例并非现场真值）：

```yaml
drugs:
  - name: 酒精
    aliases: []
    ocr_keywords: [酒精, 乙醇]
```

- 根节点只包含 `drugs`；保留现有 `name` 与可省略 `aliases` 规则，另允许可选 `ocr_keywords`。缺少 `aliases` 时按空数组处理，`drugs` 允许空数组；`name` 为去除首尾 ASCII 空白后非空的字符串，`aliases` 为同样处理的字符串数组。原 `name`/`aliases` 的错误与冲突规则不放宽。
- `ocr_keywords` 为显式非空词字符串数组；加载时去除首尾空白，并按同一药品内的首次出现顺序去重。字段缺失或为空数组时，使用规范 `name` 作为有效核验词。OCR 关键词不参与语音别名归一化，也不受跨药唯一性约束，允许多种剂型共享“布洛芬”等词；不自动从 `aliases` 扩展，也不创建另一份药品目录。
- 文件 get/save、前端 `DrugCatalogPanel` 与 Manager 内存值需配套保留 `ocr_keywords`；网页只在原药品条目内增加可选关键词编辑，保存不触发模型或动作。缺少该字段的旧文件可以正常读取，默认模板与安装保护不变；旧版严格解析器和写入端尚不兼容新字段，不能混用验证。
- Manager 仍一次加载目录，原 `name`/`aliases` 投影继续交给 voice；OCR 关键词表单独从同一快照派生，不加入 LLM 提示词或每句语音请求。OCR 扩展字段错误只形成 OCR 诊断，不并入公共运动或规范药名错误，也不禁用原取药/盘点；网页显式保存时可以按原配置错误拒绝本次无效提交并保留旧文件，不另建修复流程。
- 不进行大小写、拼音、Unicode 相似或模糊转换。规范名唯一；任一别名不得指向其他规范名，也不得与其他规范名相同。同药重复别名或等于自身规范名的条目可以规范化去重，保留首次出现顺序。
- 目录文件与网页请求上限为 64 KiB UTF-8，复用网页配置请求的大小边界，拒绝重复对象键与非法结构；不增加药品数量或扫描安全门限。
- 已有损坏文件会报告错误，读取时不修改磁盘，也不回退到默认目录；操作者显式保存完整合法目录即可替换，不为损坏文件设计特殊修复参数。
- 只安装 `drug_catalog.default.yaml`，安装规则排除运行用的 `config/drug_catalog.yaml`。首次更改安装规则时，只需清理构建缓存中的旧目录安装模板并核对 ZIP 不含运行文件，不需要修改通用打包器；不能删除板端现场文件。旧部署的原文件保留；缺少运行文件时读取安装默认模板，web 与 Manager 使用同一默认解析规则。运行节点不抢先写入初始化数据，第一次显式保存才创建现场文件。
- 文件助手验证提交的完整 `drugs` 后，在目标同目录写入临时文件并原子替换，沿用既有 flush、fsync 与 `os.replace` 方式；失败时保留可用的旧文件。操作沿原网页单控制会话与单操作槽串行，以最后一次明确保存的内容为准，不增加并发编辑修订协议、锁服务、历史库或事务日志。

### 3.1 OCR 关键词的使用

- **匹配方式**：OCR 识别文本经统一规范化后，若包含某药品的任一关键词，则记录该规范药名。多个药品可以共享同一个成分词。若某药品不是预期药名，且命中的词同时也是预期药名的关键词，则该词只作为预期药名的确认依据，不计为其他药名证据。
- **诊断分类**：识别完成且无错误时，若命中多个药名记为 `text_conflict`；命中预期药名记为 `matched`；仅命中其他药名记为 `suspected_mismatch`；均未命中记为 `unconfirmed`。识别不可用记为 `unavailable`，其他非完成状态保留原状态名。
- **补货药名确认**：在补货流程的 `RestockOcrConfirm` 阶段，Manager 使用关键词匹配结果确认或纠正当前药名：
  - `diagnosis=matched` 且预期药名已标定（存在药盒配置且至少一个补货库位使用该药），采用预期药名，来源记为 `ocr_confirmed`；
  - 识别结果唯一命中一个已标定药名时，采用该药名；若与预期相同则来源为 `ocr_confirmed`，否则来源为 `ocr_corrected`；
  - 未确认、文本冲突、识别不可用、未取得图像或等待超时时，回退到 YOLO 标签映射或显式启动覆写给出的预期药名，来源保持 `yolo_map` 或 `override`。
- **生效范围**：OCR 关键词不改变规范药名或别名归一化；关键词配置错误只影响 OCR 诊断，补货确认按不可用回退，不阻断原取药、盘点、导航或语音流程。补货状态可通过 `drug_source` 与 `ocr_confirmation` 查看当前来源、诊断、目标 ID、预期药名、确认药名与来源；有效关键词表的错误见 `ocr_state` 的 `keyword_errors`。
- 缺少运行文件时按默认规则处理；合法空目录或目录错误不会额外限制普通导航或整仓扫描。目录加载不依赖 fetch profile 是否启用，Manager 把目录错误单独记录，不并入公共运动配置错误；规范名集合为空时相关取药能力按原原因不可用。voice 安装空目录与错误摘要，不生成有名取药或单药盘点请求。整仓表达继续按原 survey 入口处理，不新增“目录必须非空”门槛。

## 4. 网页请求与显示

复用 `/k1muse/web/request` 的 `WebRequest` 与单操作槽；目录操作如下，不新增 `.srv`/`.action` 定义：

| operation | arguments | 成功 result.result |
| --- | --- | --- |
| `drug_catalog_get` | `{}` | `{drugs, error}`；`drugs` 为规范化药品数组；读取或格式错误时为 null 并说明 `error`；缺少文件时使用默认模板 |
| `drug_catalog_save` | `{drugs}` | `{drugs}`；返回实际保存的规范化数组 |

- get 读取失败时显示原因，不能把错误冒充为合法空目录或默认四药；编辑后通过同一 save 提交完整合法内容。save 的格式或写入失败沿原 `failed/error` 语义处理；成功回包丢失时先查询原 `request_id`，不自动重放保存。不增加 `base_revision`、目录 hash 或特殊修复分支。
- 目录读写不依赖选中的地图、Nav2、相机或语音节点，也不要求机器人回到起点。只复用原会话与操作槽，不改变运动来源，不发送零速或准备动作，不为目录增加机器人状态门槛；若原网页长操作仍占用操作槽，沿原忙语义处理，不增加并行写队列。helper 参数由节点固定路径传入，浏览器不能指定任意文件。
- 目录 get/save 不改变 Manager 运行快照。原 navigation_control 把目录操作与已有配置读取一样处理，不能因文件操作占槽而拒绝外部的 `set_business` / `set_motion` 交接；唯一运动 owner、速度门和原期限不变。
- 完整数组只在 get/save 的显式结果中传输，这些文件结果与目录草稿保留 `ocr_keywords`；运行时目录加载与重启生效边界不变。目录操作在 `WebState` 中只保留原 `status`/`error` 摘要，避免 1 Hz 心跳重复序列化药名。前端沿现有页面草稿与未决请求处理：晚到的 ACK 不清除更新后的编辑，后台停止结果轮询，返回查询同一 ID。
- 药品面板不绑定地图选择。保存后刷新层药名候选，不自动修改层文本或同步仓库。草稿预览可以使用保存目录，`manager.capabilities.canonical_drugs` 仍表示已加载内容，不覆盖成保存值。删除或改规范名不增加引用扫描、额外提示流程或自动转换数量，层的未知药名沿现有预览显示；别名编辑不触碰库存。
- 目录 get/save 只处理文件；运行比较在操作者点击“查看运行目录”时沿原 `warehouse_status` / manager inspect 读取 `drug_catalog:{drugs,error}`，比较规范化保存数组与运行数组，显示一致、待重启或不可查询。意图页只保留目录入口，不通过 `voice_intent_get` 查询运行快照。无 Manager、无地图或无 voice 时仍可读写目录。复用原显式 RPC，不新增 Topic 字段、目录 hash、计数/修订字段或后台轮询；保存不会把旧运行快照伪装成已更新。
- 补货相关状态由 Manager 的 `restock_status` 输出，包括 `identification_source`、`drug_source` 与 `ocr_confirmation`（含 `enabled`、`diagnosis`、`target_id`、`expected_drug`、`confirmed_drug`、`source`），网页与终端据此显示确认结果；等待超时或不可用时显示回退来源，不显示为确认成功。

## 5. 初始准备、重建与模型输入

Manager 加载目录后，向 voice 提供的 `name/aliases` 投影示例如下；文字核验所需的 `ocr_keywords` 留在 Manager 同一加载快照内派生 OCR 比较表，不因扩展字段让 voice 拒绝原目录：

```json
{"drugs":[{"name":"酒精","aliases":[]}],"error":""}
```

文件错误时使用 `drugs=[]`、`error` 为实际原因；不混入地图、数量、API 或凭据。快照在 Manager 内冻结直到该 Manager 重启，不新增修订或身份协议。

1. 首次 `InferenceControl::prepare("voice_command")` 向原 `prepare_runtime` 请求的 arguments 增加 `drug_catalog`，与原 `work_id` 一起交接。voice 在原准备函数前安装目录，再构造提示词与预热；构造器不抢先读取新文件，也不用固定药名创建提示词。
2. voice 收到原 restart 许可后，把 `work_id` 和自己已持有的目录快照沿已有 restart 回调传给 `ai_inference` 重建循环，再交给新 command。普通许可与 replaces 请求/响应保持原样，不在许可回包中再次传目录。
3. 新实例安装该值后走原 `prepare_runtime` 内部准备路径。重建不会再收到一次 Manager 的 `prepare_runtime` 请求，因此原回调需要交接目录；Manager 目录在运行期间不热变更，无需再次读取或比较版本。
4. 直接运行的 `voice_command` 也等待 Manager 的原准备交接，不提供独立读盘后备路径；缺少 Manager 时沿原不可用状态处理。正常逐句 `accept_transcript`、模型 job 与视觉热路径不携带目录快照，也不重新读文件。

`install_drug_catalog` 复用统一校验并设置内存表；原 `canonical_drug` 继续执行精确别名归一化。cloud 与 local 直接使用各自的 YAML 文本，原 `system_prompt()` 拼接函数已移除，不再附加 name/aliases 或固定契约；目录校验以 cloud/local 输出的药名为输入，不再反查原句，也不要求药名集合相等；rules 保持原规则，结构与数量校验、派发校验保留。基础提示词保存后只重建对应缓存，不从磁盘更换目录。

默认提示词用于分类与药名抽取，云端和本地都允许对明显的 ASR 同音结果进行纠正。模型输出原句别名时按同一目录归一化，输出目录外名称时拒绝派发。已保存提示词的切换与本地 grammar 见[语音意图契约](voice_intent.md)。

目录、架层或数量不放入模型 prompt，也不复制每药 QA。沿现有 `ctx=1024`、输出预算与前缀 KV，快照在同一 Manager 运行期间稳定，模型不因网页保存而重新加载。QA 查询后续采用 RAG，当前不增加检索接口、模型调用、tokenizer 服务或自动扩展上下文。

## 6. 生效与兼容边界

- 修改别名、药名或 OCR 关键词后需显式保存；更改层药名则另行按原仓库同步流程处理。当前 Manager 与 voice 继续使用旧目录和旧仓库快照；普通下一单、意图页重新读取或只重建 voice 都不会加载新目录。按既有运行组启动/停止方法重启 Manager 后，初始准备才会把新目录交给 voice；网页不提供自动运动或一键重新准备。
- 顶层 `robot.launch` 与单独 web/ai 入口需要统一 `drug_catalog_file`；`web.launch` 增加可选覆盖，未覆盖时沿同一 `config_dir` 默认路径，web 的显式节点配置仍可覆盖单独入口。
- 目录不加入仓库 schema2、warehouse revision 或 inventory 格式。目录不增加业务接口；`FetchDrug` 当前清单契约归[取药契约](fetch.md)，`SurveyWarehouse` 不变；CLI 仍只接受规范名，不新增目录网络查询。
- 发布需配套更新 Manager、web、bringup/ai 与前端生产资源；voice 与 Manager 的首次准备消息须同时支持目录 JSON 载荷，`ai_inference` 内的重建回调携带已有目录值。旧版仍会各自读盘，只重启 voice 可能不同步，不能以旧节点验证本契约。安装升级不覆盖现存运行目录或 cloud/local 自定义配置。

## 7. 验证状态与已知边界

目录解析、文件读写、网页 RPC、运行快照、初次准备与重建交接已接入源码，具备受控测试覆盖；验收范围如下：

1. **格式解析与安装保护**：覆盖默认模板、缺少 `aliases`、空表、别名冲突及保存后重读；确认升级不覆盖运行文件。沿用现有测试依赖，不新增测试框架。
2. **Manager 与 voice 交接**：初次准备安装快照，原重建回调把目录交给新实例；保存后只重建 voice 仍使用旧目录，重启 Manager 才更新。restart 许可沿原回归，不新增目录分支；覆盖空目录与文件错误不会造成虚构药名，也不新增整仓门槛。
3. **网页文件 RPC 与面板**：没有 Manager、voice 或地图选择时也能编辑；候选随保存更新，但运行状态不伪装为已更新；丢回执时查询原 ID，不重复写；保存不触发底盘、里程计清零或模型工作。生产资源需要同步构建。
4. **规则、模拟 cloud 与本地输入**：新增规范名及别名可用于取药与单药盘点，系统提示词不包含目录名或别名；目录增删仍影响规则匹配与后校验；旧的三种 Action、整仓、取消、busy 与未知药分支不降级为整仓回归。受控模型输出只能证明路由与派发，不能当作真实模型理解。
5. **真实消费者与实物验收**：编译真实受影响消费者；部署后以新增药名分别验证实际本地模型、云端模型和一次原业务派发，区分 ASR 原文、模型解释、Manager 准入及实物终态。既有盘点/取送的验证记录不因本次目录变更被重置，也不替代新增目录的验收。

- 既有实车流程已读回过 OCR 诊断记录；目录编辑到运行重新加载的完整链路仍待专项验证。
- 补货药名确认逻辑已接入源码：命中预期药名、唯一识别其他已标定药名、未确认/冲突/不可用/超时的回退，以及 `restock_status` 的 `drug_source` 与 `ocr_confirmation` 字段均可从代码核对；真实 OCR 模型、四类药盒与终端/网页联动的端到端验收仍待完成。
- 真实云端/本地模型、麦克风与新增目录的实物增量尚未验收，不记为通过。
