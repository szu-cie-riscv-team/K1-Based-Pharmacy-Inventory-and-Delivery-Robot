# 网页配置独立保存与启动加载

只启动 `web.launch` 中的 `web_operator`、Foxglove Bridge 与静态 HTTP 服务，即可读取、编辑和保存网页已有的静态配置。语音、Manager、相机和 Nav2 未启动时，配置表单仍可使用；对应业务的状态、检测、重建和执行按实际节点可用性显示。这里的“离线配置”仍要求浏览器连接到板端网页服务，不是浏览器断网后保存到本地。选型、配置路径和生效边界由本文维护；接口与最小验收见[网页 Spec](../../spec/web.md)，实施与验证范围见[仓库与网页设计分析](../reviews/仓库与网页设计分析.md)。

## 1. 目标与范围

- **仓库配置页**维护货架建模、药名、别名、ArUco 标记与人工数量；**仓库管理页**只读展示已保存布局与库存，并执行盘点、取药、补货及取消等业务。两页共用原文件与接口，配置草稿不进入管理视图，数量仍独立保存并即时更新。页面规则见[网页 Spec](../../spec/web.md)。
- 首期覆盖网页已有的语音保存模式、云端 API、云端基础提示词、药品规范名与别名，以及原仓库布局编辑。五份语音配置文件共用现场配置目录：`voice_intent.yaml`、`cloud_api.yaml`、`cloud_prompt.yaml`、`local_llm.yaml`、`local_prompt.yaml`；`local_llm.yaml` 与 `local_prompt.yaml` 继续由原方式编辑，不借此增加本地模型参数表单、通用 YAML 编辑器、问答能力或新的可配置业务字段。
- 统一配置目录还存放 `fetch.yaml`、`fetch-restock.yaml`、`survey.yaml`、`ocr.yaml`、`web.yaml` 等运行配置及 `maps/`、`models/` 资源；这些文件由各自启动入口读取，网页只显式维护其既定可编辑项。补货管理页展示补货进度、药名来源与文字识别（OCR）确认结果，详见第 4 节。
- 药品目录编辑与保存规则见[药品目录设计](drug_catalog.md)，OCR 模型与关键词配置见[OCR Spec](../../spec/ocr.md)。

## 2. 选型与所有权

| 接法 | 取舍 |
| --- | --- |
| 网页直接维护各功能包现有文件 | 可解除运行节点依赖，改动最少，但升级时现场文件仍散落在安装目录 |
| 独立现场配置目录，网页保存、节点直接读取 | **采用**：每项配置只有一个持久文件，路径由启动入口统一传递，升级可保留目录 |
| 启动前复制到各功能包再启动 | 不采用：会多出可写副本，需要处理旧值覆盖、遗漏复制和显式路径不一致；当前消费者已支持传入配置路径 |

网页负责配置编辑，但不因此成为所有配置语义或业务状态的所有者。配置解析与字段校验复用原有逻辑；Manager 继续拥有仓库运行目标与药品目录快照；库存在线时由 Manager 写入，离线网页经同一存储实现写同一个文件；语音继续拥有本次模型实例与真实运行模式。其他节点读取普通文件，不通过 web ROS 服务获取启动配置，web 未运行也能沿原独立入口启动业务。保持 web 到 bringup、manager 的依赖方向，不新增 bringup 对 web 的反向依赖或配置服务节点。

## 3. 路径、默认值与升级

`web.launch`、`robot.launch` 和 `ai.launch` 提供统一 `config_dir`，默认值为相对上位机源码根目录（`2.上位机/源码文件/`）的 `config`；启动前切换到上位机源码根目录，或为配置文件和资源指定绝对路径。该目录按原格式存放运行配置与资源：

```text
config/
  voice_intent.yaml
  cloud_api.yaml
  cloud_prompt.yaml
  local_llm.yaml
  local_prompt.yaml
  drug_catalog.yaml
  fetch.yaml
  fetch-restock.yaml
  survey.yaml
  web.yaml
  camera_front.yaml
  voice_input.yaml
  voice_command.yaml
  yolo.yaml
  depth.yaml
  target_transform.yaml
  cv.yaml
  ocr.yaml
  maps/
  models/
```

其中 `config/web.yaml` 的 `maps_directory` 为 `config/maps`。模型和资源路径均相对上位机源码根目录（`2.上位机/源码文件/`）：YOLO 模型为 `config/models/vision/med4/k1_320.q.onnx`，OCR 模型为 `config/models/ocr/PP-OCRv6_tiny_det_640x640.fp16.onnx`、`config/models/ocr/PP-OCRv6_tiny_rec_48x320.dynq.onnx` 及字典 `config/models/ocr/ppocrv6_tiny_dict.txt`，唤醒模型位于 `config/models/kws/wenetspeech-3.3m/`，VAD 位于 `config/models/vad/silero/`，ASR 位于 `config/models/asr/sensevoice/`，本地意图模型为 `config/models/llm/Qwen3-0.6B-Q4_0.gguf`。

- `voice_config_dir` 与 `drug_catalog_file` 保留显式覆盖能力；未显式指定时分别从 `config_dir` 派生目录及 `drug_catalog.yaml`。统一入口先解析有效路径，再把同一语音目录传给 web 与 voice、同一目录文件传给 web 与 Manager；独立 web 或 ai 入口使用相同默认值，自定义时显式传入同一组路径。兼容入口 `voice_command.launch` 也支持 `config_dir`、`voice_config_dir` 及原单文件覆盖。各消费者直接读取文件，不依赖 web 节点在线。
- `web_config` 与 `config` 仍表示 web、Foxglove 的 ROS 参数文件；`voice_input_params`、`voice_command_params` 及相机、任务、标定参数仍沿原入口传递，不把它们与普通配置 YAML 合并成一个 `web.yaml`。统一入口将 fetch、survey、web、相机、麦克风及 YOLO、depth、TF、CV、补货与 OCR 配置集中到该目录，并逐项传递原参数路径；缺省时仍可使用功能包内路径。`config_dir` 派生语音目录、药品目录及网页的 `web.yaml`、`fetch.yaml`。
- 独立 `web.launch` 未显式指定 `config` 时优先读取 `config_dir/web.yaml`，文件不存在才使用安装模板；显式 `config` 优先，已有损坏文件直接报错。`robot.launch` 的 `web_config` 遵循同一规则；其 `fetch_config_file` 原样传给 web 与 Manager，网页不自行改用另一份几何文件，启动前不复制配置。其余相机、推理、survey 参数仍由各自入口显式传递。云端模式使用 `voice_backend=config` 与 `voice_intent.yaml` 中的 `startup_mode=cloud`。
- 地图、标点和与 `map_id` 绑定的仓库 JSON 共用 `maps_directory`（整机启动时取仓库 JSON 所在目录），库存继续沿原数量存储路径，不改变位置和格式。
- 安装包只提供默认模板。缺少现场文件时只读对应功能包的 `.default.yaml`，不在读取或节点启动时抢写；首次明确保存才创建目录和现场文件。显式旧目录中已有同名 `.default` 时仍可读取，默认外部目录没有模板时从安装包查找。已有损坏文件报告配置错误，不静默用默认值覆盖。语音原有的 `load_or_create` 已替换为只读 `load_config`，字段解析与保存逻辑由同一轻量库复用。
- 首次部署或升级时，由操作者一次性将正在使用的五份语音文件和药品目录放入统一配置目录，或继续显式指定原目录路径；已有新目录内容不被旧安装覆盖。后续升级不将运行文件复制回安装目录。系统保留 API 密钥、自定义提示词和已验证数值，不新增自动目录扫描、文件转换服务或配置备份数据库。

## 4. 保存、运行与检查

```mermaid
flowchart LR
  UI[网页显式读取或保存] --> W[web 现有文件处理路径]
  W --> F[唯一现场配置文件]
  F -->|启动或原允许的重建时读取| N[节点本次运行快照]
  UI -. 按需查询或实际操作 .-> R[节点原状态与控制接口]
```

- 网页文件读写不调用语音或 Manager 服务，不检查导航 prepared、模型就绪或机器人起点，也不触发模型加载、里程计清零、启动准备或运动。文件操作沿用原会话、单操作槽和原子保存；复用既有配置解析、序列化，保留密钥省略不变、显式空串清除以及只返回 `api_key_set` 的语义，不复制另一套字段规则。
- 网页是这组可配置文件的运行期写入入口；语音旧保存服务已退役，不再保留“将内存旧值写回文件”的通路。语音启动只读，不后台刷新文件。语音页的文件读取结果不包含运行 `state`，运行状态沿原按需话题获取。`warehouse_get` 直接返回文件与点位，Manager 摘要由 `warehouse_status` 另查；仓库的“检查取药状态”和目录的“查看运行目录”均为显式请求，读取文件不会自动查询运行节点。意图页保留目录入口，运行目录摘要统一在仓库页显示。
- 保存后提示“已保存，下次启动生效”；当前运行状态独立显示实际模式、命令行覆盖和节点可用性。API、基础提示词和保存模式可沿原空闲 voice 重建加载；药品目录必须由重启后的 Manager 形成新快照，再沿原准备交接给 voice，单独重建 voice 继续沿用旧目录。命令行覆盖在本进程的 voice 重建后仍有效，不宣称保存模式立即生效。
- `check_cloud` 保留原 voice 运行端及推理许可。每次检查按需读取最新保存的 API 与基础提示词作为本次检查快照，不替换正常业务的活动配置，也不激活模式。结果只说明该次检查；网页保存后清除本页对应的检测展示，晚到的旧结果不会把新保存内容标为已通过；原 voice 的 `config_revision` 不当作磁盘修订号。voice 不存在或许可不可用只影响检查按钮，不影响配置保存。
- 库存数量属于运行数据，始终保留在地图旁唯一 `inventory.json`，不放进启动 YAML。Manager 在线时沿原 `inventory_get`、`inventory_set` 接口读写；服务不存在时，web 的一次性文件助手复用 Manager 的 `InventoryStore` 读写。Manager 加载库存前取得稳定的 `inventory.json.lock` 排他锁并持有至退出；离线助手仅在本次读改写期间持锁。未发现服务但文件仍有所有者时拒绝离线操作；已发送 RPC 超时后不改走文件、不重放。Manager 下次启动读取离线保存值，运行中不热加载。缺失数量保持未知；损坏文件保留并报错，不被离线手改覆盖。库存契约见[数量 Spec](../../spec/inventory.md)。
- `warehouse_get` 同时返回 `fetch_config_file` 中几何与抓法预览输入生成的 `configured_capabilities`；文件错误单列 `configuration_error`，保留仓库与标记编辑能力。前端将其与运行态 `manager.capabilities` 分开显示，预览不据此开启取药或盘点。参数仅在显式读取时解析，不增加全量 YAML 编辑器。
- 补货场景使用 `config/fetch-restock.yaml` 作为任务配置，管理页读取 Manager 的补货状态并显示 `drug_source` 与 `ocr_confirmation` 摘要；OCR 模型与参数位于 `config/ocr.yaml`，由 AI 入口加载。网页保存配置不改变这些任务文件的加载时机，也不触发热重载。

## 5. 成本与依据

系统只在显式读写、启动及已有检查或重建时解析小型文件；复用 web 的 `Child` 与文件操作槽，不增加常驻节点、线程、文件监听、定时同步、参数广播、数据库、通用配置框架或热更新。Manager 的 `voice_config` 一次文件助手只链接共享配置解析库；离线 `inventory_file` 一次助手复用原数量与仓库解析源码，两者均不链接模型或 ROS 节点库。库存只多出一个持有锁的文件描述符；文件请求结束后原快速定时器停用。密钥载荷通过匿名标准输入传递，不进入命令行参数、心跳或日志。静态文件错误按原依赖关系影响相应功能，不增加全系统启动门槛；当前未测得板端 CPU 或推理延迟收益，不承诺性能降幅。

参考 ROS 2 Humble 上游实现：

- `launch_ros` 的 Node 参数实现（Humble 分支）：支持直接传入参数文件及启动覆盖；借鉴路径传递方式，不将文件复制回各功能包，原 `ai_inference` 节点隔离参数的方式保持不变。
- Nav2 `navigation_launch.py`（Humble 分支）：接收外部 `params_file`，必要时在启动中派生参数；当前没有新增重写参数的需求，不引入 `RewrittenYaml` 层。
- ROS 2 参数概念文档（Humble 分支）：节点参数服务依附运行节点；本项目使用持久文件满足节点未启动时的配置需求，不增加全局参数服务器。

仅参考上述模式，不复制上游代码或引入新运行依赖。

## 6. 验证状态与限制

源码、主机与浏览器检查已完成；板端配置目录及文件助手读回已验证。目标消费者的启动加载、网页及真实模型增量仍需按实际构建与部署范围单独验证，主机或浏览器检查不能外推为真实模型或机器人验收。损坏配置、权限不足、服务未就绪和运行节点离线时，系统按对应错误路径处理；不会用默认值静默覆盖现场文件，也不会把“保存成功”显示为“运行已生效”。
