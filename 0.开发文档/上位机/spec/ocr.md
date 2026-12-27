# 药盒文字核验（OCR）规范

## 概述

K1Muse 提供可选的药盒文字核验能力，由单独的 OCR worker 使用文本检测与识别模型读取已选药盒图像，并将识别文本与药品目录中的关键词进行比对。OCR 在盘点与取药流程中作为旁路诊断，不改变原业务动作、计数或库存结算；在平台回收补货中，OCR 在抓取前参与药名确认，可在限定等待时间内确认或纠正 YOLO 标签给出的候选药名，超时或无法确认时回退到原候选来源。该能力不修改 `FetchDrug`、`SurveyWarehouse` 消息，也不新增业务 Action、调度节点或运动入口。

## 1. 功能与范围

### 1.1 盘点与取药：旁路诊断

- 盘点在每次扫描中为本任务、架层、轮次首次出现的有效 Tracker ID 登记一次 OCR；取药在目标锁定或实际切换目标 ID 时登记一次。OCR 使用与业务相同的 RGB 帧和检测框，由独立 worker 在后台处理。
- 识别结果用于终端日志和网页“药盒文字核验”区域展示，状态包括待识别、识别中、完成、不可用及未确认等诊断。OCR 是否启用、就绪、忙、完成、匹配或出错，均不能成为盘点/取药的 READY、Active::Pending、导航、语音恢复、计数、库存扣减、机械动作或 Action 终态的条件。
- 盘点与取药不设置单图/单盒 OCR 时限、源龄淘汰、定时清理 pending、多帧确认、自动重试、重拍、优先级预测或阶段切换截断。OCR 等待不插入原 YOLO/CV/深度、执行器交接或任务整体期限。

### 1.2 补货：抓取前药名确认

- 补货选中取药台上的目标后，Manager 先按 YOLO 标签映射或配置覆写确定候选药名，并在启用 OCR 时登记该目标的文字核验。Manager 先进入 `RestockPick`；若 OCR 请求进入等待，则转入 `RestockOcrConfirm`，等待 OCR 结果或 `limits.observation_timeout_sec` 超时后再决定抓取使用的药名。
- OCR 命中预期药名时，药名来源记为 `ocr_confirmed`；唯一识别到另一种已标定且可上架的药品时，药名来源记为 `ocr_corrected`，按 OCR 读取的药名选择库位并上架。未确认、文字冲突、OCR 不可用或等待超时，回退到 YOLO 标签或配置覆写。
- 补货 OCR 只改变药名身份、目标库位和库存结算所用药名，不改变抓取与放置动作的终态判定、载位规则或库存结算规则；OCR 不可用或超时不会阻止抓取，补货仍按回退药名继续。
- OCR 结果不改变 `start_restock` 的受理条件，也不新增补货业务阶段之外的独立调度器。`RestockOcrConfirm` 的超时复用任务配置中的观测期限，不引入新的通用 OCR 服务期限。

## 2. 实现结构

### 2.1 主要代码入口

| 位置 | 职责 |
| --- | --- |
| `ros2_ws/src/k1muse_bringup/launch/ai.launch.py`、`ros2_ws/src/k1muse_web/launch/robot.launch.py` | 透传 `enable_ocr` 与 `ocr_params`；启用 OCR 时构造可选组件，不把 OCR 准备纳入原 YOLO/Manager READY 链 |
| `ros2_ws/src/k1muse_manager/src/ai_inference_main.cpp` | 在共享 AI 进程中按需创建 OCR 组件；OCR 参数或准备错误在其内部报告，不使整个 AI 进程退出 |
| `ros2_ws/src/k1muse_perception/src/yolo_detector_node.cpp` | Tracker 之后先发布业务检测，再通过 `try_submit()` 提交最新 RGB 图与同帧检测框，供 OCR 按 ID 取图 |
| `ros2_ws/src/k1muse_perception/include/k1muse_perception/ocr_node.hpp`、`src/ocr_node.cpp` | `OcrNode` 控制服务、目标截图缓存、worker 线程、`try_submit()` 取图、模型预热、结果发布和退出收尾 |
| `ros2_ws/src/k1muse_perception/include/k1muse_perception/ocr_engine.hpp`、`src/ocr_engine.cpp` | `OcrEngine::infer()`：检测、候选过滤、文字行变换、识别与关键词早退，复用单 worker 的 Session 和缓冲 |
| `ros2_ws/src/k1muse_manager/src/task_manager_ocr.cpp` | `observe_ocr()`、`end_ocr()`、`on_ocr()`、`ocr_state()`：登记、诊断、补货确认与状态摘要 |
| `ros2_ws/src/k1muse_manager/src/task_manager_restock_pick.cpp`、`task_manager_runtime.cpp`、`task_manager_restock.cpp` | 补货选中目标后的 OCR 登记、`RestockOcrConfirm` 阶段、超时回退、`restock_status()` 字段 |
| `ros2_ws/src/k1muse_web/src/web_operator.cpp`、`apps/k1muse_web/src/warehouse.ts` | 接收 OCR 摘要、在 `web/state` 的 `operation_result.ocr` 中呈现；补货进度显示药名来源 |
| `ros2_ws/src/k1muse_perception/include/k1muse_perception/ocr_text.hpp` | 原文与比对文本的有限规范化；原文和识别分数始终保留 |

### 2.2 运行链

```text
盘点/取药原始检测
  → 有效目标事件（盘点新 ID 批次 / 取药锁定或切换 ID）
  → Manager 登记 observe（按目标批量）
  → 感知端在最新同帧 RGB 上锁定 Tracker ID 对应的框
  → OCR worker：det → 候选框 → 逐行 rec/CTC → 命中关键词可提前结束
  → 结果事件（version=2）
  → Manager 更新诊断记录并发布任务 OCR 摘要
  → 终端日志与网页展示；原业务继续运行

补货
  RestockPick 选中目标 → observe_ocr(mode=restock, expected_drug, target_id, after_stamp_ns, keywords)
  → 若启用 OCR 且请求未立即失败：RestockOcrConfirm（上限 limits.observation_timeout_sec）
  → OCR 终态或超时 → 确认/纠正/回退 r.drug → restock_plan_pick → Grasp
  → 抓取完成后按实际载位登记 cargo_drugs，后续用于库位选择和库存结算
```

## 3. 关键行为与接口

### 3.1 登记键、事件顺序与截图

识别项使用已有事实组成的键：`task_id + shelf_id + layer + attempt + target_id`。`attempt` 在盘点中复用扫描轮次；取药没有扫描轮次时取 0；补货使用任务 ID、空 `shelf_id`、层号 0 和递增的 `ocr_attempt`。同一键只登记一次，不建立额外身份服务或全局永久 seen 表。

- **盘点**：`on_survey_boxes` 已筛选的有效 Tracker ID 作为事件来源；不增加 OCR 稳定帧、深度或停稳条件。同一批新 ID 按十进制数值顺序登记，例如 `1 → 2 → 10`；后续新 ID 追加，已入列工作不抢占、不重排。同键后续帧、未命中或空结果不触发重试。
- **取药**：在 `target_locked` 以及实际更换 ID 的 `target_switched` 处登记；`target_reacquired` 同一 ID 不重发。原链路立即执行靠近、调位和抓取准备，不等待 OCR；动作中的升降、微调、开始抓取、关闭 YOLO 或换层不取消已登记工作。旧 ID 结果只能显示为旧目标结果。
- **补货**：`restock_pick()` 横向对中并停稳后选中目标，设置 `RestockRun::confirm`，登记该 Tracker ID 和当前抓点帧的源时间下界 `after_stamp_ns`；OCR 只使用源时间晚于该下界的同 ID RGB 框。启用 OCR 且请求进入等待时进入 `RestockOcrConfirm`；未启用 OCR 或请求立即失败时不进入该阶段，直接按 YOLO 标签或配置覆写抓取。OCR 未确认时回退原候选药名，不改变抓取动作。
- 每项保存一份图像共享引用、同帧实测 ROI 和上下文；同帧多个目标共享同一图像，worker 使用 `cv::Mat` 视图取 ROI，完成后释放图像引用。没有截图时不伪造源时间戳，也不保留视频历史；不追索旧帧，感知端只使用最新输入快照或后续检测回调。
- `end_task` 对原任务结束后仍未取得截图的待处理项进行退休，并发布可见的未取得截图结果；已保存截图的项仍按顺序处理并异步报告。OCR 列表不要求原业务排空，也不因晚到结果修改已经发出的 Action 终态。
- 任务结束后保留的 OCR 记录只用于展示；晚到结果按原 `task_id` 和身份更新仍保留的任务记录，任务记录已退休时只写日志，不覆盖新任务。
- 处理顺序可能使显示延后；待处理图像数增加时内存随之增长，不宣称队列占用恒定，也不加入按时丢项或业务等待。

### 3.2 控制接口与结果载荷

#### 3.2.1 控制服务

复用 `/k1muse/perception/ocr/control`（`WebRequest`），Manager 只在业务事件处异步提交，不使用会设置 `Active::Pending` 或失败整个任务的业务 RPC 包装。

| operation | arguments 与含义 |
| --- | --- |
| `observe` | `{task_id, mode, shelf_id, layer, attempt, expected_drug, keywords, target_ids}`。`mode` 为 `survey`、`fetch` 或 `restock`。survey/fetch 可登记一批目标 ID；restock 只登记一个 ID，并附 `after_stamp_ns`。`target_id` 必须在目标侧为十进制数字 ID；重复键只登记一次。 |
| `end_task` | `{task_id}`；原任务真实结束或取消后退休未取到截图的登记，已存截图仍按顺序处理；不返回“所有 OCR 计算已完成”的业务证明。 |
| `enable` / `disable` | 只改变 OCR 是否接收新的 `observe`；`disable` 不截断已登记工作，也不作为 YOLO 关闭或原任务结束的前置条件。 |

`Manager::observe_ocr()` 在补货模式传 `mode=restock`、`expected_drug`、目标 `target_id`（单元素 `target_ids`）、`after_stamp_ns` 和药品目录 `ocr_keywords`；若该药没有配置关键词，补货会以规范药名作为单元素关键词列表提交。盘点/取药使用目录中的关键词，关键词配置错误形成 `OCR unavailable` 诊断，不触发业务失败。`request_id` 沿用原 WebRequest 调用关联；响应只表示事件已受理，不表示识别完成。服务未建立、组件不可用或普通请求错误只形成 OCR 提示，不重发业务，不增加 OCR ACK 期限或查询循环。

#### 3.2.2 观测结果

复用 `/k1muse/perception/ocr/observations`（`std_msgs/String`，JSON，`version=2`），发布者使用 Reliable/Volatile/KeepLast(10)。字段包括：

| 字段 | 含义 |
| --- | --- |
| `version` | 固定为 `2` |
| `task_id` / `mode` / `shelf_id` / `layer` / `attempt` / `target_id` | 登记身份与归属；不是运动控制命令 |
| `expected_drug` / `matched_keyword` | 登记时的预期药名与本次实际命中的词；未命中时为空 |
| `status` | `waiting_image`、`queued`、`running`、`completed` 或 `unavailable`，仅反映 OCR 自身状态 |
| `header` / `image_width` / `image_height` / `roi` | 实际取得截图的原 RGB 源信息、原图尺寸和原图像素 ROI；未取图时不伪造源时间戳 |
| `texts` | 已实际识别的原文、原图像素四边形 `polygon` 和 `rec_score`；ROI 坐标已加回偏移，不将 ROI 坐标冒充原图坐标 |
| `error` | 未取得截图或 OCR 普通错误的说明；空文字不等于业务故障 |
| `truncated` / `candidates` / `recognized` | 候选数量、实际识别行数及是否因行数预算截断 |

逐盒状态属于事件；不在心跳或定时器中重复发送旧结果。Manager 通过 `/k1muse/task/ocr` 发布保留记录摘要（String JSON，Reliable/Volatile/KeepLast(1)），`web_operator` 将其写入 `web/state` 中 `operation_result.ocr` 的独立字段；进入页面时沿原有显式状态查询补充保留记录，不增加 OCR 专用轮询、确认弹窗或图像推流。OCR 摘要不覆盖 `operation_result.status` 或 `error`，不占用或结束原业务操作槽。

### 3.3 文本比对与诊断

药品目录中每个药品可配置可选的 `ocr_keywords`，加载时生成 OCR 比较表；登记时只传目标规范药名和关键词，不逐帧读取目录文件，也不向 LLM 注入目录。目录字段和网页编辑规则见[药品目录规范](drug_catalog.md)。

- 匹配前对识别原文执行有限规范化：将全角 ASCII 折叠为半角并去除空白字符；不进行拼写纠错、模糊匹配或第二次模型调用。原文 `raw_text` 和 `rec_score` 始终保留，展示和比对分别使用原文和规范化文本。
- 文本包含指定关键词即视为命中；一行命中即可提前结束本次识别，因此本次已处理文字可能不足以排查整盒全部文字，不能宣称检查了所有冲突。
- 在 `on_ocr()` 中，对完成且无错误的文本遍历目录条目；若某个词属于当前预期药品的关键词表，则不再用该共享词推断为另一种药品，避免共同剂型/成分词被误判为文字冲突。多个剂型共享同一关键词时，该词可确认预期药品，不把共享词映射成多个目录条目而误算冲突。
- 诊断状态为：`matched`（命中预期药名）、`suspected_mismatch`（可靠读到另一种已知药名）、`text_conflict`（观察到多个不同药名）、`unconfirmed`（仅有商标/介绍、空文本或未命中）和 `unavailable`（OCR 不可用或错误）；`waiting_image`、`queued`、`running` 保留为等待/处理状态。确认仅表示指定词出现，不附加品牌、剂型或规格完整一致要求；任何诊断都不引发业务重试或停止。

### 3.4 补货药名确认与状态

补货配置、流程和库存规则见[平台回收补货规范](platform_restock.md)。OCR 在补货中的状态变化如下：

1. `restock_pick()` 设置 `RestockRun::confirm`：`expected_drug` 为 YOLO 映射或覆写得到的候选，`source` 初始为 `yolo_map` 或 `override`，并记录目标 ID、抓取 TCP 和候选药名。启用 OCR 时置 `pending=true`、`diagnosis=running`，调用 `observe_ocr()`；若请求仍在等待，则进入 `RestockOcrConfirm` 并设置 `observation_timeout_sec` 截止时间。
2. `on_ocr()` 只在 `status=completed` 或 `status=unavailable` 的终态更新与当前目标匹配的 `confirm`：
   - `diagnosis=matched` 且 `expected_drug` 已标定（存在盒型配置和同名可上架层）时，确认预期药名，`source=ocr_confirmed`；
   - 否则若本次可靠识别结果只命中一个已知药名、且该药已标定，则按该药名确认；若与预期相同记 `ocr_confirmed`，不同则记 `ocr_corrected`；
   - 其余情况（未确认、文字冲突、候选不可用、OCR 不可用或错误）保留 `expected_drug`，药名来源保持原 `yolo_map` 或 `override`。
3. `RestockOcrConfirm` 等待超时由 `restock_confirm_timeout()` 处理：清除 pending，记录 `diagnosis=timeout`，药名保持 `expected_drug` 和原来源，直接进入 `restock_plan_pick()` 继续抓取。
4. 确认后的 `r.drug` 在抓取完成时写入实际载位 `cargo_drugs[]`，后续同名库位选择、放置和库存结算均使用该药名。OCR 未启用时 `confirm.diagnosis` 为 `disabled`，不进入 `RestockOcrConfirm`。
5. `restock_status()` 输出 `identification_source`（初始来源 `yolo_map` 或 `override`）、`drug_source`（最终来源 `yolo_map`、`override`、`ocr_confirmed` 或 `ocr_corrected`）和 `ocr_confirmation` 对象：`enabled`、`diagnosis`、`target_id`、`expected_drug`、`confirmed_drug`、`source`。网页仓库管理页将这些字段显示为药名来源，例如“OCR确认”“OCR纠偏”“YOLO标签”或“配置覆写”。

补货 OCR 的确认/纠正只影响药名与库位选择；抓取动作是否成功、放置动作是否成功、载位状态和库存是否结算仍由原抓取/放置回执与库存规则决定。恢复策略不自动重试 OCR，也不因为 OCR 失败或超时而取消任务。

### 3.5 模型预处理与资源约束

交付 `config/ocr.yaml` 的 `det_model_path`、`rec_model_path`、`dictionary_path` 显式指向仓库内模型和字典，启动只读，不联网下载。模型须满足：

- 输入为外部 float32 NCHW，`[1, 3, H, W]`；静态维与配置一致或为动态维；每个模型恰有一个输入和一个输出。
- 检测输出为 float32 `[1, 1, H, W]`，不大于检测输入尺寸；识别输出为 float32 `[1, T, C]`，`0 < T <= 4096`，`C` 等于处理后字典长度。文件名中的 FP16 或量化标记不代表外部 I/O 类型。
- 字典读取时去除首行 BOM 和行尾 CR，拒绝空行；首项不是 `blank` 时前插 `blank`，末尾追加空格。worker 在准备阶段对 det/rec 各执行一次真实预热并检查输出 shape；无字或未开启输入时也预热 rec，避免正常帧首次编译。
- 检测按药盒 ROI 等比例缩放并填充到配置尺寸左上角；RGB 通道除以 255 后减 `[0.485, 0.456, 0.406]`、除 `[0.229, 0.224, 0.225]`，黑色 padding 同样归一化。保留 YOLO/非 YOLO 的填边语义，不将居中坐标当作原图坐标。
- 检测概率图经阈值、去 padding、3×3 膨胀和轮廓提取；按面积过滤并按面积取最多 `max_candidates` 个候选，计算最小旋转框和扩边，恢复为原图坐标。候选框按检测分数排序、做 AABB IoU NMS，最多保留 `max_text_lines` 行；候选数量限制发生在轮廓提取之后，不宣称整图工作成本恒定。
- 每个文字行按 ROI 透视裁切；高宽比大于 1.5 的竖行逆时针旋转 90°；等高缩放且宽度封顶 `rec_width`，以 127 填边并执行 `(u8 − 127.5) / 127.5`。识别逐行运行，CTC 贪心去除 blank 和相邻重复后拼接原始字符，分数为保留字符概率均值；`rec_output_logits=true` 时才计算所选类别的 softmax。`raw_text` 保留原文，匹配文本按第 3.3 节规范化。

OCR worker 固定在 CPU0 执行检测与识别；`OcrEngine` 的 ORT intra/inter 各 1、`ORT_SEQUENTIAL`、关闭 spinning，SpaceMIT EP 的 intra/inter 各 1、affinity 0、关闭共享 EP intra 池。启用 OCR 时 YOLO EP 使用 CPU1～3 三线程，OCR 与 YOLO 共享进程级 OpenCV 时 `cv::setNumThreads(1)`；K1 构建链接目标系统的 RVV OpenCV，文字行裁切沿用该库。OCR 模型准备、每盒推理和缓冲销毁都在同一个 OCR worker 中完成，不进入原业务 executor 或 YOLO 父准备链；无工作时条件等待，不轮询。OCR 组件准备失败时将已受理项记为不可用、释放图像并休眠，不向 AI 主入口传播为整组退出；原 YOLO 自身算法故障语义不被 OCR 改变。

## 4. 配置与参数

### 4.1 OCR 配置

`config/ocr.yaml`（节点名 `ocr_detector`）的关键参数：

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `det_model_path`、`rec_model_path`、`dictionary_path` | 代码默认空；交付配置显式填写 | 交付 `config/ocr.yaml` 指向 `config/models/ocr/` 下的检测/识别模型和字典；启动时只读，不联网下载 |
| `det_width`、`det_height` | 640×640 | 检测输入尺寸 |
| `rec_width`、`rec_height` | 320×48 | 识别输入尺寸 |
| `det_threshold` | 0.3 | 概率图阈值 |
| `box_threshold` | 0.6 | 文本框置信度阈值 |
| `unclip_ratio` | 2.0 | 文本框扩边比例 |
| `nms_threshold` | 0.5 | AABB IoU NMS 阈值 |
| `max_candidates` | 256 | 最大候选数，允许 1～4096 |
| `max_text_lines` | 32 | 最大识别行数，不得超过候选数 |
| `rec_output_logits` | false | 是否对识别输出计算 softmax；默认输出已为概率 |
| `observations_topic` | `/k1muse/perception/ocr/observations` | 观测结果话题 |

### 4.2 启动与目录参数

- 统一启动入口通过 `enable_ocr` 和 `ocr_params` 透传：`enable_ocr` 默认 `false`，`ocr_params` 默认指向感知包安装模板，现场配置通常显式传入 `config/ocr.yaml`。启用时同时配置 Manager 的 OCR 登记与 AI 进程中的可选 OCR 组件，保留现有原始图像输入，不另起 OCR 专用相机链。
- 仅在启用 OCR 的启动配置中采用 YOLO 三核（CPU1～3）/OCR 单核（CPU0）分配；关闭 OCR 时沿用原 YOLO 线程配置，运行中不动态借核。
- 补货 OCR 的等待上限来自补货任务 YAML 的 `limits.observation_timeout_sec`（当前交付配置为 5 s），不另设 OCR 专用超时字段。
- `config/drug_catalog.yaml` 中药品条目可包含 `ocr_keywords` 列表；未配置时补货以规范药名作为回退关键词，盘点/取药会形成关键词不可用诊断。关键词编辑和生效范围见[药品目录规范](drug_catalog.md)。

## 5. 验证状态与已知边界

- 当前源码已实现盘点/取药旁路 OCR、补货 `RestockOcrConfirm` 阶段、`drug_source` 与 `ocr_confirmation` 输出以及网页药名来源展示。OCR 组件是否加载不影响原 YOLO 和业务 READY 条件；补货阶段则在 `enable_ocr=true` 且请求进入等待时增加抓取前的有限等待。
- 已有验证覆盖静态图像/模型输入输出约束、关键词早退、任务登记、截图归属、结果字段和补货确认分支；真实识别效果受药盒字体、印刷质量、光照、角度、距离和遮挡影响，需要在目标药盒与抓取位条件下复测。OCR 命中和未命中都不能替代药品目录与业务准入校验。
- 当前生产路径使用原始 RGB 检测框 ROI 和文字行透视变换；整盒四角校正、整面透视变换和全图几何校正尚未纳入当前运行路径。离线 A/B 需要先证明斜放提升、正放无回退且误报不增加，才可能扩展。
- OCR 不提供多帧投票、模糊纠错、自动重拍、按盒重试、ReID 或单盒运行时计时清理。任务结束只退休未取得截图的登记；已排队图像仍可能使内存增长，属于明确的资源边界。
- 补货 OCR 在唯一识别到另一已标定药名时会改变药名和库位，因此现场应核对 OCR 关键词与药品目录的一致性、标定层覆盖、抓取前确认超时和回退来源；未确认或超时不能导致任务失败，也不能把未确认文字当作已确认药名。
