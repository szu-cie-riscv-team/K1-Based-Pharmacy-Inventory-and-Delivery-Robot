# 感知、目标跟踪、深度与坐标设计

感知模块只输出观测结果，不决定业务目标、底盘运动或抓取动作。相机取流归 RealSense 驱动，YOLO、ByteTrack、深度融合、坐标变换与二维标记识别按职责分工，由 TaskManager 依据观测完成目标选择、导航对齐、抓取编排和盘点计数。接口见 [ArUco Spec](../../spec/aruco.md)、[检测与跟踪 Spec](../../spec/detection_tracking.md)、[深度与 TF Spec](../../spec/depth_tf.md)，资源与延迟分析见[感知与延迟分析](../reviews/感知与延迟分析.md)，盘点实物闭环范围见[盘点实现与验证](../reviews/盘点实现与验证.md)。

## 1. 目标与范围

- 业务感知输出包括 YOLO 目标检测与 ByteTrack 跟踪、对齐深度融合、`arm_base` 空间目标、二维 ArUco 标记观测及可选的文字识别（OCR）核验。
- TaskManager 是业务目标、导航 Goal、机械臂与升降动作的唯一编排者，不订阅原始图像，也不在管理器内运行检测模型。
- 感知结果分为调试观测与业务观测：调试通道保留原始检测框；业务通道只包含当帧实测支持的确认轨迹，Lost 预测不能冒充可采样深度的抓取框。
- 感知不承担相机采集、不复制图像订阅，也不为跟踪器、OCR 或标记识别新建独立节点或常驻工作线程；各算法沿用既有进程与许可边界。

## 2. 数据流与接口

```text
RGB → YOLO 预处理/推理/后处理 → 原始检测（调试）
                         → 同回调 ByteTrack → 业务二维观测 ─┬→ Manager 筛选/锁定
对齐深度 + 对齐 CameraInfo ────────────────→ depth_fusion → 相机三维点
                                                       → target_transform → arm_base 目标 → Manager
RGB → 既有 cv_perception → ArUco 二维标记 → Manager 身份匹配
                     → Manager 的标记深度请求 → 既有深度融合节点独立点 → Manager 横移/复看
```

- YOLO 在 `ai_inference` 固定组合进程的单执行器回调中同步执行，ByteTrack 是随后的一次函数调用；执行提供器（EP）另有推理线程。`depth_fusion`、`target_transform` 和 CV 为已有独立进程，不为跟踪器另拆节点、图像订阅或工作线程。
- 两个二维输出均保留原图 `header` 与像素坐标，供下游按源时间戳配对；三维输出保留源时间戳、目标 ID 和类别，过滤无效目标后不重排 ID。Manager 按这些字段配对，不按数组下标假定对应关系。
- `header` 表示驱动源时刻，不由下游改写为发布时刻。RGB 订阅采用 `KeepLast(1)`；深度融合节点在有深度需求时保留有限的源帧引用，按二维源时间戳匹配最近深度。
- YOLO 与标记结果独立发布，Manager 按停稳屏障和源帧龄筛选。默认原生深度为 640×360@15 帧/秒，按任务阶段启用深度对齐。

## 3. 检测、跟踪与深度算法

### 3.1 YOLO 检测

- 使用本地 SpaceMIT EP 与明确的模型输出模式；预处理执行 letterbox 并恢复到原图像素坐标，随后按类别执行非极大值抑制（NMS）。
- 当前模型为 320×320 真实药品四类检测模型，路径为 `config/models/vision/med4/k1_320.q.onnx`，标签文件为 `config/models/vision/med4/labels.txt`，参数见 `config/yolo.yaml`。模型为 XSlim INT8 QDQ 板端格式，输入输出采用 float32；类别包括 `amoxilin`、`buluofen`、`jiujing`、`ganmaoling`。
- 检测标签作为取药仓库配置中 `class_id` 与补货配置中 `yolo_drug_map` 的匹配键；规范药名仍由仓库配置和药品目录给出。

### 3.2 ByteTrack 跟踪

- 采用固定版本的 C++ ByteTrack 实现，包含 XYAH 状态 Kalman 滤波、IoU 与 LAPJV 两阶段关联以及 Lost 轨迹重激活，不引入重识别（ReID）。算法来源与许可在[检测与跟踪 Spec](../../spec/detection_tracking.md)中固定。
- 类别隔离、共享容量限制与当帧实测框输出为本项目的接入适配，不将成熟算法本身表述为原创。默认开启；`tracker.lost_buffer_frames` 为 30 个检测帧缓存。
- 首个合格 ID 的任务锁定、超过 2 秒才考虑切换 ID 等业务规则属于 Manager，不等同于跟踪器内部缓存。跟踪器不输出预测框作为业务抓取深度依据。

### 3.3 深度估计

- 默认算法为 `config/depth.yaml` 中的 `roi_median`：在检测框中心宽、高各 50% 的区域内均匀采样，最多 21×21 个点（最多 441 点）；量程 0.1～2.0 m 内有效值取中位数，并沿检测框中心射线投影。有效点数少于 3 时视为无有效深度。
- 该方案用于缓解 5×5 局部空洞和少量离群点，不执行整图填洞、跨帧补值或历史深度回填，不能修复近距整目标失深。ArUco 标记仍沿用原 5×5 均值窗口（`center_window_size: 5`）。
- 原有全框加权算法保留为可选配置，默认不增加全感兴趣区域（ROI）排序成本；算法来源、精度边界和配置项归[深度与 TF Spec](../../spec/depth_tf.md)。

## 4. 二维标记、空间坐标与任务边界

- CV 仅处理 RGB 图像、提供二维边界，单核限频运行；不执行 PnP、法线估计或药名识别。当前在该路径输出 ArUco 标记 ID 与四角，Manager 通过仓库映射确定货架、层与左右侧，不同时运行两套码识别。
- 左标记起始定位由 Manager 请求既有深度融合节点计算标记中心深度；独立深度点回传后，复用局部底盘控制完成横移与停车复看，后续二维观测继续限定统计边界。该深度点不进入药盒抓取链。
- 相机与机械臂均安装在升降台上，二者相对变换为刚性关系，可直接完成 optical 到 `arm_base` 的坐标变换。当前未实现 `base_link` 到升降台的动态 TF；不为此增加额外节点或变换树，也不将离地层高并入相对目标坐标。
- 取送任务可通过 `qr.no_qr` 配置为无码模式，盘点仍依赖边界标记；[盘点模块](survey_inventory.md)按药盒沿架位置与双侧深度形成的空间区间结算，不以标记过线作为底盘启停条件。
- 双侧标记识别、同源深度与盘点 A/1 三盒实物闭环已验证，具体场景和样本条件见[盘点实现与验证](../reviews/盘点实现与验证.md)；检测性能与现场条件见[感知与延迟分析](../reviews/感知与延迟分析.md)。

## 5. 时间、资源与演进依据

- 诊断口径使用现有 `pre/infer/post/track/total/callback` 分段与源帧龄，用于区分计算、排队与传输耗时，不以端到端总时延直接归因于跟踪器。短时实测中跟踪器约 0.20～0.22 ms，不能据此认定其为主要延迟来源；观测到约 347～398 ms 的时延已位于 YOLO 入口之前。
- 保持同节点 ByteTrack；只有当跟踪器导致总计算超过项目约定的 100 ms 或明显损害观测新鲜度时，才评估轻量替代或拆分方案。上游平台或 V100 的公开成绩不视为 K1 的性能保证。
- 成熟实现的来源、适配范围与许可在对应 Spec 中记录。项目贡献主要是轻量接入、跨帧业务身份、同源深度与坐标契约、按阶段启停计算以及既有诊断能力。无语音取药与云端、规则意图已按各自链路验证；多盒遮挡下的 ID 保持、单核双码移动识读、外参绝对误差以及最新控制修复仍需分别验证。

## 6. 文字核验旁路 OCR 与补货药名确认

- OCR 默认关闭，可通过启动参数 `enable_ocr:=true` 启用，模型与阈值由 `config/ocr.yaml` 提供，模型路径为 `config/models/ocr/PP-OCRv6_tiny_det_640x640.fp16.onnx`、`config/models/ocr/PP-OCRv6_tiny_rec_48x320.dynq.onnx`，字典为 `config/models/ocr/ppocrv6_tiny_dict.txt`。
- OCR 在 YOLO 发布实测框后关联同一 RGB 源帧与感兴趣区域（ROI）；独立 worker 按目标顺序执行文本检测、行变换与识别，命中关键词时可提前结束。它复用原 RGB 订阅，K1 上使用 RISC-V 向量扩展（RVV）张量打包与 RVV OpenCV。
- 在盘点与取药任务中，OCR 结果只作为终端和网页诊断，不参与计数、库存、抓取或业务终态判断，也不改变原有推理许可、导航和动作准入。触发时机、分核安排与结果关联见 [文字核验设计](ocr_verification.md) 和 [OCR Spec](../../spec/ocr.md)。
- 补货场景使用同一 OCR worker 对已选药盒执行药名确认：选中目标后，Manager 以 YOLO 标签映射或配置覆写生成候选药名，登记 OCR 观察并进入 `RestockOcrConfirm` 阶段。观察请求携带 `mode=restock`、`expected_drug`、`target_id`、`after_stamp_ns` 以及药品目录中的 `ocr_keywords`；命中预期词可提前结束。
- OCR 终态处理规则如下：
  - 诊断结果为 `matched` 且预期药名具备标定库位时，按预期药名确认，来源记为 `ocr_confirmed`。
  - OCR 唯一识别到另一已标定药名时，以识别药名纠正，来源记为 `ocr_corrected`；识别结果与预期相同仍记为 `ocr_confirmed`。
  - 未确认、文字冲突、OCR 不可用或确认超时（`limits.observation_timeout_sec`）时，回退到 YOLO 标签或配置覆写给出的候选药名，不阻断抓取流程。
- 确认后的药名写入本次补货目标，抓取完成后登记到实际载位 `cargo_drugs_`，用于后续同名库位选择与放置。补货状态接口 `restock_status()` 新增 `drug_source`（`yolo_map`、`override`、`ocr_confirmed`、`ocr_corrected`）与 `ocr_confirmation`（`enabled`、`diagnosis`、`target_id`、`expected_drug`、`confirmed_drug`、`source`）字段，仓库管理页展示药名来源。
- OCR 启用、就绪、忙、完成或匹配均不成为原盘点/取送准备就绪、Active 准入、导航可用、语音恢复、计数、库存、机械动作或 Action 终态的条件；不新增单盒 OCR 时限、自动重试、重拍或阶段切换截断。OCR 的 RVV 优化设计见[K1视觉RVV优化设计](../reviews/K1视觉RVV优化设计.md)。

## 7. 验证状态与限制

ArUco 双侧标记识别、同源深度与盘点 A/1 三盒实物闭环已验证；取送单盒取送已取得 OCR 文字诊断，OCR 的 RVV 路径已在隔离板级测试中验证。补货药名确认、四类药盒联合场景、多盒遮挡下的轨迹 ID 稳定性、盘点一维位置计数的匹配距离以及外参绝对误差仍需按实车条件分别验证。软件检查与静态测试不替代真实相机、导航负载和现场标定条件下的验收。
