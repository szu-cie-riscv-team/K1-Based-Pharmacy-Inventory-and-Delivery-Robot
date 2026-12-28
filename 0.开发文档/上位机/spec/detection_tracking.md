# YOLO 检测与 ByteTrack 契约

## 概述

本模块在 K1 上执行 YOLO 药盒检测，并可选地使用 ByteTrack 进行多目标跟踪，输出带源时间戳的二维检测框与跟踪 ID。预处理已直接在源码中把 RGB 图像等比缩放并写入补边图；K1 的 RVV 张量打包已接入源码。算法异常会触发检测组停止与失败通知，真实消费者的交叉构建已通过，模型异常注入尚未执行。

设计说明见[感知模块](../design/modules/perception.md)，验证与问题分析见[感知与延迟分析](../design/reviews/感知与延迟分析.md)。本文不定义 Manager 的锁定与运动状态机。源码位置均相对上位机源码根目录（`2.上位机/源码文件/`）。

## 1. 实现结构与关键调用

以下文件位于 `ros2_ws/src/k1muse_perception/`，头文件位于 `include/k1muse_perception/`。

| 文件/关键函数 | 职责及后续调用 |
| --- | --- |
| `src/yolo_detector_node.cpp`：`prepare` / `on_configure` / `on_activate` | 在 Manager 准备许可后加载、预热并激活发布端；此时不订阅图像 |
| 同文件：`set_enabled_callback` / `open_input` / `disable_inference` / `stop_group` | 取得 vision 许可后打开输入；停止时撤销订阅、清除轨迹并交还原许可，不等待 OCR |
| 同文件：`image_callback` → `publish_detections` | RGB 共享 → 引擎推理 → 填入源 header → 发布 raw → 跟踪 → 发布业务检测 → 可选的 OCR 同帧图与框关联 |
| `src/yolo_engine.cpp`：`configure` / `infer` / `infer_with_timing`、`Impl::run` / `postprocess` | 校验模型、标签、形状与 EP，执行预热；完成预处理 → 同步 `Session.Run` → 选定解码与框构造 |
| `src/yolo_preprocess.cpp`：`preprocess_rgb8` | 等比缩放并直接写入 letterbox 有效区域，复用补边图与 float32 NCHW 张量 |
| `src/yolo_postprocess.cpp`：`decode_yolov8_*` → `make_detections` | 解码、逆 letterbox、裁剪、按分数降序执行同类 NMS，限制 `max_detections` |
| `src/byte_tracker.cpp`：`configure` / `update` / `clear`、`Impl::limit_lost_tracks` | 按类别调用 vendor 核心，映射实测索引与 ID，执行共享容量裁剪与会话清理 |
| `src/bytetrack/` 及对应 include 子目录 | `BYTETracker::update` → `STrack` 预测/更新 → IoU/LAPJV 关联；使用固定来源的核心实现 |

正常入口为 `k1muse_bringup/launch/ai.launch.py` 启动的固定 AI 进程，统一取送通过该入口启动。独立 `yolo.launch.py` 只创建控制节点，**不会自动 configure/activate**。YOLO 必须先由 Manager 准备，直接执行 Lifecycle configure 会被拒绝；configure 失败不进入 ready；activate 只激活发布者，此时推理仍然关闭。

## 2. 接口、模型与启停

| 接口 | 数据与行为 |
| --- | --- |
| RGB 输入 `/k1muse/front_camera/color/image_raw` | 仅支持 `rgb8`；`SensorDataQoS`/`KeepLast(1)`，仅在推理启用后订阅 |
| raw 输出 `/k1muse/perception/yolo/detections` | `Detection2DArray`，原始合格框，id 为空，用于调试 |
| 业务输出 `/k1muse/perception/detections` | 同一消息类型；跟踪开启时只包含实测确认的轨迹，跟踪关闭时以帧内十进制序号填充 id |
| 控制服务 `/k1muse/perception/yolo/control` | `Control`；Manager 的 prepare 携带 `work_id`，完成后沿既有 inference/control release 报告 |
| 启停服务 `/k1muse/perception/yolo/set_enabled` | `SetBool`；true 先申请 vision 许可再打开输入，false 停止输入与轨迹并协调组释放，不能把请求已发出当作完成 |

两个输出均为 Reliable/Volatile/KeepLast(1)。数组与每个检测保留同一 RGB 源 header，框坐标为完整原图像素，`theta=0`；二维消息中的单位四元数只是字段默认值，不提供物体姿态。

- 成功推理即使没有检测框，也发布两个空数组；推理失败、禁用或不支持图像编码时不发布该帧，不重发旧结果。正常停用保留模型；cleanup、shutdown 或错误会释放 ROS 与引擎资源。
- 图像回调中的算法 `std::exception` 会把 ready 置为 false、关闭本地输入，并通过原 `stop_group` 停止 YOLO、释放失败许可；OCR 截图仍由旁路 worker 自然处理。不吞掉异常继续发布，不退回无 tracker 模式，也不直接退出共享 AI 进程；关闭回执未决时仍保留许可。
- 真实失败 release 到 Manager 后会定向结束活动取药，不只是等待视觉帧自然过期；失败快照先于观测清理。失去许可或停止回执未决时，不假定可以启动另一模型；更完整的许可实现随推理资源模块校准。

### 2.1 模型与预处理

`config/yolo.yaml` 当前使用四类真实药品模型 `config/models/vision/med4/k1_320.q.onnx`（XSlim INT8 QDQ，float32 I/O）与同目录 `labels.txt`（类别 `amoxilin`、`buluofen`、`jiujing`、`ganmaoling`）。输入为 320×320 float32 RGB NCHW，补边值 114，归一化比例 `1/255`，`input_width`/`input_height` 仅支持 320 或 416 的正方形。

- 置信度阈值 `confidence_threshold` 当前配置为 0.1（节点缺省 0.25），NMS 阈值 0.45，`max_detections=100`；输出格式为 `yolov8_dfl_9outputs`。
- letterbox 缩放比例为 `min(目标宽/源宽, 目标高/源高)`，缩放后尺寸取整，`left/top` 取剩余补边的一半向下取整；逆映射复用该帧的 `scale/left/top`，不另行猜测舍入。
- 文件名或量化后缀不决定解码方式。`yolov8_dfl_9outputs` 对应三个 stride 8/16/32 分支，每组 float32 NCHW 包含 64 个 DFL 通道、labels 数量的类别概率与 1 个 score-sum；16 bins 使用稳定 softmax 求每侧期望，score-sum 只用于快速排除，不乘以类别分数。`yolov8_raw_1x84xn` 对应 float32 `[1, 84, N]`，只接受 80 类标签。
- 引擎配置校验输入/输出数量与形状、标签数量、EP 注册，并执行一次预热；不会加载不兼容模型后猜测 schema。
- 当前部署的不是旧单类 `red_box` 模型。旧模型不在本交付包内；如需回退，必须另写专用 YOLO YAML，把 `model_path` 与 `labels_path` 指向旧模型文件，同时恢复业务配置中 `fetch.class_id` 与 `restock.yolo_drug_map` 的 `red_box` 键。模型文件与标签需要成套部署，换模型须重启或重新准备，不支持热切换算法。

### 2.2 线程与性能统计配置

- 节点缺省：ORT intra/inter 线程均为 1，EP intra 为 4、EP inter 为 1，EP affinity 为 `0;1;2;3`。
- 当前 `config/yolo.yaml` 设置 EP intra 为 3、affinity 为 `1;2;3`；组合 AI 启用 OCR 时，`ai_inference` 启动参数也会覆盖为 EP intra=3、affinity=`1;2;3`，CPU 0 用于 OCR。该设置不修改现场 YOLO 文件，也不增加运行中自动切核或模型重建调度。参数模板、节点/引擎缺省与本地运行 YAML 需要保持一致，实际生效的覆盖文件须同步后重启。
- 上述配置只决定 EP 计算线程；ByteTrack 随调用 executor 线程执行，不保证固定在 CPU 0～3。
- 性能统计：源码缺省 `enable_perf_stats=false`，项目 `config/yolo.yaml` 为 `true`；独立 `yolo.launch` 的 `enable_perf_stats` 默认 `false` 会覆盖 YAML，组合 AI 则直接读取 `yolo_params`。
- `use_tracker:=auto|true|false` 是独立 launch 参数；组合 AI 的开关修改 `yolo_params` 文件。
- 上述 EP 线程与亲和性配置的性能尚未在板端连续取送中完成验证；参数模板、节点缺省和现场 YAML 需要同步后重启。

## 3. 跟踪身份与容量

跟踪采用 FoundationVision/ByteTrack 固定 commit `d1bf0191adff59bc8fcfeaa0b33d3d1642552a99` 的 `deploy/ncnn/cpp` 实现。保留固定帧步 XYAH Kalman、IoU/LAPJV 全局分配、高低分两阶段关联、未确认轨迹和 Lost 重激活，不包含 ReID。MIT 与 LAPJV 来源说明随包保留于 `TRACKER_ATTRIBUTION.md` 与 `LICENSES/`。

- 默认 `use_tracker=true`。节点缺省的高分/新建阈值均为 0.4，当前 `config/yolo.yaml` 显式设为 0.1；第一关联最大 IoU **代价**为 0.8，后两次为 0.5/0.7。
- 检测器按配置的 `confidence_threshold` 丢弃低分框（当前配置为 0.1），tracker 不能找回这些框；低分框可以延续 Tracked，但不新建轨迹、不恢复 Lost。Lost 恢复走高分关联。除会话首图可立即激活外，新轨迹通常需要后续关联确认。
- 业务框、类别、分数与顺序均来自当帧检测，不输出平滑框或无实测的预测。ID 由进程内计数器产生，清除轨迹不回绕，重启不保证全局唯一；关闭 tracker 时业务 ID 带 `frame/` 前缀，`stamp+id` 仅能用于同帧配对。
- 重复或迟到的源时间戳不推进预测，业务发布空数组；frame 或图像尺寸改变、YOLO 正常停止时清除关联。
- Lost 以 30 个成功检测的源帧计数（空检测也推进），不是相机帧、墙钟秒数或 Manager 的 2 秒换 ID。每类核心对齐会话帧号，共享的 Tracked+Lost 最多 `max_detections` 条；匹配后先逐出最老的 Lost，Removed 只保留上一批次。
- 源码对构造匹配索引和 LAPJV 内存作了适配，保留实测索引、RAII 与无界历史修正；容量逐出会失去该轨道的恢复能力，不能宣称与未裁剪上游完全等价。旧的 `tracker.iou_threshold` 与 `max_age_sec` 不再调控本版本。

盘点消费者复用实测二维框，按沿架位置关联并在两端空间区间内结算；Tracker ID 仍供文字核验登记。关闭 tracker 时的帧内编号带 `frame/` 前缀，盘点沿原行为提示启用 tracker，见[盘点契约](survey.md)。

## 4. 性能计时与失败范围

时长使用 `steady_clock`，源龄使用 ROS 当前时间减去原 header 时间；统计只在开关启用时运行，约每 5 秒由处理帧触发一次，没有独立的统计定时器。

| 字段 | 精确范围 |
| --- | --- |
| `pre` | resize、letterbox、RGB → float NCHW |
| `infer` | ORT 输入包装、输出调用准备与同步 `Session.Run` |
| `post` | 输出张量检查与解码、逆映射、NMS 及 `Detection2D` 构造；不含源 header、tracker 与发布 |
| `process` / `track` / `total` | 前三项之和 / ByteTrack 与适配调用 / `process+track`；`total_max` 为同帧总和的最大值 |
| `callback` | enable 使能判断与编码检查之后，到最终业务 publish 返回；包含 bridge、OCR 提交、header 与两次发布，不含后续统计/日志、局部析构或 DDS 送达 |
| `input_age` / `output_age` | 回调开始时、业务 publish 返回时距源 header 的累计年龄；分别给出均值与最大值，不能当作硬件曝光的精确延迟 |
| `frames` / `failed` / `FPS` | 成功帧包含发布空业务数组的帧；`failed` 只统计引擎返回失败；`FPS=成功帧数/实际窗口秒数`，不是 `1000/total` |

均值只累加成功帧，`age_samples` 只包含输入与输出年龄均有效且非负的成功帧；持续引擎失败时均值为 N/A、FPS 为 0。非 `rgb8` 输入、bridge 异常以及未捕获的 tracker 异常不计入普通引擎 `failed`，因此不能由 `failed=0` 推断没有丢帧或没有其他异常。断流不会产生周期报告；下一次窗口会包含断流时间，正常关闭可以输出非空的 partial 尾窗，强制退出不保证尾窗。CPU 百分比、DDS 下游送达与完整帧龄需另行测量；不同帧的均值不能相减推导某段精确延迟。

## 5. K1 RVV 张量打包

改动位于 `src/yolo_preprocess.cpp::preprocess_rgb8` 的 RGB8 → float32 NCHW 段。等比缩放、居中补边、归一化比例与逆映射仍沿用第 2 节，输入与输出继续复用现有缓冲。设计与依据见[K1 视觉 RVV 优化设计](../design/reviews/K1视觉RVV优化设计.md)。

1. YOLO 与 OCR 在感知包内共用 `rvv_image_pack.hpp` 的 `pack_u8c3_to_f32_planes_rvv`，归属与许可见包内 `OCR_ATTRIBUTION.md`。
2. K1 交叉构建只对 YOLO 的 `yolo_preprocess.cpp` 单元启用 `-march=rv64gcv_zba_zbb_zbc_zbs`。在 `__riscv_vector` 构建中，按行把补边后的 RGB8 写入同一张量的 R/G/B 三个平面；源行通过 `Mat::ptr(y)` 获取，`swap_rb=false`，输入比例 1，均值 0，每通道输出比例为 `normalize_scale`。向量内核处理余数，补边像素按同一公式转换；其他构建保留标量循环。
3. 选择在编译期完成，并直接调用现有函数。沿用现有配置、校验、执行器与计时，优化只替换行打包；后续的灰边直填及其他内核另由实测决定。

验证方式：使用同一图像核对补边图、几何元数据与 NCHW 张量逐元素一致，覆盖 320/416、横竖图、奇数尺寸、带行跨度的输入以及非默认补边值与归一化比例；再用现有 YOLO 消费者回放，核对框、类别与分数。YOLO 预处理在组合 AI 的回调线程执行，正式启动的亲和范围为 CPU 4～7；板端 A/B 对照在同一核范围内进行，固定测试帧、OpenCV 与优化级别，比较打包与 `pre` 的 p50/p95，并沿实际绑核抽测 OCR 并发。只有完整 `pre` 的收益超过重复测量波动，且并发下 YOLO 延迟未出现可观察回退，才采用 RVV 实现。

## 6. 验证状态与已知边界

- 当前源码的 RVV 版本已通过主机预处理单测和 K1 张量逐位对照。组合 AI 在隔离回放中输出与标量版相同的框、类别与分数，OCR 并发时未观察到回退；现场加载与连续取送仍待确认。
- ByteTrack 编译告警清理后，主机 11 项回归与 K1 感知包构建通过。现有测试入口包括感知包内的 `preprocess`、`postprocess`、`byte_tracker`、`yolo_launch` 与 `yolo_perf`；`yolo_perf` 依赖实际推理 runtime。
- 算法异常组停止与失败通知已接入，真实消费者的交叉构建通过；模型异常注入尚未运行，因此异常路径的端到端行为仍需验证。
- 既有验证记录见[感知与延迟分析](../design/reviews/感知与延迟分析.md)。
