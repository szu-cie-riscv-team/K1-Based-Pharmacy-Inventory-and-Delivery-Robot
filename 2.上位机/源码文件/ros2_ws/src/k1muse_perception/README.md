# k1muse_perception

`k1muse_perception` 提供检测、跟踪、深度与空间目标转换、ArUco/二维码识读和可选 OCR。它只输出观测与核验结果，不直接控制底盘、机械臂或升降；业务选择、动作执行和许可由 `k1muse_manager` 决定。

## 节点与可执行程序

| 可执行程序/节点 | 文件 | 接口要点 |
| --- | --- | --- |
| `yolo_detector`（LifecycleNode） | `src/yolo_detector_node.cpp` | 订阅彩色图；发布 `/k1muse/perception/yolo/detections` 与 `/k1muse/perception/detections`；服务 `/k1muse/perception/yolo/control`（`prepare`）与 `/k1muse/perception/yolo/set_enabled` |
| `depth_fusion`（LifecycleNode） | `src/depth_fusion_node.cpp` | 订阅 `/k1muse/perception/detections`、对齐深度图与 `CameraInfo`、QR 深度请求；发布 `/k1muse/perception/detections_3d`、`/k1muse/perception/qr_depth/points`；服务 `/k1muse/perception/depth/control`（`set_mode`、`sample_restock`） |
| `target_transform` | `src/target_transform_node.cpp` | 订阅 `/k1muse/perception/detections_3d`；按时间戳 TF 转换到 `arm_base`，发布 `/k1muse/perception/arm_targets`，并可发布 `lift_stage_link` 到相机/机械臂基座的安装 TF |
| `cv_perception` | `src/cv_perception_node.cpp` | 订阅彩色图；按 `max_scan_hz` 发布 ArUco 标记 JSON 到 `/k1muse/perception/cv/observations`；服务 `/k1muse/perception/cv/set_enabled` |
| `ocr_detector`（节点） | `src/ocr_node.cpp` | 可选 OCR worker；服务 `/k1muse/perception/ocr/control`（`observe`、`end_task`、`enable`、`disable`）；发布 version=2 JSON 到 `/k1muse/perception/ocr/observations` |

## 检测与跟踪（YOLO + ByteTrack）

- 模型：`config/yolo.yaml` 指向四类药盒 INT8 模型（默认 `config/models/vision/med4/k1_320.q.onnx` + `labels.txt`，类别 `amoxilin/buluofen/jiujing/ganmaoling`），输出格式 `yolov8_dfl_9outputs`（三个 stride 分支：DFL×64、4 类概率、score sum）。
- 预处理：RGB8 图像缩放并 letterbox 到 `input_width×input_height`，支持 K1 RVV 张量打包（`rvv_image_pack.hpp` / `yolo_preprocess.cpp`）；后处理 DFL 解码、置信度过滤、NMS 与类别映射在 `yolo_postprocess.cpp`。
- 跟踪：可选 ByteTrack（`byte_tracker.cpp` + `src/bytetrack/`），阈值 `tracker.track_threshold`、`tracker.new_track_threshold`、`tracker.match_threshold`、`tracker.lost_buffer_frames`；只输出匹配到的真实检测框，不用预测框作为抓取深度来源。
- 推理线程与生命周期：`yolo_detector` 由 Manager 通过 `prepare` 请求触发 `configure`/`activate`，按任务启停；启用 OCR 时由 `ai_inference` 覆盖 EP 线程为 3、CPU1-3。
- 向 OCR 提交同帧图像：`YoloDetectorNode::publish_detections()` 在发布业务检测后调用 `OcrNode::try_submit()`，只保存图像引用与同帧框，不在检测回调中做 OCR 计算。
- 参数（`config/yolo.yaml`）：`image_topic`、`detections_topic`、`perception_detections_topic`、`model_path`、`labels_path`、`output_format`、`input_*`、`confidence_threshold`、`nms_iou_threshold`、`max_detections`、ORT/EP 线程与亲和性、`enable_perf_stats`。

## 深度融合与空间目标

- 同步策略：按源时间戳将 YOLO 2D 检测与相机对齐深度帧配对（有限队列 `sync_queue_size`），输出 `Detection3DArray`；支持 `algorithm: roi_median | center_mean | yolo_weighted`（`depth_center_mean.cpp`、`depth_yolo_weighted.cpp`、`depth_estimate` 相关实现）。
- 深度有效区间：`min_depth_m`、`max_depth_m`、`min_valid_count`、`center_window_size`；深度模式 `input_mode: off|marker|both` 由 `/k1muse/perception/depth/control` 的 `set_mode` 控制，同时更新 RealSense `align_depth.enable`。
- `sample_restock` 操作（`depth_restock.cpp`）：面向补货的一次性局部深度采样。请求字段含 `purpose`（`platform`、`shelf_slot`、`shelf_confirm`）、`after_stamp_ns`、`work_from_optical`、`bounds_m`、`support_y_m` 等；返回 `state`（台面 `present/empty/unknown`，货架 `usable/no_slot/unknown`，确认 `confirmed/unknown`）及 `x_m` 等待选信息。
- `target_transform` 使用源时间戳 TF：默认发布 `lift_stage_link -> front_camera_link`（`camera_mount_xyz/rpy`）与 `lift_stage_link -> arm_base`（`arm_mount_xyz/rpy`），并把 `detections_3d` 中所有位姿转换到 `arm_base`；需要上游提供 `lift_stage_link` 与 `front_camera_link` 的 TF。

## ArUco / 二维码（CV）

- `cv_perception` 使用 `DICT_4X4_50` 检测 ArUco 标记，输出标记 ID 与角点像素，附带源图时间戳/尺寸与错误字段；支持 `max_frame_age_ms` 过滤、`max_scan_hz` 限速、`cpu_core`（仅允许 CPU4/5）绑定，单执行器单线程完成解码。
- 默认禁用订阅，由 Manager 在业务边界通过 `/k1muse/perception/cv/set_enabled` 开启/关闭。
- `qr_reader.cpp` / `cv_perception.cpp` 包含标记与二维码几何读取实现。

## OCR（PP-OCRv6）

- 配置：`config/ocr.yaml` 默认模型 `config/models/ocr/PP-OCRv6_tiny_det_640x640.fp16.onnx`、`PP-OCRv6_tiny_rec_48x320.dynq.onnx`、字典 `ppocrv6_tiny_dict.txt`；输入要求外部 float32 NCHW，输出 float32；阈值 `det_threshold/box_threshold/unclip_ratio/nms_threshold`、预算 `max_candidates/max_text_lines`。
- 独占 worker：`OcrNode` 在 CPU0 单线程运行 det/rec（EP 1/1、ORT 1/1、关闭共享池），模型准备独立于 YOLO/Manager READY；准备失败只标记 OCR 不可用，不退出共享 AI 进程。
- 工作流：`observe` 携带 `task_id/mode/shelf_id/layer/attempt/expected_drug/target_ids`（补货额外含 `after_stamp_ns`）与 `keywords`；`try_submit()` 将同帧图像/框关联到等待项；worker 按登记顺序处理，det 检测文字行→透视裁行→rec 逐行识别，命中任一关键词即提前结束；结果以 JSON version=2 发布（含 `raw_text`、`polygon`、`rec_score`、`matched_keyword`、状态与错误等）。
- 补货确认：补货观察可携带预期药名的关键词（`ocr_node.cpp` 校验允许 restock 带关键词），Manager 在 `task_manager_ocr.cpp` 中按目录关键词生成 `matched/suspected_mismatch/text_conflict/unconfirmed/unavailable` 诊断；补货抓取前用该结果确认或纠正药名（详见 `k1muse_manager` README）。
- 启用方式：launch 参数 `enable_ocr:=true ocr_params:=config/ocr.yaml`；默认关闭。启用时 YOLO 使用 CPU1-3 三线程，OCR 使用 CPU0。

## 配置与资源

| 配置 | 主要参数 |
| --- | --- |
| `config/yolo.yaml` | 模型/标签相对路径、输入尺寸与归一化、置信度/NMS、ByteTrack、EP/ORT 线程 |
| `config/depth.yaml` | 话题名、深度算法、窗口/有效点数/量程、同步队列 |
| `config/target_transform.yaml` | 输入/输出话题、目标帧、安装平移/旋转 |
| `config/cv.yaml` | CV 话题、CPU 核、最大扫描频率、源帧最大年龄 |
| `config/ocr.yaml` | OCR 模型/字典相对路径、输入尺寸、检测/识别阈值与预算、输出话题 |

## 构建、依赖与归属

- 标准包依赖：`rclcpp`、`rclcpp_lifecycle`、`sensor_msgs`、`vision_msgs`、`geometry_msgs`、`tf2`/`tf2_ros`、OpenCV、`nlohmann_json`；K1 目标构建还依赖 `/opt/opencv-spacemit`（RVV OpenCV）、ONNX Runtime 与 SpaceMIT EP，YOLO/OCR 可执行程序在缺少运行时库时按 CMake 提示不构建或在目标机必需。
- `k1muse_perception_ocr_text` 为头文件库（OCR 文本规范化，Manager 也引用）。
- 第三方归属与许可证：
  - ByteTrack：`TRACKER_ATTRIBUTION.md`、`LICENSES/ByteTrack-MIT.txt`；
  - 深度空间权重：`DEPTH_ATTRIBUTION.md`、`LICENSES/GPL-3.0.txt`；
  - PP-OCR 几何/CTC 适配与 RVV 图像打包：`OCR_ATTRIBUTION.md`、`LICENSES/Apache-2.0.txt`。
- 测试：`test_yolo_preprocess`、`test_yolo_postprocess`、`test_byte_tracker`、`test_qr`、`test_depth_estimation`、`test_depth_fusion_node`、`test_depth_restock`、`test_target_transform` 及相关 launch/startup pytest 用例。
