# 深度融合与目标 TF 契约

## 概述

深度融合节点把二维检测结果与同源深度图像配对，估计目标可见表面的代表点，并发布三维检测；目标变换节点再按观测源时间把相机坐标系中的点转换到机械臂基座坐标系 `arm_base`。本契约覆盖 YOLO 药盒检测与 ArUco 标记请求两条分支。ArUco 接口见[标记契约](aruco.md)，其双侧同源深度、分段移动与停稳复查已在盘点 A/1 实物闭环中验证；该结果不替代各关联业务的独立验证。

上游二维契约见[检测与跟踪](detection_tracking.md)，设计说明见[感知模块](../design/modules/perception.md)。本页涉及文件均位于 `ros2_ws/src/k1muse_perception/`。

## 1. 功能与范围

- 节点按 2D 检测的源时间戳匹配最近的深度帧，不再使用固定同步容差窗口。取送原生深度规格为 640×360@15，RGB 为 640×360@30；现场深度配置已移除旧的 30 ms 参数。
- 平台交付复用 `qr_depth` 请求与点通道，新增请求类别 `qr_delivery`；继续使用同源配对与标记深度算法，不增加相机订阅、估深度算法或平台模型。Manager 使用已有刚性外参把同源点转换到 `arm_base`，交付点不叠加抓取补偿或升降行程，详见[平台交付](delivery.md)。
- 深度输入端只接收对齐后的深度图像与对应 CameraInfo，不订阅 RGB，不把 YOLO 模型输入网格或未对齐的原始深度按尺寸比例映射到检测框。

## 2. 实现入口与调用

| 文件/关键函数 | 职责与下一步 |
| --- | --- |
| `src/depth_fusion_main.cpp` | 顺序执行 configure → activate，失败退出码为 1，使用单 executor；不依赖 DDS 生命周期事件触发启动 |
| `src/depth_fusion_node.cpp`：`on_configure` / `on_activate` / `stop_inputs` | 校验并选择算法；激活时订阅输入；停止时清除订阅、待配对请求、深度缓存、内参与 scratch |
| 同文件：`detections_callback` / `depth_callback` / `info_callback` → `reset_matching` / `match_nearest` | 源顺序或几何变化时清除同步状态；CameraInfo 单独缓存；配对后验证同网格、逐框估计深度并投影 |
| 同文件：`qr_callback` → `match_nearest` → `fuse` | 独立 QR 请求以最近源深度配对，复用估计与投影，输出独立的点数组 |
| `src/depth_image_view.cpp`：`make_depth_view` / `DepthImageView::at` | 不转换整幅图像，按 step、编码与端序读取深度 |
| `src/depth_geometry.cpp`：`make_depth_roi` / `valid_depth_calibration` / `project_depth` | 裁剪检测框、检查支持的内参、代表像素反投影 |
| `src/depth_center_mean.cpp`、`src/depth_yolo_weighted.cpp` | 与 `roi_median` 使用相同的小函数签名实现三种估计；估计失败不自动切换算法 |
| `src/target_transform_node.cpp`：构造、`targets_callback` → `transform_targets` | 只读取参数，可选发布静态安装 TF；按观测源时刻无等待查询 TF 并转换位置 |

## 3. 配对、深度估计与发布

### 3.1 输入模式与话题

统一启动入口把 depth 的 `input_mode` 设为 `off`，并把相机的 `align_depth.enable` 设为 `false`。TaskManager 通过现有 WebRequest 调用 `/k1muse/perception/depth/control`，`operation=set_mode`、`arguments={"mode":"off|marker|both"}`：

- `marker` 只订阅标记请求、深度与内参；
- `both` 还订阅 YOLO 检测框；
- `off` 清除配对状态并退订全部图像输入。

模式切换由 depth 节点调用相机参数服务开关整幅对齐，收到实际参数回执后才返回 accepted；切换只在视觉会话边界发生，不在每帧或每次端点求深度时执行。存在未决切换时不受理另一次切换。独立 `depth.launch` 默认仍为 `both`，统一启动入口显式设为 `off`；原算法与源时间戳契约不变。

业务二维消息到 `/k1muse/perception/detections_3d` 均使用 `vision_msgs` 检测数组，Reliable/Volatile/KeepLast(1)。深度与内参输入分别为 `/k1muse/front_camera/aligned_depth_to_color/image_raw` 与对应的 `camera_info`，使用 `SensorDataQoS`、`KeepLast(1)`。

### 3.2 同源配对与缓存

- YOLO 与标记各保留一个最新待配对请求，共用最多 `sync_queue_size`（默认 32）份深度帧引用。
- 以 2D 源时间戳为基准，从缓存中取时间最近的深度帧；等距时取前一张。若 2D 时间戳比最新缓存深度还新，则等待深度流到达或越过该时间戳，此时比较前后两张。
- 内参不可用时丢弃当前请求。现场 `config/camera_front.yaml` 的 `depth_module.depth_profile` 为 `640x360x15`；最近帧版本的深度配置省略 `sync_tolerance_sec`。
- CameraInfo 独立缓存。尺寸、frame、K、D 或 model 变化，以及输入时间倒退、frame 变化或深度尺寸/编码变化时，清除待配对请求与深度缓存。
- 视觉会话按需启用对齐。`align_depth.enable=true` 会使现有驱动走滤镜同步路径，实际输出与源时间以实测为准。

### 3.3 几何校验与深度范围

配对后必须存在合法 CameraInfo，深度宽高与之相同，深度与二维检测都位于其 optical frame。每个二维检测的 header 必须与数组 header 相同并且包含 results。ROI 按 floor/ceil 裁剪到完整图像范围，拒绝非有限、空或旋转框。

深度编码支持：16UC1 按 mm 转换为 m，32FC1 直接使用 m；支持带 padding 的 step 与不同端序。模板取 0.10～2.0 m 范围内的有限深度，至少需要 3 个样本（节点与算法配置的最小值缺省均为 0.10 m）。该范围是软件门限，不是相机精度保证。取送顶抓部署需要核对目标距离是否被 `min_depth_m` 排除，估算与处理见[抓取契约](grasp.md)；不改变同源配对规则，也不在失败时填入固定深度。

### 3.4 估计算法

| 算法 | 当前实现与限制 |
| --- | --- |
| `roi_median`（YOLO 默认） | 在原框中央宽高各 50% 区域裁剪到有效 ROI，均匀取最多 21×21 个不同像素；对有效值取中位数，偶数样本取中间两值均值，使用 `nth_element` 而非全排序，复用 `scratch.values`；沿框中心射线反投影。可缓解局部空洞与少量离群点，不能解决背景占优或整目标近距无深度 |
| `center_mean`（标记固定、YOLO 可选） | 框中心的奇数 5×5 窗口裁剪到 ROI 与图像，最多 25 个像素，对有效值取均值；中心本身可以无深度；不搜索窗口外、不去离群值，前后景混合会产生偏差 |
| `yolo_weighted` | 全 ROI 逐像素空间权重 → 加权直方图峰 → MAD/IQR 筛选与分位回退 → 截尾加权深度和对应代表像素；小样本使用中位分支，复用 scratch；背景占优时仍可能失败 |

零畸变反投影公式为：

`X = (u - cx) · Z / fx`，`Y = (v - cy) · Z / fy`，`Z = depth_m`。

支持空 D、空模型或 `plumb_bob` 的 4/5 项 D。存在非零畸变时只对代表像素调用 `undistortPoints`，不对整图去畸变；拒绝不支持的模型、裁剪或 binning 内参，不用猜测投影代替。输出是可见表面的代表点，深度为 optical Z，不是欧氏距离、药盒中心或 TCP。

### 3.5 发布与 QR 分支

- 3D 结果保留二维源 header、id 与 hypotheses，把代表点放在 `bbox.center` 以及每个 `hypothesis.pose.position`；orientation 为单位四元数，协方差与尺寸使用默认值，不表示测得的姿态或零误差。
- 逐框缺少深度时跳过该框，不做预测；完整处理但没有合格框时发布空数组。缺少内参或几何/布局不符时，本对不发布，警告按 5 秒节流。
- 没有新配对时不重发旧点。DEBUG pairing 日志在输入回调中输出计数、源时间戳与缓存容量，可区分“未配对”与“已配对但深度无效”。
- QR 分支的输入输出契约见[标记契约](aruco.md)。标记请求空数组用于撤销待配对请求；匹配后固定使用 `center_mean`，复用串行 scratch，结果沿独立话题发布。只有存在请求且取得最近深度时才执行逐框计算。

### 3.6 生命周期

节点只在 Active 状态订阅输入；deactivate、cleanup 或 shutdown 同时清除两路缓存与订阅，再次 activate 建立新会话。没有检测时仍接收深度以维护有界同步缓存，但不执行逐框估计；统一启动入口由 TaskManager 按视觉会话切换 `off`/`marker`/`both` 输入，节点保持 Active 不等于持续逐框计算。修改算法或配置需要重启，或执行 deactivate → cleanup → configure → activate；单独 activate 不会重新读取参数。

## 4. arm_base 转换与偏置所有权

`target_transform` 为普通节点，输入相机三维检测，输出 `/k1muse/perception/arm_targets`，两者均使用 Reliable/Volatile/KeepLast(1)。节点按原 header 时刻直接使用 `tf2::BufferCore` 做无等待查询；缺少 TF 或源时间非法时丢弃本次结果，不退回最新 TF，也不建立等待 TF 的重放队列。逐目标检查位置与 header，非法目标被过滤，其余保留 id、类别与源时间，仅把输出 frame 改为 `arm_base`。

默认静态安装边来自 `config/target_transform.yaml`，XYZ 单位为 m，RPY 单位为 rad：

| parent → child | XYZ / RPY | 解释 |
| --- | --- | --- |
| `lift_stage_link → front_camera_link` | `[0.140406, 0, 0]` / 全零 | 当前名义安装值，物理外参精度待标定 |
| `lift_stage_link → arm_base` | `[0.030406, 0, 0]` / 全零 | 已确认的前向偏置，当前没有 Z 偏置 |
| `front_camera_link → color_optical` | 由驱动发布 | 包含光学轴与传感器内部外参，不能只用手写轴交换代替 |

光学轴为 X 右、Y 下、Z 前；机器人与机械臂轴为 X 前、Y 左、Z 上。相机与机械臂约 0.11 m 的前向差还需要叠加驱动内部变换，不能把相机深度 25 cm 等同于 arm X 25 cm。转换只处理位置，orientation 与协方差被置为默认值，不是完整的姿态估计。

安装偏置只在 TF 中应用一次，发送 TCP 时不再扣减 0.030406；表面到 TCP 或接近偏置属于抓取计划，不放入 TF。系统不包含旧的 0.09375 m 机械臂 Z 偏置，也没有 `base_link → lift_stage_link` 的动态升降 TF；相机与机械臂共台的相对刚性链可以独立工作。

`publish_mount_tf=true` 时发布上述两条安装边；设为 `false` 时由外部唯一所有者提供，但驱动内部 TF 仍必须存在。`target_frame`、`stage`、`camera` 与安装参数均为启动只读，frame 名必须互异；不要与其他静态 TF 发布者重复。Manager 配置中的相机光心与旋转用于另一用途，与本文件不处于同一 frame，相关一致性待项归[系统架构审查与优化方向](../design/reviews/系统架构审查与优化方向.md)。测试矩阵的一致性与安装外参精度是两项不同结论，不能相互替代。

## 5. 配置与参数

- 深度输入模式：`off`、`marker`、`both`，由 `/k1muse/perception/depth/control` 在视觉会话边界切换；独立深度 launch 默认 `both`。
- 相机：`depth_module.depth_profile=640x360x15`；`align_depth.enable` 默认 `false`，由节点按模式切换并等待参数回执。
- 同步缓存：`sync_queue_size` 默认 32；最近帧配对不再使用 `sync_tolerance_sec`。
- 深度门限：`min_depth_m` 缺省 0.10 m，最大有效深度 2.0 m（模板默认），最少有效样本 3 个；算法按配置选择，不在失败时切换。
- 目标变换：`config/target_transform.yaml` 中的安装边与 `publish_mount_tf`；frame 与安装参数启动只读。
- 算法或参数修改需要重启或重新 configure；运行中不热切换。

## 6. 实现依据、开销与验证状态

- `roi_median` 借鉴 Luxonis 主机 ROI 空间计算示例中的框内量程过滤与统计模式，以及官方中位数选项；采用模式自行实现 C++ 有界采样，不复制 Python 节点，也不引入 DepthAI 依赖。不默认使用全框加权算法，以减少扫描、排序与参数。该算法不恢复真实三维形状或盒心；中央区域没有有效表面时不填固定值，也不使用旧帧。
- RealSense 官方深度调优说明指出目标应位于最小工作距离之外。软件下限 0.10 m 不保证物理有效；扩大采样只能缓解局部空洞，不能恢复近距整目标失深。最近源帧与默认估计路径的融合节点回归已通过，边缘标记和近距药盒深度仍需按整机指标复测。
- 加权统计来自 `mgonzs13/yolo_ros` 固定 revision（commit `eb11e81f7dbdb81c23a61d743ce0bac3cf9b07eb`），仅移植权重与深度统计并补充代表像素；不包含 mask、尺寸、姿态、TF 或 Python 节点。许可为 GPL-3.0-or-later，组合库与可执行文件保留该许可及原 Apache 通知，见包内 `DEPTH_ATTRIBUTION` 与 `LICENSES`；即使默认不使用加权算法，也不会因此声称二进制不包含它。
- 默认 ROI 估计每框最多 441 次读取，`nth_element` 平均复杂度为 `O(采样点数)`，复用约 3.5 KiB 的 double 缓冲；标记小窗口不变。没有新增图像订阅、点云、整图滤波或跨帧插值。加权算法近似 `O(ROI 像素数 log 像素数)`，同步存储随队列长度与深度图大小增长；32 份 640×360×2 B 约 14.06 MiB，仅为深度 payload 量级，不含消息对象与 DDS 额外存储，不是进程内存上限。请求源时间之后可以选择最近的早到帧，同一深度帧也可匹配不同的二维请求。
- 现有测试包括 `test_depth_estimation`、`test_depth_fusion_node`、`test_target_transform` 及对应的 launch/startup 测试，覆盖源延迟配对、无效点不重放、校准变化、TF 源时刻与偏置方向。历史 30 cm 静止红盒与上游回归的条件见[感知与延迟分析](../design/reviews/感知与延迟分析.md)。
- 板端深度融合节点回归通过 11 项，包含超出旧 30 ms 窗口的最近帧匹配、无效内参与标记撤销。多材质、实际运动、绝对外参精度与整单流程仍待现场验证。
