# K1Muse 上位机交叉编译与板端配置工具

本目录把 **K1Muse 展示仓库（robo_k1）上位机** 从板端依赖准备、板端配置、sysroot 导出，到 Windows WSL 交叉编译、桌面 ZIP 产出的流程脚本化。只依赖本仓库已整理的内容和固定版本的上游源码/官方模型，不引入个人路径、API key 或内部测试数据。

> 适用范围：`robo_k1`（7 个 `k1muse_*` 包 + 前端 + 板端配置）。不是完整工程仓库；不构建项目定制的 Nav2/SLAM 源码（使用板端 apt 版本），见“边界与已知限制”。验证记录见 [docs/验证与已知限制.md](docs/验证与已知限制.md)。

## 1. 目录

```text
4.开发工具/交叉编译/
├── README.md                     # 本文件
├── board/
│   ├── 01_install_board_deps.sh  # 板端：apt/非 apt 依赖、前端、官方模型
│   ├── 02_configure_board.sh     # 板端：DTB、udev、IRQ、蓝牙、运行配置、start_robot.sh
│   ├── 03_export_sysroot.sh      # 板端：只读导出开发 sysroot 归档
│   ├── build_on_board.sh         # 可选：板端原生 colcon 编译
│   ├── lib/
│   │   ├── common.sh             # 公共函数与版本读取
│   │   ├── models.py             # 模型下载/校验（models.json）
│   │   └── sysroot_manifest.py   # sysroot manifest/packages 生成
│   ├── config/K1MuseSherpaConfig.cmake   # sherpa 静态包 CMake 配置
│   ├── manifests/
│   │   ├── models.json           # 官方模型 URL/大小/SHA-256
│   │   └── versions.json         # 固定源码提交、归档 URL 与校验值
│   └── patches/                  # 板端原生构建所需补丁与参考补丁
├── wsl/
│   ├── setup_cross_env.sh        # WSL 一键准备环境（工具链、sysroot、k1、INI）
│   ├── install_host_deps.sh      # WSL 主机依赖（不 apt upgrade）
│   ├── prepare_sysroot.py        # 解压 sysroot、整理软链接/CMake、校验、切链接
│   ├── check_env.py              # 环境只读自检
│   ├── k1.py                     # 同步 → colcon 交叉编译 → 桌面 ZIP（支持 extra_source）
│   ├── build_k1.sh               # k1 build 封装并核对 ZIP
│   ├── env-k1.sh                 # 手工 source 的环境入口
│   ├── k1-spacemit.cmake         # CMake 工具链文件
│   ├── k1-qt-host-tools.cmake    # Qt 主机工具声明
│   └── build-k1.ini.template     # INI 模板（setup 自动生成实际配置）
├── extra_ros2/                   # 6 个缺失第三方 ROS 包源码（详见其 README）
└── docs/验证与已知限制.md
```

## 2. 已确认的默认决策

1. 目录与入口按 `board/`、`wsl/`、`extra_ros2/` 划分。
2. sysroot 默认导出 `tar.zst`（约 2.2 GB）并附带 `.sha256`；`03_export_sysroot.sh --format gz|tar` 可选。
3. `extra_ros2` 附带 6 个包：`foxglove_bridge_vendor`（包名 `foxglove_bridge`）、`rosx_introspection`、`imu_ros2_device`、`ldlidar_stl_ros2`、`realsense2_camera`、`realsense2_camera_msgs`（不附带约 92 MB 的 `realsense2_description`）。
4. `02_configure_board.sh` 运行时交互提示部署路径；生成的 `start_robot.sh` 和配置文件内部使用相对路径，不写死 `/home/<用户>`。默认值（回车接受）为 `$HOME/k1muse_config`、`$HOME/maps`、`$HOME/start_robot.sh`、`$HOME/k1_install`。`start_robot.sh` 修正旧脚本的 `test2.*` 引用，使用 `pharmacy.c9ec58cfa976.warehouse.json`。

## 3. 快速流程

前提：板端已把本仓库 `git clone` 到用户目录（示例按 `~/robo_k1`，路径可任意）；板端为 Bianbu 2.3.5 / K1 / riscv64 / ROS 2 Humble。WSL 为 Ubuntu 22.04 x86_64。

### 3.1 板端准备（01 → 02 → 03）

```bash
cd ~/robo_k1/4.开发工具/交叉编译

# 只读检查缺什么（不修改系统、不联网）
sudo bash board/01_install_board_deps.sh --check

# 1) 安装 apt 依赖、固定源自定义依赖、前端产物与官方模型（首次耗时较长、需联网）
sudo bash board/01_install_board_deps.sh
#    可跳过：--skip-custom-deps / --skip-models / --skip-frontend / --jobs N

# 2) 板端配置（会提示输入部署路径；修改前自动备份；默认不改 env、不重启）
sudo bash board/02_configure_board.sh
#    仅预览：bash board/02_configure_board.sh --dry-run
#    确认后可选：sudo bash board/02_configure_board.sh --reboot

# 3) 导出 sysroot 供 WSL 交叉编译（普通用户、只读）
bash board/03_export_sysroot.sh --format zst
#    输出：~/k1-sysroot-out/<name>.tar.zst、.sha256、.manifest.json、.packages.tsv
```

把 `<name>.tar.zst` 与同名 `.sha256` 拷到 Windows 可访问目录（或 WSL 的 `/mnt/c/...`）。

### 3.2 WSL 准备与 `k1 build`

```bash
# 在 WSL 中，进入本仓库的 4.开发工具/交叉编译/wsl
cd /path/to/robo_k1/4.开发工具/交叉编译/wsl

# 首次准备：工具链、sysroot 整理、k1 安装、INI 生成、前端、自检
bash setup_cross_env.sh --sysroot-tar /mnt/c/path/<name>.tar.zst
# 主机缺依赖时会提示是否运行 install_host_deps.sh；也可显式加 --install-host-deps

# 编译（同步源码→交叉编译→桌面 ZIP）
~/k1-cross/bin/build_k1.sh
# 或先 export PATH="$HOME/k1-cross/bin:$PATH" 后：
# k1 build
# k1 build --packages-up-to k1muse_manager
# k1 build --workspace /tmp/k1-check --zip /tmp/k1-check.zip --packages-select k1muse_interfaces
```

成功后 `k1 config` 中的 `ZIP` 路径（默认 Windows 桌面 `k1_install.zip`）即部署包。板端解压到新目录：

```bash
unzip -t k1_install.zip
mkdir -p "$HOME/k1-staging" && unzip k1_install.zip -d "$HOME/k1-staging"
# ZIP 内顶层目录为 k1_install/，解压后安装前缀是 $HOME/k1-staging/k1_install
# 可将其作为新的安装前缀（K1_INSTALL_PREFIX=...），或替换默认 $HOME/k1_install 并保留旧目录便于回退
```

随后运行 `$HOME/start_robot.sh` 前，确认机器人在建图起点、初始朝向、空夹爪且载物台为空。

### 3.3 可选手工操作

```bash
# 板端原生编译（不经过 WSL）
bash board/build_on_board.sh --install-base "$HOME/k1_install" --packages-select k1muse_manager

# WSL 手工只读环境检查 / 配置查看
K1_CROSS_HOME=~/k1-cross python3 wsl/check_env.py --cross-home ~/k1-cross
K1_CROSS_HOME=~/k1-cross ~/k1-cross/bin/k1 config
```

## 4. 脚本参数速查

### 01_install_board_deps.sh

| 选项 | 作用 |
| --- | --- |
| `--check` | 只读校验 apt、自定义依赖、前端和模型，打印缺失项 |
| `--skip-custom-deps` | 跳过 ORT / AI SDK / sherpa / librealsense / robot_localization / llama.cpp |
| `--skip-models` | 跳过模型下载校验 |
| `--skip-frontend` | 跳过 npm 构建 |
| `--force-custom-deps` | 忽略已安装判断，重编并重装全部自定义依赖 |
| `--jobs N` | 并行编译线程数（默认 `nproc`） |

日志写入 `$HOME/k1-build-logs/install-board-deps_<时间>.log`；缓存位于 `$HOME/k1-deps/`（`K1_DEPS_DIR` 可改），AI SDK 目录可用 `K1_AI_SDK_DIR` 改。

### 02_configure_board.sh

首次运行前请[核对网页地图目录、任务仓库文件与普通用户写权限](../../部署指南.md#部署后核对配置目录)。`--maps-dir` 控制复制目标和启动脚本中的仓库文件路径，整机启动时网页自动使用该仓库文件所在目录，独立启动时仍可使用 `web.yaml`。

| 选项 | 作用 |
| --- | --- |
| `--dry-run` | 打印计划/路径，不修改（不需要 root） |
| `--skip-bluetooth` | 不改蓝牙 SPP drop-in |
| `--skip-runtime-config` | 不部署运行配置、地图和 `start_robot.sh` |
| `--apply-env` | 显式写入 `/boot/env_k1-x.txt`（默认只校验） |
| `--reboot` | 全部完成后重启（默认不重启） |
| `--restore <备份目录>` | 按备份清单回滚 |
| `--config-dir/--maps-dir/--start-script/--source-root/--install-prefix/--fetch-config` | 非交互方式指定路径与默认取送配置 |

备份目录：`$HOME/k1-board-backups/<时间>/`，含 `files/` 原文件和 `manifest.tsv`。脚本会校验 MUSE-Pi-Pro 板型、内核 6.6.63、设备树 SHA-256；RealSense udev 规则由 01 安装，若缺失给出警告。

### 03_export_sysroot.sh

`--output-dir`（默认 `$HOME/k1-sysroot-out`）、`--name`、`--format zst|gz|tar`（默认 `zst`）、`--force`。普通用户可运行；会先校验必需文件，再原子写入归档并生成 `sha256`、`manifest.json`、`packages.tsv`，最后用 `tar` 重新读取归档验证完整性。

### WSL 脚本

- `setup_cross_env.sh --sysroot-tar <tar>`：必填；常用选项 `--env-root`（默认 `~/k1-cross`，测试可用临时目录）、`--workspace`（默认 `~/ros2_ws`）、`--zip`（默认探测 Windows 桌面）、`--install-host-deps`、`--skip-frontend`、`--replace`、`--force-config`、`--link-command`。**不会删除或覆盖其他历史 sysroot 快照**；同名快照仅在 `--replace` 时重解压。
- `install_host_deps.sh`：Ubuntu 22.04 主机依赖；不执行 `apt upgrade`；必要时安装 Node.js 20 LTS。
- `prepare_sysroot.py`：校验 `.sha256` → 解压到临时目录 → 绝对软链接相对化（含 `etc/alternatives`）→ CMake 导出前缀改 `${CMAKE_SYSROOT}` → 校验必需文件/链接/目标 Python SOABI → 原子切换 `sysroot` 软链接；记录写入快照的 `.k1-sysroot-metadata/`。
- `k1.py`：`build/sync/config`；额外支持 `--extra-source` 或 INI `extra_source`，同步到独立 `workspace/src_extra` 并用 `--base-paths src src_extra` 构建，不混入主 `src`（主 `src` 的 rsync `--delete-delay` 不会删除附带包）。

## 5. 固定版本、来源与模型

详见 [board/manifests/versions.json](board/manifests/versions.json) 与 [board/manifests/models.json](board/manifests/models.json)。

| 对象 | 来源 / 版本 | 安装位置 / 处理 |
| --- | --- | --- |
| 平台 | Bianbu 2.3.5 / 内核 6.6.63 / riscv64 / ROS 2 Humble | 板端校验 |
| apt 依赖 | 见 `01_install_board_deps.sh` 的 `APT_PACKAGES`（Nav2、slam_toolbox、vision_msgs、xacro、rviz2、OpenCV/Eigen/OpenBLAS SpaceMIT 包、Node.js/npm 等） | 不安装 apt 的 `ros-humble-robot-localization`、`ros-humble-librealsense2`、`ros-humble-realsense2-camera`；脚本安装前会模拟检查，若会拉入冲突包则中止 |
| ORT / SpaceMIT EP | 官方 `spacemit-ort.riscv64.2.0.8+20261201.tar.gz`，SHA-256 `239ff70e…e39606e` | 安装到 `/usr/include`、`/usr/lib` 并 `ldconfig` |
| AI SDK ASR/VAD | `spacemit-com/ai-sdk` `1b0df475…`，asr `e287d2c6…`，vad `4124a85a…`；补丁 `asr-sensevoice-ep-affinity.patch`、`spacemit-sensevoice-verbose-perf.patch` | 源码在 `$HOME/k1-deps/src/ai-sdk`，staging 在 `$HOME/AI_SDK/ai-sdk/output/staging`（`K1_AI_SDK_DIR` 可改） |
| sherpa-onnx | v1.13.1 / `f3b1a9da…`；静态 core、复用板端 ORT | `/opt/k1muse-deps/sherpa-onnx/1.13.1` + `K1MuseSherpaConfig.cmake` |
| librealsense | 2.58.2 / `5330e760…`；补丁 `librealsense-2.58.2-use-system-json.patch`；`FORCE_RSUSB_BACKEND=ON`，nlohmann_json 3.11.3 | `/usr/local` + `/etc/udev/rules.d/99-realsense-libusb.rules` |
| robot_localization | 3.5.4 / `8696ee5a…` | `/opt/ros/humble` |
| llama.cpp | 0.2.2 / `51c81f90…`；补丁 `llama-0.2.2-honor-disable-tcm.patch` | `/usr`（头文件与 `libllama*`、`libggml*`） |
| 交叉工具链 | `spacemit-toolchain-linux-glibc-x86_64-v1.2.4.tar.xz`，SHA-256 `f93b4a16…8fa06b6` | WSL `~/k1-cross/toolchains/` |
| 官方模型 | OCR（det/rec/dict）、KWS（ModelScope `f360c3af…` + git-lfs）、VAD、SenseVoice tar、Qwen3-0.6B GGUF | 下载到 `2.上位机/源码文件/config/models/...`，逐个校验大小与 SHA-256 |

模型与依赖的完整字段（URL、字节数、SHA-256、目标相对路径）在 `manifests/` 中维护，脚本从清单读取，不在脚本内重复硬编码。

## 6. 边界与已知限制

- **仓库范围**：仅 `robo_k1` 的 7 个 `k1muse_*` 包；板端配置/运行基于该仓库的脱敏副本。Nav2、slam_toolbox 使用板端 apt 包（非完整工程仓库中的定制补丁源码），导航行为与历史实车定制版本可能存在差异。
- **7 个包不自包含**：`extra_ros2` 提供 `foxglove_bridge`、`rosx_introspection`、`imu_ros2_device`、`ldlidar_stl_ros2`、`realsense2_camera(_msgs)`；缺少它们时对应节点/消息在编译或运行阶段不可用。新增 `extra_ros2` 依赖时同步更新该目录与 `setup_cross_env.sh` 的默认 `extra_source`。
- **前端产物**：`k1muse_web/CMakeLists.txt` 在 `ros2_ws/src/k1muse_web/web/index.html` 缺失时直接 `FATAL_ERROR`；01 与 WSL setup 都会在缺失时执行 `npm ci && npm run build`（`.gitignore` 忽略该目录）。板端 01 通过 apt 安装 Node.js 18+；WSL `install_host_deps.sh` 会按需切到 Node.js 20。
- **ORT 版本差异**：脚本固定官方 `+20261201` 归档。当前板端已装的是本地打包的 `spacemit-onnxruntime 2.0.8+k1muse1`，其 `libonnxruntime.so.*`/`libspacemit_ep.so.*` 哈希与官方 `20261201/0202/1215` 三个归档均不相同（仅确认同为 2.0.8 ABI）；01 在检测到 2.0.8 头/库已存在时会跳过安装，只有 `--force-custom-deps` 才会用官方归档覆盖。首次在干净板端安装前建议先核对 ABI/运行。
- **sherpa 头文件与库**：仅安装 `K1MuseSherpaConfig.cmake` 引用的 6 个静态库及公开头目录（`Eigen`/`kaldifst`/`kaldi-decoder`/`fst`/`sherpa-onnx/csrc`）；sherpa 自带的 onnxruntime 与 kaldi-fbank 静态库不装入前缀，特征库复用 AI SDK 的 `libkaldi-native-fbank-core.a`/`libkissfft-float.a`。
- **AI SDK 路径**：01 默认安装到 `$HOME/AI_SDK/ai-sdk/output/staging`（可用 `K1_AI_SDK_DIR` 覆盖），安装 sherpa 时会把 `K1MuseSherpaConfig.cmake` 中的 staging 相对路径替换为实际 `home/<用户>/AI_SDK/ai-sdk/output/staging`；sysroot 导出和 `prepare_sysroot.py`/`check_env.py` 均按 `home/*/AI_SDK/...` 匹配，适配任意板端用户名。
- **模型来源**：ModelScope KWS 仓库 pin 到 `f360c3af05b218887669bf03d69d63042a1cd4e6`（含 int8 模型，`tokens.txt` LF 1627 字节）；需要 `git-lfs`。板端旧 `~/.cache/models/kws` 的文件字节与当前上游不同，脚本按 manifest 校验新下载文件，不使用旧缓存。模型路径相对 `2.上位机/源码文件` 保持与仓库配置一致。
- **02 路径策略**：运行时交互提示部署目录；生成的启动脚本用 `$START_DIR/<相对路径>`（`SOURCE_REL/CONFIG_REL/MAPS_REL`）而不是 `/home/<用户名>`；`K1_INSTALL_PREFIX` 默认 `${K1_INSTALL_PREFIX:-$HOME/k1_install}`。若把 `start_robot.sh` 移到不同目录，相对路径依然成立的前提是仓库与配置目录的相对位置不变；可用 `K1_SOURCE_ROOT/K1_CONFIG_DIR/K1_MAPS_DIR/K1_INSTALL_PREFIX` 覆盖。
- **未执行的实机/破坏性步骤**：本次交付只做静态检查（`bash -n`、Python 语法、JSON、链接与脱敏检查），没有在板端或现有 WSL `~/k1-cross` 上执行 01/02/03/setup 或完整编译（遵守只读约束）。`01` 中的 AI SDK/sherpa/librealsense/robot_localization/llama.cpp 原生构建参数来自源码与板端既有构建记录，首次执行前建议在可回滚环境验证；`02` 修改 `/boot`/`/etc`/systemd，首次执行请保留备份。

## 7. 常见问题

- **`check_env.py` 报 sysroot 缺 AI SDK 头文件**：确认板端 01 已执行并导出时包含 `$HOME/AI_SDK/ai-sdk/output/staging/{include,lib}`；或 `K1_AI_SDK_DIR` 指到了错误位置。
- **k1 build 提示缺 realsense/vision_msgs/robot_localization**：01 未完成或 sysroot 是旧的；运行 `01 --check` 核对，再重新 `03_export_sysroot.sh`，在 WSL `setup_cross_env.sh --sysroot-tar ... --replace`。
- **k1 build 把附带包删掉**：`extra_ros2` 保持在独立目录，直接复制进 `ros2_ws/src` 会被主 `src` 的 rsync `--delete-delay` 删除；确认 `build-k1.ini` 的 `extra_source` 指向 `4.开发工具/交叉编译/extra_ros2`（`k1 config` 可查看）。
- **前端构建失败/提示 web/index.html 缺失**：在板端或 WSL 执行 `cd <源码文件>/apps/k1muse_web && npm ci && npm run build`；确认 Node 版本 ≥18。
- **02 找不到 RealSense udev 规则**：先完成 01 的 librealsense 安装（会写入 `/etc/udev/rules.d/99-realsense-libusb.rules`）。
- **旧 `start_robot.sh` 引用 `test2.*`**：02 生成的脚本已改为 `pharmacy.c9ec58cfa976.warehouse.json`；若继续使用旧脚本请手工核对地图文件名与 `config/maps/` 内容。
