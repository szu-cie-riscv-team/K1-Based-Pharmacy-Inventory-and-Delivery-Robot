# K1 同步、构建与打包工具

## 概述

本工具面向既有 ROS 2 包的稳定交付：从开发机同步源码，在 Linux 文件系统中完成交叉构建、依赖检查和安装产物整理，再把安装目录打包为可部署的 ZIP。工具不引入持续集成服务或新的发布框架，也不替代板端的部署与现场配置管理。工具脚本位于源码仓库的 `tools/cross/` 目录。

## 1. 实现入口与调用

| 文件/函数 | 职责 |
| --- | --- |
| `tools/cross/install.sh` | 更新工具根目录下的工具链、环境与 CMake 配置，保留既有 INI 文件；安装的是命令副本，不直接执行工作区内的 `k1.py` |
| `k1.py::main`、`linux_path`、`colcon_arguments` | 提供 `build`、`sync`、`config` 子命令，解析路径并转发包选择与 CMake 参数；拒绝 `symlink-install` 以及操作者对管理目录的替换 |
| `cross_environment` → `env-k1.sh`、`k1-spacemit.cmake` | 清除主机 overlay 对构建环境的污染，处理主机代码生成、目标库搜索路径以及目标 Python/Qt ABI |
| `list_packages`、`preflight` | 计算 colcon 包拓扑并执行已知 SDK 与依赖预检；实际 CMake 配置仍会核对缺失依赖，预检不会自动跳过出错的包 |
| `parallel_plan`、`prepare_workspace` | 拆分总线程预算，管理锁与缓存身份；必要时先清理工作区，保存身份后失败可以继续重试 |
| `prepare_install`、`verify_outputs` | 准备安装前缀，重定位内部软链，检查全部安装产物的 ELF 机器类型、动态链接与真实目标 |
| `publish_zip` | 保留 Unix 权限、软链与目录结构，过滤 `__pycache__`，修正导出文件中的安装前缀；仅在自检通过后原子替换旧 ZIP |
| `portable/setup`、`check-env`、`build-*` 脚本 | 用于新主机安装、工具链检查及已固定 SDK 依赖的构建；这些脚本不属于普通 `k1.py build` 的自动步骤 |

## 2. 配置与同步行为

- 工具配置文件默认位于工具根目录的 `config/build-k1.ini`，工具根目录可由环境变量覆盖。源码目录可位于宿主机任意文件系统，工作区需位于 Linux 文件系统，且与源码目录不能相互包含；工作区路径可配置，常见布局为 `ros2_ws`。
- 同步使用 `rsync -a --delete-delay`，只镜像 `ros2_ws/src`，排除 `.git`、`__pycache__` 与 `.pytest_cache`；`apps` 与 `tools` 不同步。前端静态资源需要先构建到 ROS 安装源目录，再进入同步流程。同步工作区中的源码副本仅用于构建，不是日常编辑的权威副本。
- 每个工作区使用独立的 `flock` 锁，拒绝同一工作区上的并发操作；该锁不是跨工作区共享的全局锁。
- 构建、日志与安装输出集中在工作区内的独立目录。默认采用复制合并安装，不把安装目录通过 symlink 指回主机源码。
- 默认 `jobs=auto`，按可用 CPU 亲和性数量计算并发；`parallel_workers=4`，实际 worker 数为 `min(包数量, 预算, 上限)`，每个包的任务数为 `floor(jobs / workers)`，因此并非所有组合都会用满预算。`sequential` 只保证包之间串行，每个包仍可使用全部预算。
- 默认构建类型为 Release，`BUILD_TESTING=OFF`；普通构建成功不等于测试通过。

### 2.1 构建配置与缓存

- 构建 profile 由源码路径、实际 sysroot 路径与工具链路径组成。删除源码包或执行 `--clean` 会清空 build 与 install 目录；普通代码修改或并行构建不会清理。
- profile 不包含源码与 SDK 内容的哈希，也不会检测同一包被删除后遗留的旧安装文件。新版本产物的追溯缺口由系统架构评审跟踪，不能把缓存身份等同于发布版本。
- ccache 默认启用，容量上限 10 GiB；`--clean` 不会清除 ccache，失败后重新运行也不会先删除缓存。

### 2.2 包选择与依赖检查

- 默认构建全部 `src` 包；`packages-up-to` 包含工作区内的依赖，`packages-select` 只选择列出的包，其他运行依赖仍须已经安装。局部 ZIP 只包含该工作区已有的安装内容，manifest 会记录 `selected_packages` 与 `installed_packages`，因此不能仅凭 ZIP 名称判断它是全量包。
- colcon 依赖环会在列出包的阶段直接失败，不会表现为构建长时间停滞。现有 `web` → `bringup` 是单向依赖，不能反向增加依赖。
- `preflight` 只列出已知的 ASR/VAD 头文件、RealSense 配置、`vision_msgs` 和 EKF 依赖，不能代替链接检查与模型文件可用性检查。
- `verify_outputs` 检查 `voice_input`、`yolo_detector` 的实际生成结果，全部安装 ELF 的机器类型是否为 243，以及内部软链是否指向有效目标；它不检查所有取送程序、所有运行库是否已包含，也不验证程序能否实际启动。SDK 真实消费者的成功编译与主机单元测试是两项独立结论。

## 3. 打包与交付边界

- `publish_zip` 保留 Unix 权限位与软链内容，并把 `.cmake`、`.sh`、`.bash`、`.zsh`、`.dsv` 文件中的实际 sysroot 前缀替换为可重定位路径。只有 ZIP 自检与 setup underlay 检查都通过，才会用 `os.replace` 替换旧 ZIP。
- 构建失败时保留旧 ZIP，但工作区可能已经包含部分新安装产物；交付前需要核对当前构建状态，不能仅凭旧 ZIP 存在推断构建成功。
- manifest 只记录构建时间、路径、包列表、ELF 数量与并行信息，不包含完整源码、固件或 SDK 哈希。板端地图、模型、私有 API 与现场 YAML 不由工具备份或自动合并；部署时必须显式保留这些文件。
- 工具副本与工作区源码需要同步维护；前端生产资源、安装模板和运行配置的一致性由构建与系统分析文档约束，不在本工具内建立版本数据库。

## 4. 验证状态与已知边界

- 工具源码中的 `test_build.py` 与 `test_packaging.py` 覆盖失败后重试、旧 ZIP 保留、线程预算、缓存、权限、软链与路径重定位等行为。当前验证基于对工具源码的静态核对，未重新执行构建、环境安装或打包。
- 现有证据未显示需要额外增加构建抽象或自动清理机制。部署产物身份不可追溯、工具副本与源码同步、前端资源一致性等已知缺口，分别见[系统架构审查与优化方向](../design/reviews/系统架构审查与优化方向.md)与[构建部署与验证分析](../design/reviews/构建部署与验证分析.md)。
