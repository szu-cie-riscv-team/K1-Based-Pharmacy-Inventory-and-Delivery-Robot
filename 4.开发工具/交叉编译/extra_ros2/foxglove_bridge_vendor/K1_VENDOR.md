# K1 固定版 Foxglove Bridge

- 官方桥接源码：[ros-foxglove-bridge 0.8.2](https://github.com/foxglove/ros-foxglove-bridge/tree/0.8.2)，MIT。
- 消息解析：[rosx_introspection 1.0.2](https://github.com/facontidavide/rosx_introspection/tree/1.0.2)，相邻 ROS 包，MIT。
- 头文件：[websocketpp 0.8.2](https://github.com/zaphoyd/websocketpp/tree/0.8.2)、
  [standalone Asio 1.28.0](https://github.com/chriskohlhoff/asio/tree/asio-1-28-0)。
- rosx 使用：[RapidJSON 1.1.0](https://github.com/Tencent/rapidjson/tree/v1.1.0)。

归档 SHA-256 记录在 SOURCES.json，各目录保留上游许可证。
选择官方历史 C++ 版本，以适配 Humble/RISC-V；网页协议处理逻辑保持上游实现。
OpenSSL、zlib、FastCDR、resource_retriever 等链接目标 sysroot 已有库。
不改板端包，不将 x86 库填入 RISC-V sysroot，不在构建时下载依赖。

构建改动：

1. WebSocket/Asio/RapidJSON 使用随源码提供的固定头文件。
2. RapidJSON 的不可赋值常量成员赋值函数显式删除，修复 GCC 15 的模板错误。
3. 非 Git 归档使用固定版本字符串，避免在工作区父仓库执行耗时的 git describe。

补丁：[foxglove-0.8.2-k1-build.patch](../../board/patches/foxglove-0.8.2-k1-build.patch)。
配置与操作入口见 [k1muse_web README](../../../../2.上位机/源码文件/ros2_ws/src/k1muse_web/README.md)。
未直接使用只提供 x86_64/aarch64 默认 SDK 下载项的新版 Bridge。
