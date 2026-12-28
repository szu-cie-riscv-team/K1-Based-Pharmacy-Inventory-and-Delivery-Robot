# 旧驱动来源与保留范围

导入日期：2026-10-06。

来源：团队早期 SLAM 工作区中的 `imu_ros2_device` 包（归档副本）。

归档 `package.xml` 与 `setup.py` 声明 MIT，维护者为 ayue；本包保留这些声明。
归档驱动目录未附独立 LICENSE 文件，未虚构上游版权声明或许可证正文。

| 归档文件 | SHA-256（原始字节） |
|---|---|
| `YbImuLib/YbImuSerialLib.py` | `74392c5d1b89adebc2d1aad9e55dfd0774640392bedb6bc90ebdc45e9e878cd4` |
| `imu_ros2_device/ybimu_driver.py` | `a2a7a5f50dd4739f12c45745e90729a02bd516c88249b2a1fb0ccbbd43f90f20` |
| `package.xml` | `f931a5ba7abd9ec73a26e62e8c989c451b6931db73bc9a38b0555f5f56252186` |
| `setup.py` | `99d442fd14002b78772db39dbcc1e886ddd47ab71637ac21a425c842e1434e70` |

`usb_protocol.py` 从旧 `YbImuSerialLib.py` 提取 USB 接收协议与角速度换算：
`7E 23 LEN FUNC PAYLOAD CHECKSUM`；LEN 为总长度，5..40；校验为此前全部字节之和 mod 256。
仅 FUNC=0x04、LEN=23 的原始报告输出角速度；gyro 位于 18 字节载荷的 6..11 字节，
小端有符号 int16，换算为 `raw * 2000 / 32767 * pi / 180` rad/s。

本次修正为有界流式解析、显式小端、完整长度检查、新帧发布、接收时间戳、正方差和固定偏置。
ROS 发布层沿用 `ybimu_driver` / `ybimu_node` / `/imu/data` 名称，移除旧缓存重复发布与接收线程。
未导入 I2C、设备写入配置、姿态/磁力计/气压、RViz 与调试话题。
没有依赖归档目录运行；当前实物协议版本仍需 K1 验证。
