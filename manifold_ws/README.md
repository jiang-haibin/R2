# manifold_ws — Manifold Odin1 备选驱动工作空间

本工作空间保存 Manifold Odin1 的 ROS 2 驱动 `odin_ros_driver`（基于官方 `v0.14.4` 提交 `f51051f2d861f7643d4d33d2ade2952efe1a4672`）及现场配置文件 `src/odin_ros_driver/config/control_command.yaml`，作为 R2 定位传感器的备选方案与同机共享依赖保留。

> **注意**：`src/odin_ros_driver/map/` 与 `recorddata/` 下的大体积离线地图（`.bin`）和原始录制文件（`.olx`）不纳入 Git 仓库，现场采集资产请存放至 `~/robot_data/`。驱动在运行时默认读取编译时源码路径下的 `config/control_command.yaml`，启动前请核对 `custom_map_mode` 与流开关配置。

## 构建与加载

> **前置条件**：已配置 `/etc/udev/rules.d/99-odin-usb.rules`（USB ID `2207:0019` 赋予 `plugdev` 组读写权限）。

```bash
bash ~/manifold_ws/scripts/build_ros.sh
source ~/manifold_ws/scripts/activate_ros.sh
```
