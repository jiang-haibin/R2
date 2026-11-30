# livox_ws — Livox MID-360 驱动与消息工作空间

本工作空间提供 `livox_ros_driver2`（`1.2.6`）驱动与 `CustomMsg` 消息定义，供实机雷达单实例采集以及 `lio_ws`、`r2_sim_ws` 编译与运行复用。

## 网络与设备配置

配置文件位于 `src/livox_ros_driver2/config/MID360_config.json`（注意：本空间未启用 `--symlink-install`，`ros2 launch` 实际读取 `install/livox_ros_driver2/share/livox_ros_driver2/config/MID360_config.json`，修改源码 JSON 后须运行下方构建脚本同步）：

- **上位机有线网口静态 IP**：`enp3s0` / NetworkManager 连接 `mid360` → `192.168.1.50/24`（不设默认网关以免抢占调试 Wi-Fi 路由）
- **雷达设备 IP**：`192.168.1.102`

## 构建与日常启动

> **前置条件**：`~/third_party/Livox-SDK2` 已放置 Livox SDK2 `v1.3.1` 源码。`scripts/build_ros.sh` 会在干净 Humble 环境中编译组件专用 PIC 静态 SDK 并隐藏内部 `spdlog` 符号（修复退出时与系统 `libspdlog` ABI 冲突导致的 `SIGBUS` 及无数据等待阻塞）。

```bash
# 纯净系统环境编译 PIC 静态 SDK 与 livox_ros_driver2
bash ~/livox_ws/scripts/build_ros.sh

# 日常单终端启动驱动 + FAST-LIO2/Point-LIO + RViz（推荐）
source ~/lio_ws/scripts/activate_ros.sh
ros2 launch "$HOME/lio_ws/launch/scan.launch.py"

# 仅单独启动 CustomMsg 驱动（不启定位算法与 RViz）
source ~/livox_ws/scripts/activate_ros.sh
ros2 launch livox_ros_driver2 msg_MID360_launch.py
```

- 实机快捷启动（两种算法切换、是否录制保存 PCD、快捷命令与底层命令关系）：见 [`../lio_ws/README.md`](../lio_ws/README.md)
- 从零装机、改 IP、录包回放、退出修复与算法部署记录：见 [`docs/`](docs/)
