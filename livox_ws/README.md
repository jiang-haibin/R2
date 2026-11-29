# livox_ws — Livox MID-360 驱动与消息工作空间

本工作空间提供 `livox_ros_driver2` 驱动与 `CustomMsg` 消息定义，供实机雷达单实例采集以及 `lio_ws`、`r2_sim_ws` 编译与运行复用。

## 网络与设备配置

配置文件位于 `src/livox_ros_driver2/config/MID360_config.json`：

- **上位机有线网口静态 IP**：`192.168.1.50`（子网掩码 `255.255.255.0`，不设默认网关以免抢占调试 Wi-Fi 路由）
- **雷达设备 IP**：`192.168.1.102`（对应设备 S/N 末两位 `02`）

## 构建与取流验证

> **前置条件**：系统已安装 [Livox-SDK2](https://github.com/Livox-SDK/Livox-SDK2) 至 `/usr/local`。

```bash
# 纯净系统环境编译 livox_ros_driver2
bash ~/livox_ws/scripts/build_ros.sh

# 新终端加载环境并启动 MID-360（输出 CustomMsg 供 FAST-LIO2 / Point-LIO 消费）
source ~/livox_ws/scripts/activate_ros.sh
ros2 launch livox_ros_driver2 msg_MID360_launch.py
```
