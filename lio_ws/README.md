# lio_ws — R2 三维激光惯性定位工作空间

本工作空间独立承载 R2 的三维激光惯性里程计（LIO）前端与后续地图重定位模块，对外发布标准 `Odometry` 与 `TF`，**不反向依赖 `r2_ws` 中的自定义业务消息**。

## 包含组件与固定版本

| 目录 | 作用 | 上游来源 / 验证版本 |
| --- | --- | --- |
| `src/FAST_LIO_ROS2/` | 候选前端 A：FAST-LIO2（当前实机与仿真优先联调方案） | `Ericsii/FAST_LIO_ROS2` @ `2fffc570a25d0df172720bac034fbdb6a13d2162` |
| `src/Point-LIO/` | 候选前端 B：Point-LIO（对比验证备选，运行时与 FAST-LIO2 二选一） | `LihanChen2004/Point-LIO` @ `155f46da0b1eb3fc7c7facf43b00cb124631c807` |
| `config/fastlio/mid360.yaml` | 面向实机 MID-360 点云与内置 IMU 的 FAST-LIO2 参数 | 队内实机配置 |
| `config/pointlio/mid360.yaml` | 面向实机 MID-360 的 Point-LIO 参数 | 队内实机配置 |
| `scripts/build_ros.sh` | `env -i` 隔离构建脚本（自动叠加 `livox_ws` 消息定义并限制并发防内存溢出） | 统一构建入口 |
| `scripts/activate_ros.sh` | 一键加载 `Humble` + `livox_ws` + `lio_ws` 环境 | 统一运行入口 |

## 构建与启动

> **前置条件**：已构建 `~/livox_ws`（提供 `livox_ros_driver2/msg/CustomMsg` 消息类型定义）。

```bash
# 隔离构建全部定位包（或追加 --packages-select fast_lio / point_lio）
bash ~/lio_ws/scripts/build_ros.sh

# 新终端加载环境并启动 FAST-LIO2
source ~/lio_ws/scripts/activate_ros.sh
ros2 run fast_lio fastlio_mapping --ros-args --params-file ~/lio_ws/config/fastlio/mid360.yaml
```

若切换验证 Point-LIO（请勿与 FAST-LIO2 同时运行）：

```bash
source ~/lio_ws/scripts/activate_ros.sh
ros2 run point_lio pointlio_mapping --ros-args --params-file ~/lio_ws/config/pointlio/mid360.yaml
```
