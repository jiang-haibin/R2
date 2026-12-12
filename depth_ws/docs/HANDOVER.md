# 交接文件：DaBai DC1 深度相机（历史交接原件归档）

> **历史归档提示**：本文保留为队内早期从上游 `robot_screen` 交接 DaBai DC1 驱动改动（如 `getSafeCameraParam()`）的原始溯源记录。当前上位机3 `/home/rc/depth_ws` 的实际部署、隔离构建与日常启停请直接查看 [`../README.md`](../README.md) 与 [`../USAGE.md`](../USAGE.md)。

本文件面向**接收方**，说明本次交接的内容、环境要求、如何获取代码、如何复现与验证。
本次交接**只包含深度相机部分**，不含人脸识别与机械臂控制。

详细操作步骤见 [`DEPTH_DEMO_CN.md`](DEPTH_DEMO_CN.md)。

---

## 1. 交接目标

在干净的 Ubuntu 22.04 x86_64 + ROS 2 Humble 机器上，让奥比中光 **DaBai DC1** 深度相机跑起来，能够：

1. 启动相机驱动，发布深度/彩色/IR 流；
2. 用脚本读取并打印深度值（`tools/depth_read.py`）；
3. 在 rviz2 中显示深度图与深度点云。

---

## 2. 硬件

| 项 | 值 |
|---|---|
| 相机型号 | Orbbec DaBai DC1 |
| USB VID:PID | `2bc5:060e`（深度/IR）、`2bc5:050e`（彩色） |
| 接口 | USB 2.0 |
| 固件 | `RD2434`（本机实测） |
| 序列号 | `AU1472200CR`（仅作参考，换机会不同） |

---

## 3. 目标环境

| 项 | 版本 |
|---|---|
| OS | Ubuntu 22.04.x LTS（x86_64） |
| ROS | ROS 2 Humble |
| 相机驱动 | OrbbecSDK_ROS2 (v1.x) + OrbbecSDK `v1.10.35` |
| 其它 | OpenCV（`python3-opencv`）、numpy |

> 预编译库 `SDK/lib/` 同时含 x64/arm64/arm32；打包版已删除 arm32/arm64，**只适用于 x86_64**。

---

## 4. 交付物清单

| 文件/目录 | 说明 |
|---|---|
| `docs/DEPTH_DEMO_CN.md` | **复现文档**：安装→编译→运行→可视化 全流程 |
| `HANDOVER.md` | 本交接文件 |
| `tools/depth_read.py` | 深度读取脚本（打印中心深度/统计，可选弹窗） |
| `tools/run_depth_demo.sh` | 一键脚本：启动相机 + depth_read + rviz2 |
| `OrbbecSDK_ROS2/` | 相机驱动源码 + x64 预编译库 + launch + rviz 配置 |

---

## 5. 目录结构与本机工作空间的关系（重要）

本机（交接方）实际布局：

```
~/robot_screen/                     # git 仓库根
├── OrbbecSDK_ROS2/                 # 相机驱动源码 + SDK 库  ← 本次核心
│   ├── orbbec_camera/              # 主驱动包（含自定义改动）
│   ├── orbbec_camera_msgs/         # 消息/服务
│   └── orbbec_description/         # URDF/mesh/rviz
├── tools/depth_read.py
├── tools/run_depth_demo.sh
├── docs/DEPTH_DEMO_CN.md
└── HANDOVER.md

~/ros2_ws/
├── src/orbbec_camera       -> 软链接到 ~/robot_screen/OrbbecSDK_ROS2/orbbec_camera
├── src/orbbec_camera_msgs  -> 软链接到 ...
├── src/orbbec_description  -> 软链接到 ...
├── build/  install/  log/          # colcon 产物，不需要发送
```

**`~/ros2_ws` 只是编译产物目录，不需要发送。** 接收方按复现文档自建工作空间并软链接源码即可。

---

## 6. 本驱动相对官方上游的改动

`OrbbecSDK_ROS2` 基于官方 v1.x，本机做了以下**未提交到官方、但在 zip 工作区中已包含**的改动：

| 文件 | 改动 |
|---|---|
| `orbbec_camera/src/ob_camera_node.cpp` | 新增 `getSafeCameraParam()`：当设备无出厂内参时，用可配置回退内参（`depth_fx/fy/cx/cy`）避免点云/内参崩溃 |
| `orbbec_camera/include/orbbec_camera/ob_camera_node.h` | 上述函数的声明与成员变量 |
| `orbbec_camera/launch/astra.launch.py` | 新增 `depth_fx/depth_fy/depth_cx/depth_cy` 参数（默认 570.342/570.342/319.5/239.5） |
| `orbbec_camera/rviz/pointcloud.rviz` | 点云可视化配置 |

> 这些改动主要服务于 Astra/无内参设备；本 DaBai DC1 用例本身不依赖它们的特殊取值，但**请勿用官方仓库覆盖**，直接使用本 zip 中的版本。
> 若后续走 git 交接，需先将这些改动 `git commit` 后再 `push`，否则对方会缺失。

---

## 7. 待发送 / 禁止发送

### 7.1 发送（打包 zip）

**只发**：`HANDOVER.md`、`docs/DEPTH_DEMO_CN.md`、`tools/depth_read.py`、`tools/run_depth_demo.sh`、`OrbbecSDK_ROS2/`。

**不要发**：`Log/`、`tools/Log/`、`orbbec_camera/Log/`、`__pycache__/`、`~/ros2_ws/build|install|log`、`miniconda3/`、`~/Log`。

### 7.2 打包命令

在交接方机器上执行（路径按实际调整）：

```bash
cd ~/robot_screen
zip -r ~/dabai_depth_demo.zip \
  HANDOVER.md docs/DEPTH_DEMO_CN.md \
  tools/depth_read.py tools/run_depth_demo.sh \
  OrbbecSDK_ROS2 \
  -x "*/Log/*" "*__pycache__*" \
     "OrbbecSDK_ROS2/orbbec_camera/SDK/lib/arm32/*" \
     "OrbbecSDK_ROS2/orbbec_camera/SDK/lib/arm64/*"
```

发出前自查：

```bash
unzip -l ~/dabai_depth_demo.zip | grep -E "depth_read.py|run_depth_demo.sh|HANDOVER.md|DEPTH_DEMO_CN.md"
unzip -l ~/dabai_depth_demo.zip | grep -c "arm32\|arm64"   # 期望输出 0
```

### 7.3 接收方解压

```bash
mkdir -p ~/dabai_depth_demo && cd ~/dabai_depth_demo
unzip ~/dabai_depth_demo.zip
# 以下以 <DEMO_DIR> = ~/dabai_depth_demo 为例
```

---

## 8. 接收方快速上手（TL;DR）

```bash
# 1) 依赖
sudo apt update && sudo apt install -y libgflags-dev nlohmann-json3-dev \
  ros-humble-image-transport ros-humble-image-transport-plugins \
  ros-humble-compressed-image-transport ros-humble-image-publisher \
  ros-humble-camera-info-manager ros-humble-diagnostic-updater \
  ros-humble-diagnostic-msgs ros-humble-statistics-msgs \
  ros-humble-backward-ros libdw-dev python3-opencv

# 2) udev
cd ~/dabai_depth_demo/OrbbecSDK_ROS2/orbbec_camera/scripts
sudo bash install_udev_rules.sh && sudo udevadm control --reload-rules && sudo udevadm trigger
# 拔插相机

# 3) 编译
mkdir -p ~/ros2_ws/src
ln -sfn ~/dabai_depth_demo/OrbbecSDK_ROS2/orbbec_camera      ~/ros2_ws/src/orbbec_camera
ln -sfn ~/dabai_depth_demo/OrbbecSDK_ROS2/orbbec_camera_msgs ~/ros2_ws/src/orbbec_camera_msgs
ln -sfn ~/dabai_depth_demo/OrbbecSDK_ROS2/orbbec_description ~/ros2_ws/src/orbbec_description
cd ~/ros2_ws && colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release

# 4) 运行相机（终端1）
source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/setup.bash
ros2 launch orbbec_camera dabai.launch.py

# 5) 看深度（终端2）
source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/setup.bash
python3 ~/dabai_depth_demo/tools/depth_read.py --show

# 6) 可视化（终端3）
rviz2
```

---

## 9. 验收检查表

- [ ] `lsusb | grep -i orbbec` 能看到 `2bc5:060e`
- [ ] `colcon build` 3 个包编译通过
- [ ] 启动日志出现 `Device DaBai connected`
- [ ] `ros2 topic hz /camera/depth/image_raw` 约 30 Hz
- [ ] `depth_read.py` 能持续打印 `center(...) = xxxx mm`
- [ ] rviz2 能看到深度图和 `/camera/depth/points` 点云

---

## 10. 已知问题

1. 启动时可能有一条 `Failed to set 2035 ...unknown error`，属激光/LDP 相关，**可忽略**。
2. 交接方机器曾出现相机节点偶发段错误（`~/Log/camera_crash_stack_trace_*.log`）。表现为进程退出、话题无发布者。处理：`pkill -9 -f component_container` 后重启；确保无第二个进程占用相机。
3. USB2.0 带宽有限，高分辨率+多流可能掉帧，可降帧或关流。
4. 部分机器的 ros2 守护进程偶发 `!rclpy.ok()`，用 `ros2 daemon stop` 或 `ros2 --no-daemon ...` 规避。

---

## 11. 联系 / TODO

- 交接记录：队内历史硬件交接归档
- 本机快照 commit：`robot_screen @ 6ba88f3 "finish"` + 上述第 6 节未提交改动
- 待办：如需长期维护，建议把第 6 节的改动提交并推送到 `https://github.com/LTGBLSN/robot_screen.git`
