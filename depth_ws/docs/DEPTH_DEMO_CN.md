# DaBai DC1 深度相机复现文档（历史交接原件归档）

> **历史归档提示**：本文为早期硬件交接随附的原始复现说明（使用历史示例路径 `~/dabai_depth_demo` 与 `~/ros2_ws`）。在当前上位机3 `/home/rc/depth_ws` 环境下日常使用、构建与加载环境（遵循 `.bashrc` 零污染规范），请直接以 [`../README.md`](../README.md) 与 [`../USAGE.md`](../USAGE.md) 为准。

本文档说明如何在**一台干净的 Ubuntu 22.04 x86_64 机器**上，从零复现奥比中光 DaBai DC1（PID `0x060e`）的深度读取与 rviz2 可视化。

> 约定：下文用 `<DEMO_DIR>` 表示解压后的目录（例如 `~/dabai_depth_demo`），请按实际路径替换。

---

## 0. 环境与硬件

| 项 | 值 |
|---|---|
| 操作系统 | Ubuntu 22.04.x LTS (x86_64) |
| ROS | ROS 2 Humble |
| 相机 | Orbbec DaBai DC1 |
| Vendor / Product ID | `0x2bc5` / `0x060e`（另有彩色设备 `0x050e`） |
| 连接方式 | USB 2.0 |
| 相机固件 | `RD2434`（本机实测，序列号 `AU1472200CR`） |
| SDK | OrbbecSDK `v1.10.35`（随源码内含 x64 预编译库） |

检查相机是否插好：

```bash
lsusb | grep -i orbbec
# 期望看到：ID 2bc5:060e ... ORBBEC Depth Sensor
#           ID 2bc5:050e ... USB 2.0 Camera
```

---

## 1. 安装系统依赖

先装 ROS 2 Humble（官方文档：<https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html>），然后：

```bash
sudo apt update
sudo apt install -y libgflags-dev nlohmann-json3-dev \
  ros-humble-image-transport ros-humble-image-transport-plugins \
  ros-humble-compressed-image-transport ros-humble-image-publisher \
  ros-humble-camera-info-manager ros-humble-diagnostic-updater \
  ros-humble-diagnostic-msgs ros-humble-statistics-msgs \
  ros-humble-backward-ros libdw-dev python3-opencv
```

`python3-opencv` 用于 `depth_read.py --show` 和 rviz2；`rviz2` 一般随 ros-humble-desktop 已安装。

---

## 2. 安装 udev 规则（必须，否则打不开设备/无权限）

```bash
cd <DEMO_DIR>/OrbbecSDK_ROS2/orbbec_camera/scripts
sudo bash install_udev_rules.sh
sudo udevadm control --reload-rules && sudo udevadm trigger
```

执行完**拔掉再插上相机**。规则文件为同目录下的 `99-obsensor-libusb.rules`。

---

## 3. 编译工作空间

用软链接把源码接入工作空间（不复制源码，便于修改后重编）：

```bash
mkdir -p ~/ros2_ws/src
ln -sfn <DEMO_DIR>/OrbbecSDK_ROS2/orbbec_camera       ~/ros2_ws/src/orbbec_camera
ln -sfn <DEMO_DIR>/OrbbecSDK_ROS2/orbbec_camera_msgs  ~/ros2_ws/src/orbbec_camera_msgs
ln -sfn <DEMO_DIR>/OrbbecSDK_ROS2/orbbec_description  ~/ros2_ws/src/orbbec_description

cd ~/ros2_ws
colcon build --symlink-install --event-handlers console_direct+ \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
```

编译完成应看到 `Summary: 3 packages finished`。

---

## 4. 启动相机节点

**终端 1：**

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 launch orbbec_camera dabai.launch.py
```

看到下面这行即成功（可能有一条 `Failed to set 2035 ...`，属激光/LDP 相关，可忽略）：

```
[camera.camera]: Device DaBai connected
[camera.camera]: Serial number: AU1472200CR
```

> 默认同时输出 color(640x480@30 MJPG) / depth(640x400@30 Y11) / ir(640x400@30 Y10)。
> 若只想深度、减轻 USB2.0 带宽压力，可加参数：
> `ros2 launch orbbec_camera dabai.launch.py enable_color:=false enable_ir:=false`

---

## 5. 查看深度信息

**终端 2：**

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
```

### 5.1 话题清单

```bash
ros2 topic list
```

关键话题：

| 话题 | 类型 | 说明 |
|---|---|---|
| `/camera/depth/image_raw` | `sensor_msgs/msg/Image` | 深度图，`16UC1`，单位 **mm** |
| `/camera/depth/points` | `sensor_msgs/msg/PointCloud2` | 深度点云 |
| `/camera/depth/camera_info` | `sensor_msgs/msg/CameraInfo` | 深度内参 |
| `/camera/color/image_raw` | `sensor_msgs/msg/Image` | 彩色 |
| `/camera/color/camera_info` | `CameraInfo` | 彩色内参 |
| `/camera/ir/image_raw` | `sensor_msgs/msg/Image` | 红外 |
| `/camera/depth_to_color` | `sensor_msgs/msg/Image` | 深度叠加到彩色的调试图 |

### 5.2 确认有数据

```bash
ros2 topic hz /camera/depth/image_raw      # 应约 30 Hz
ros2 topic echo /camera/depth/camera_info --once
```

### 5.3 用脚本打印深度值

`depth_read.py` 订阅 `/camera/depth/image_raw`，打印**画面中心像素**及**中心邻域**的统计。

```bash
python3 <DEMO_DIR>/tools/depth_read.py            # 只打印
python3 <DEMO_DIR>/tools/depth_read.py --show     # 同时弹彩色深度图，按 q 退出
```

期望输出：

```
[INFO] [..] [depth_reader]: listening on /camera/depth/image_raw ... Ctrl+C to quit
[INFO] [..] [depth_reader]: #15  640x400 | center(320,200)=2589 mm | min=2589 max=2634 mean=2612.4 mm  valid=441/441
[INFO] [..] [depth_reader]: #30  640x400 | center(320,200)=2634 mm | min=2589 max=2681 mean=2614.6 mm  valid=441/441
```

各字段含义：

- `center(320,200)=2589 mm`：图像几何中心**单个像素**的深度。
- `min/max/mean`：以中心为圆心、半径 `--roi`（默认 10，即 **21×21** 区域）内**有效像素**的统计。
- `valid=441/441`：有效像素数 / 区域总像素数。`0` 表示超量程或无回波（被过滤）。

参数：

| 参数 | 默认 | 说明 |
|---|---|---|
| `--topic` | `/camera/depth/image_raw` | 订阅话题 |
| `--roi` | `10` | 中心统计区域半径（像素） |
| `--every` | `15` | 每 N 帧打印一次 |
| `--range` | `3000` | 可视化深度上限（mm） |
| `--show` | 关 | 弹窗显示彩色深度图 |

> 该深度是**深度相机自身视角的原始值，未与彩色对齐**。需要彩色视角深度时，启动时加 `depth_registration:=true`（会增大计算量）。

---

## 6. rviz2 可视化

**终端 3：**

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
rviz2
```

在 rviz2 中：

1. 左侧 `Global Options → Fixed Frame` 选 `camera_link`（也可选 `camera_depth_frame`）。
2. 点 `Add` → `Image`：
   - `Image Topic` 选 `/camera/depth/image_raw`（看到深度灰度图）。
   - 或选 `/camera/depth_to_color`（深度叠加彩色）。
3. 点 `Add` → `PointCloud2`：
   - `Topic` 选 `/camera/depth/points`；
   - `Size (m)` 调成 `0.01` 左右；
   - 即可看到 3D 深度点云。
4. 点 `Add` → `Image`，`Image Topic` 选 `/camera/color/image_raw` 可看彩色画面作对照。

仓库内自带一份可直接加载的 rviz 配置：

```bash
rviz2 -d <DEMO_DIR>/OrbbecSDK_ROS2/orbbec_camera/rviz/pointcloud.rviz
```

---

## 7. 一键脚本

```bash
bash <DEMO_DIR>/tools/run_depth_demo.sh
```

脚本会：source 环境 → 后台启动 `dabai.launch.py` → 等待约 8 秒 → 同时打开 `depth_read.py --show` 和 `rviz2`。
可追加参数透传给 `depth_read.py`，例如：

```bash
bash <DEMO_DIR>/tools/run_depth_demo.sh --every 5 --roi 20
```

---

## 8. 常见问题

| 现象 | 原因 / 处理 |
|---|---|
| `depth_read.py` 只打印 `listening ...`，无后续 | 相机节点没在跑（无发布者）。先启动第 4 步，并用 `ros2 topic hz` 确认。 |
| `lsusb` 看不到相机 | 换 USB 口/线，避免劣质 hub；优先直插主板 USB2.0 口。 |
| 打开设备权限不足 / 找不到设备 | 第 2 步 udev 规则没装或没拔插相机。 |
| 启动崩溃（segfault，日志见 `~/Log/camera_crash_stack_trace_*.log`） | 先 `pkill -9 -f component_container` 再重启；确认没有第二个进程占用相机。 |
| `ros2 topic list` 报 `RuntimeError: !rclpy.ok()` | ros2 守护进程异常：`ros2 daemon stop` 后重试（或 `ros2 --no-daemon topic list`）。 |
| 掉帧/图像卡顿 | USB2.0 带宽限制，降低帧率或关闭多余流：`depth_fps:=15 color_fps:=15 enable_ir:=false`。 |
| `Failed to set 2035 ...unknown error` | 激光/LDP 设置相关，**不影响出图**，可忽略。 |
| 彩色与深度对象对不齐 | 启动加 `depth_registration:=true`。 |

---

## 9. 参考：坐标系 (TF)

- 启动后会发布静态 TF：`ir → depth`、`color → depth`、`depth → depth`。
- rviz2 里 `Fixed Frame` 用 `camera_link` 即可；所有相机坐标系都在 `/tf_static` 中。
- 查看：`ros2 run tf2_ros tf2_echo camera_link camera_depth_frame`
