# DaBai 深度相机使用说明

适用环境：上位机3，用户rc，工作空间 `/home/rc/depth_ws`，ROS 2 Humble。2026-10-01已验证彩色、原始深度、深度读取脚本和可选点云。

## 1. 日常启动

> **环境加载约定（2026-11-25 规范）**：上位机 `~/.bashrc` 保持干净，不自动 `source` ROS 或工作空间；`start_camera.sh` 已内置环境加载，其余调试终端统一先执行 `source ~/depth_ws/scripts/activate_ros.sh`（默认切入实机域 `ROS_DOMAIN_ID=81`、`ROS_LOCALHOST_ONLY=1`）。

在上位机打开两个终端。终端 1 启动相机，并保持该终端运行：

```bash
bash ~/depth_ws/scripts/start_camera.sh
```

看到设备连接信息后，再运行终端 2。正常设备信息包含：

```text
Device DaBai connected
Serial number: AU1472200CR
Firmware version: RD2434
```

默认开启彩色与原始深度，关闭 IR 与点云。一个相机只启动一个驱动实例。启动脚本使用系统 ROS 环境并固定本机序列号。

终端 2 加载环境并打印深度：

```bash
source ~/depth_ws/scripts/activate_ros.sh
/usr/bin/python3 ~/depth_ws/scripts/depth_read.py
```

`activate_ros.sh` 已自动设置 `PYTHONNOUSERSITE=1` 并加载系统 Humble 与 `depth_ws`，避免 Conda 或推理虚拟环境干扰 ROS 依赖。读取脚本只订阅话题，必须先有相机驱动在发布数据。

## 2. 如何读输出

本次实测的一行输出：

```text
#15 640x400 | center(320,200)=1674 mm | min=1674 max=1692 mean=1674.1 mm valid=441/441
```

| 字段             | 含义                                                |
| ---------------- | --------------------------------------------------- |
| #15              | 收到第15帧；默认每15帧打印一次                      |
| 640x400          | 当前深度图宽度和高度                                |
| center(320,200)  | 图像几何中心单个像素的深度，单位mm                  |
| min / max / mean | 中心邻域内非零深度的最小值、最大值、平均值，单位mm  |
| valid=441/441    | 邻域有效像素数/总像素数；默认半径10像素，区域21×21 |

深度0表示无效；`no valid depth in ROI`表示该邻域没有有效深度。该脚本读取画面中心，不会自动寻找篮筐柱；中心读数不等于目标柱、柱轴或篮筐中心距离。

例如，改为每 5 帧打印一次，并使用半径 20 像素的中心邻域（在同一已 `source ~/depth_ws/scripts/activate_ros.sh` 的终端中执行）：

```bash
/usr/bin/python3 ~/depth_ws/scripts/depth_read.py --every 5 --roi 20
```

`--every`应为正整数，`--roi`应为非负且适合当前图像大小。默认参数已经实测；扩大区域可能把背景混入统计。

## 3. 查看深度图

在上位机桌面环境的终端 2 执行：

```bash
source ~/depth_ws/scripts/activate_ros.sh
/usr/bin/python3 ~/depth_ws/scripts/depth_read.py --show
```

需要调整颜色显示范围时，例如显示 0–5000 mm：

```bash
/usr/bin/python3 ~/depth_ws/scripts/depth_read.py --show --range 5000
```

`--range`只是可视化颜色映射上限，不能扩大硬件量程，也不是量程测试结果。显示需要桌面和OpenCV；无桌面的普通SSH终端使用不带 `--show` 的读取命令。退出用终端里的Ctrl+C，当前脚本没有处理q键退出。

## 4. 查看点云

如果终端1已在运行相机，先在该终端按Ctrl+C停止，再启用点云启动：

```bash
bash ~/depth_ws/scripts/start_camera.sh enable_point_cloud:=true
```

在有桌面且安装 RViz2 的另一终端执行：

```bash
source ~/depth_ws/scripts/activate_ros.sh
rviz2
```

在RViz中按以下顺序设置：

1. `Global Options → Fixed Frame`设为 `camera_depth_optical_frame`。
2. `Add → PointCloud2`，Topic选 `/camera/depth/points`。
3. Reliability Policy选 `Best Effort`，Position Transformer选 `XYZ`。
4. Color Transformer选 `FlatColor`，Size (m)可先设为 `0.01`。
5. 需要看图像时，另添加Image显示，Topic选 `/camera/depth/image_raw` 或 `/camera/color/image_raw`；Reliability Policy也可设为Best Effort。

这是默认未配准配置下的点云坐标系；点云坐标单位是米。点云发布已实测，GUI显示路径尚未做远程界面验收。

## 5. 关闭与重新启动

在读取脚本终端按Ctrl+C停止订阅，在相机终端按Ctrl+C停止驱动；RViz可关闭窗口。改变相机启动参数时，先停掉原驱动，再重新启动。

SDK退出后可能没有恢复同机RGB端的uvcvideo绑定，导致其 `/dev/video2`、`/dev/video3` 消失。如果之后需要改用V4L2采集同机RGB，可重新插拔该相机恢复。日常ROS采集使用上面的启动入口，不直接依赖 `/dev/video2`。

## 6. 常用话题与检查

| 话题                      | 用途                                   |
| ------------------------- | -------------------------------------- |
| /camera/depth/image_raw   | 640×400、16UC1原始深度，单位mm，0无效 |
| /camera/color/image_raw   | 640×480、rgb8彩色图                   |
| /camera/depth/camera_info | 深度内参                               |
| /camera/color/camera_info | 彩色内参                               |
| /camera/depth/points      | 可选点云；需启用enable_point_cloud     |

相机启动后，可在另一个终端查看：

```bash
source ~/depth_ws/scripts/activate_ros.sh
ros2 topic list
ros2 topic hz /camera/depth/image_raw
ros2 topic echo /camera/depth/camera_info --once
```

`ros2 topic hz`会持续运行，用Ctrl+C退出。本次短时实测深度约29 Hz、彩色约30 Hz，作为当前配置的参考。

| 现象                              | 处理                                                                                 |
| --------------------------------- | ------------------------------------------------------------------------------------ |
| 提示找不到orbbec_camera包         | 执行 `source ~/depth_ws/scripts/activate_ros.sh`；用 `ros2 pkg prefix orbbec_camera` 确认路径 |
| 读取脚本只有listening，没有数据   | 检查终端1驱动是否仍在运行；确认话题和ROS_DOMAIN_ID一致                               |
| 点云没有数据                      | 确认驱动启动时加入enable_point_cloud:=true；默认入口关闭点云                         |
| RViz提示坐标系不存在              | 先启动驱动，再核对Fixed Frame与点云的frame_id                                        |
| 设备找不到或已被占用              | 检查USB连接和序列号，只运行一个相机驱动实例                                          |
| Python提示缺少rclpy或其他环境冲突 | 使用本文系统Python命令；需要时source ~/depth_ws/scripts/activate_ros.sh加载系统ROS   |
| 启动提示Failed to set 2035        | 本次两次验收仍持续出图；该属性是红外长曝光，设置失败应保留日志，不能据此认定它已生效 |

脚本默认使用实机统一的 `ROS_DOMAIN_ID=81`（`ROS_LOCALHOST_ONLY=1`），且会继承显式导出的 `ROS_DOMAIN_ID`；读取、RViz 和其他 ROS 节点应使用相同域号。历史独立验收曾用过 91 域，日常操作不必改为 91。

## 7. 使用边界

当前深度图是原始深度视角，未与彩色图配准，不能直接把彩色检测框的像素用于原始深度取值。RGB/深度配准、时间同步、篮筐柱识别、相机到投篮机构的外参及毫米横向偏移，需要后续实现和验收。

1674 mm是本次固定场景中的观测值，未使用尺量真值；它不是最大量程或精度结论。实际可用距离应按目标柱材料、工作距离和照明条件实测，毫米单位不代表毫米级精度。

详细构建、依赖、权限与实测日志索引见同目录 `README.md`。需要重编译时执行 `bash ~/depth_ws/scripts/build_ros.sh`；日常使用不需要重复构建。
