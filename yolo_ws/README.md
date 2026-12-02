# yolo_ws：上位机3 YOLO GPU 检测

2026-10-01 整理。**目录和 ROS 2 包均为 `yolo_ws`，固定 NCNN＋Vulkan GPU FP16，默认不限频。**队友请先看 [配置、硬件加速与接口教程](docs/technical_guide.md)。

## ROS 2 启动

在上位机普通新终端执行：

```bash
source ~/yolo_ws/scripts/activate_ros.sh
ros2 launch yolo_ws yolo.launch.py
```

桌面显示画面：`ros2 launch yolo_ws yolo.launch.py show:=true`。默认不显示窗口、不保存视频。已有 ROS 相机节点时，订阅其图像：

```Shell
ros2 launch yolo_ws yolo.launch.py \
  input_mode:=topic image_topic:=/camera/image_raw
```

另一个同样加载环境的终端读取检测或控制检测开关：

```bash
ros2 topic echo /yolo/detections --once
ros2 service call /yolo/set_enabled std_srvs/srv/SetBool "{data: false}"
ros2 service call /yolo/set_enabled std_srvs/srv/SetBool "{data: true}"
```

检测消息为 `vision_msgs/Detection2DArray`：类别、置信度、原图像素框及输入时间戳。它不提供三维位置。完整参数、QoS、下游订阅示例、模型转换与排查方法均在教程中。

## 配置与维护

```bash
bash ~/yolo_ws/scripts/build_ros.sh
bash ~/yolo_ws/scripts/check_environment.sh
```

ROS 参数文件位于 `src/yolo_ws/config/detector.yaml`；GPU 推理依赖位于 `~/.venvs/yolo11-ncnn`。ROS 使用系统 Python，节点自行调用独立 GPU 子进程。CPU 检测版本已退役，GPU 环境中用于导出和包装层的 CPU 版 PyTorch 保留。

需要普通 Python 摄像头检查时使用 `bash ~/yolo_ws/scripts/test_camera.sh`；机器人节点接入优先使用 ROS 2 接口。2026-12-01 用户确认比赛模型方向改定为 **YOLO11**（优先验证 `yolo11n`，覆盖 2026-10-01 暂定的 YOLOv8 提法）；现有已部署的官方 COCO `YOLO11n` 仅用于链路测试。比赛专用 `YOLO11` 权重可直接沿用已跑通的 `.pt` → NCNN → GPU FP16 → ROS 2 流程，实际比赛数据集精度、标定和定位并行仍待验证。

2026-10-01 实机已通过构建、图像话题检测、时间戳及像素框、JPEG 预览、暂停恢复、过期过滤、真实相机 20 帧与桌面显示模式 5 帧检查；退出后相机释放，缺模型时返回错误。新机完整重装和整车并行仍未验收。

旧过程说明与工具已移出日常目录，上位机归档在 `/home/rc/robot_data/deployment/yolo-history-20261001/`；本机保留在 `archive/`、`qa/`。本次实测原始记录位于上位机 `/home/rc/robot_data/deployment/yolo-ros2-staging-20261001/`。
