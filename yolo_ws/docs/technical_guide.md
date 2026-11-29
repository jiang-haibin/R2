# YOLO GPU 检测：配置、硬件加速与 ROS 2 调用

面向第一次接触 NCNN 的队友。本文对应上位机3，2026-10-01 整理；采用 Ubuntu 22.04、ROS 2 Humble、Radeon 780M。目录与 ROS 包都叫 `yolo_ws`，旧 `yolo_gpu_ws` 名称退出当前流程。

## 1. 先认识这几层

**YOLO 决定识别什么，NCNN 执行神经网络，Vulkan 把计算交给 AMD 核显，ROS 2 把结果交给其他机器人节点。**

| 名称            | 在本项目中负责什么                                                                      | 常见误解                                     |
| --------------- | --------------------------------------------------------------------------------------- | -------------------------------------------- |
| YOLOv8／YOLO11n | YOLOv8 为当前比赛模型方向；YOLO11n 是已部署的链路测试模型，均可输出类别、置信度与矩形框 | 软件能运行不代表已学会天石／地石             |
| `.pt` 权重    | PyTorch 使用的训练产物，也作为转换来源                                                  | 当前 GPU 检测入口不能直接用它                |
| PNNX            | 把 PyTorch 模型转换为 NCNN 模型的工具                                                   | 它不是运行时的 ROS 节点                      |
| NCNN            | 腾讯开源的神经网络推理引擎，读取转换后的模型                                            | 不要求 NVIDIA 显卡，也不是一个新的 YOLO 模型 |
| Vulkan          | 跨厂商的 GPU 接口，本机通过已有 Mesa RADV 驱动使用 780M                                 | 没有 CUDA 不等于不能使用 GPU                 |
| FP16            | 在已支持的计算环节使用 16 位浮点存储／运算                                              | 不是识别置信度，也不代表误差必然为零         |
| ROS 2           | 图像、检测结果、状态和服务的通信与启动框架                                              | 它不会自动把普通 Python 脚本变成 ROS 节点    |

NCNN 提供 CPU 与 Vulkan GPU 后端，PNNX 是其模型转换工具；本项目只开放已选定的 GPU FP16 推理路径。[NCNN 官方项目](https://github.com/Tencent/ncnn)介绍了引擎和转换流程，[Ultralytics NCNN 文档](https://docs.ultralytics.com/integrations/ncnn/)说明了 `device="vulkan:0"` 的调用方式。在线文档会更新，本文命令针对下表冻结版本。

```mermaid
flowchart LR
    A[训练得到 best.pt] --> B[PNNX 导出 NCNN 模型]
    B --> C[NCNN 加载模型]
    D[相机或 ROS 图像] --> E[缩放和前处理]
    E --> C
    C --> F[Vulkan 调用 Radeon 780M FP16]
    F --> G[后处理与原图像素框]
    G --> H[ROS 2 检测话题]
```

训练和部署分开：在合适的训练机完成比赛模型训练，把 `best.pt` 带到上位机转换。2026-10-01 用户表示比赛应该会用 YOLOv8，因此当前比赛模型方向记为 **YOLOv8，具体 n／s 等规模尚未选定**。上位机3当前已部署模型仍是官方 YOLO11n COCO 通用模型，可以验证 bus、person 等类别，**尚未实测比赛 YOLOv8 权重，也未验收天石／地石识别**。

## 2. 本机采用怎样的硬件加速

上位机3 CPU 为 Ryzen 7 8845HS，GPU 为 Radeon 780M。当前 NCNN 通过 Vulkan 选择设备 `vulkan:0`，并核对 GPU 的 PCI 标识 `1002:1900`，防止误用软件 Vulkan 设备。启动失败会报错退出，不人工或自动切到 CPU 检测。

加载模型前明确打开 NCNN 的 `use_fp16_packed`、`use_fp16_storage`、`use_fp16_arithmetic`，并在预热后核验 Vulkan 和 FP16 设置。固定 batch=1、640×640、`rect=False`，NCNN／PyTorch 四线程、OpenCV 一线程。`half=False` 是当前格式转换的设置，运行时的 FP16 开关另由推理核心控制。

CPU 仍负责相机取流、缩放、部分后处理、进程通信和 ROS 发布。GPU 加速释放的是一部分计算负担，不能理解成“CPU 占用为零”。核显还与 CPU 共享内存和整机功耗。

2026-09-30 的旧入口不限频摄像头对照，含取流、检测和桌面显示：

| 原入口                         | 实测 FPS | 进程 CPU 等效逻辑核 |
| ------------------------------ | -------- | ------------------- |
| 原 CPU CLI，实际八线程，已退役 | 25.64    | 7.80                |
| 原 GPU FP16，四线程            | 28.10    | 1.95                |

这是选择 GPU FP16 的历史依据，**不是本次 ROS 接口的性能承诺**。等效核是进程 CPU 秒除以墙钟秒；不同线程数、场景和显示代码限制了对比结论。ROS 包增加了图像传输与消息发布，实际频率还取决于相机、输入尺寸和并行任务。历史原始数据保存在上位机的 `/home/rc/robot_data/deployment/` 与本机 QA 归档。

## 3. 目录与环境

```text
~/yolo_ws/
├── README.md                    快速开始
├── docs/technical_guide.md      本文
├── src/yolo_ws/                 ROS 包、launch、默认参数与推理核心
├── scripts/                    构建、环境检查、导出及普通 Python 入口
├── examples/                   下游订阅示例
├── tests/                      接口验证工具
├── models/                     .pt 来源及导出的 NCNN 模型目录
├── samples/                    官方样例图像
├── config/                     独立 Ultralytics 设置
├── deployment/                 冻结版本、包来源和环境创建工具
├── runs/                       手动图像入口输出
└── build/ install/ log/         colcon 生成内容
```

旧零散 MD、测试日志、诊断工具和过程目录移出当前工作空间，位于 `/home/rc/robot_data/deployment/yolo-history-20261001/`。模型和样例保留在当前工作空间。

**ROS 与推理使用两套 Python 环境：**系统 Python 负责 `rclpy`、`cv_bridge` 和标准消息；`~/.venvs/yolo11-ncnn` 负责 Ultralytics、NCNN 与 PNNX。ROS 节点通过本机 socket 调用 GPU 子进程。这样不用把 ROS 的 NumPy／OpenCV 强行混入推理环境；代价是图像有一次进程间传输。

| 推理环境依赖         | 已核实版本             |
| -------------------- | ---------------------- |
| Python               | 3.10.12                |
| PyTorch／torchvision | 2.10.0+cpu／0.25.0+cpu |
| Ultralytics          | 8.4.47                 |
| NCNN／PNNX           | 1.0.20260526／20260526 |
| NumPy／OpenCV wheel  | 1.26.4／4.11.0.86      |

CPU 版 PyTorch 仍是导出和包装层的依赖，看到 `+cpu` 或 `torch.cuda.is_available() == False` 属于当前环境的正常状态。真正的神经网络检测由 NCNN Vulkan 执行。已退役的是独立 CPU 推理版本。

`yolo11-ncnn` 是已有虚拟环境的目录名，不限制模型必须为 YOLO11。Ultralytics 同一套 `YOLO()` API 支持 YOLOv8；本项目转换脚本读取传入的 `.pt`，ROS 节点读取指定 NCNN 目录和模型类别，不把比赛类别写死为 COCO。YOLOv8 检测模型可沿用这套接口，但正式切换前仍须验证实际权重。[YOLOv8 官方说明](https://docs.ultralytics.com/models/yolov8/)列出了检测模型和训练／导出支持。

## 4. 配置教程

### 4.1 上位机3已经部署好的环境

在普通新终端执行，不需要先激活推理虚拟环境：

```bash
source ~/yolo_ws/scripts/activate_ros.sh
ros2 pkg prefix yolo_ws
ros2 pkg executables yolo_ws
bash ~/yolo_ws/scripts/check_environment.sh
```

包应解析到 `~/yolo_ws/install/yolo_ws`，可执行节点为 `detector`。检查脚本核验实际 GPU FP16、bus 样例、ROS 消息和系统 `cv_bridge`，不安装或升级依赖。

修改 ROS 源码或 launch 后构建：

```bash
bash ~/yolo_ws/scripts/build_ros.sh
source ~/yolo_ws/scripts/activate_ros.sh
```

### 4.2 在另一台同条件 Ubuntu 电脑重新配置

先准备 ROS 2 Humble 和可用的 Vulkan GPU 驱动，再复制工作空间中的 `src`、`scripts`、`docs`、`examples`、`tests`、`models`、`samples`、`deployment`。不要把旧 `build/install/log` 或整个虚拟环境当作可直接移植的软件包。

本项目所需 ROS 消息和系统图像依赖：

```bash
sudo apt-get install --no-install-recommends \
  ros-humble-vision-msgs ros-humble-cv-bridge \
  python3-colcon-common-extensions python3-numpy python3-opencv
```

上位机3本次仅新增缺失的 `ros-humble-vision-msgs`，其他依赖原已存在。新机器安装前应核对 ROS 和系统版本；本次未重新验证一台干净机器上的完整安装。

创建独立推理环境并构建 ROS 包：

```bash
bash ~/yolo_ws/scripts/setup_environment.sh
bash ~/yolo_ws/scripts/build_ros.sh
source ~/yolo_ws/scripts/activate_ros.sh
bash ~/yolo_ws/scripts/check_environment.sh
```

创建脚本使用 `deployment/bootstrap/virtualenv.pyz` 和 `deployment/requirements-lock.txt`，先从 PyTorch 官方 CPU wheel 源装配对应 PyTorch，再安装完整冻结依赖；需要联网。已有 `~/.venvs/yolo11-ncnn` 时停止，避免覆盖。只有冻结清单不等于已经备齐离线 wheel。

换 GPU 或电脑后必须重新核对 Vulkan 设备和 PCI 标识。当前代码明确绑定已验证的 780M，不承诺任何显卡都能直接使用。不要为本方案盲装 CUDA 或 ROCm。

### 4.3 修改检测参数

默认配置文件：`~/yolo_ws/src/yolo_ws/config/detector.yaml`。常用参数如下：

| 参数                         | 默认值                                  | 含义                                                             |
| ---------------------------- | --------------------------------------- | ---------------------------------------------------------------- |
| `input_mode`               | `camera`                              | `camera` 直开相机；`topic` 订阅 ROS 图像；`video` 回放文件 |
| `camera`                   | 字符串`"0"`                           | 相机编号或`/dev/video*`、`/dev/v4l/by-id/...` 路径           |
| `image_topic`              | `/camera/image_raw`                   | topic 模式订阅的`sensor_msgs/Image` 话题                       |
| `model`                    | `~/yolo_ws/models/yolo11n_ncnn_model` | NCNN 模型目录，不能直接填`.pt`                                 |
| `conf`                     | 0.25                                    | 置信度下限，范围 (0,1]                                           |
| `fps`                      | 0.0                                     | 0 为不限频，正数为检测上限，单位 Hz；采集仍持续                  |
| `max_frame_age_ms`         | 500.0                                   | 处理前、发布前的图像过期过滤阈值；0 关闭过滤                     |
| `show`                     | false                                   | 显示标注窗口，仅桌面终端可启用                                   |
| `publish_annotated`        | false                                   | 发布 JPEG 标注预览；开启会增加画图与编码成本                     |
| `capture_width/height/fps` | 640／480／30.0                          | camera 模式的采集请求，实际值由设备协商                          |
| `frame_id`                 | `camera_optical_frame`                | 直开相机的图像坐标系名称；topic 模式沿用输入值                   |
| `max_frames`               | 0                                       | 0 为持续运行；正数处理指定帧数后退出，供检查使用                 |

表中参数在启动时读取，运行中不接受 `ros2 param set`；暂停／恢复用下一节服务。参数优先级是“显式 launch 参数 > YAML > 节点默认值”。YAML 没有写出的参数使用节点默认值。500 ms 是当前默认过滤设置，**比赛视觉时效尚未定值，需随运动速度和任务要求验收**。

topic 模式保留输入时间戳，要求相机节点和检测节点使用一致的时钟。零时间戳无法计算年龄，当前不会据此过滤；任务系统应拒绝无效或过期的结果。camera 模式使用主机读到图像时的 ROS 时间，不是传感器硬件曝光时间。

## 5. 启动和调用

### USB 相机直接检测

```bash
source ~/yolo_ws/scripts/activate_ros.sh
ros2 launch yolo_ws yolo.launch.py
```

默认没有窗口、不保存视频，发布检测话题，不限频。桌面看画面：

```bash
ros2 launch yolo_ws yolo.launch.py show:=true
```

SSH 短测或显式限频：

```bash
ros2 launch yolo_ws yolo.launch.py show:=false max_frames:=50
ros2 launch yolo_ws yolo.launch.py fps:=10.0 conf:=0.35
```

直接节点调用也支持：

```bash
ros2 run yolo_ws detector --ros-args -r __ns:=/yolo \
  -p input_mode:=camera -p fps:=0.0
```

选择其他相机时优先用 `ros2 launch ... camera:=1` 或设备路径；`camera` 是字符串参数，在 YAML 中将数字编号写成带引号的字符串。

### 调用已有 ROS 相机

已经有相机节点时，检测节点不要重复打开同一 USB 相机：

```bash
ros2 launch yolo_ws yolo.launch.py \
  input_mode:=topic image_topic:=/camera/image_raw
```

输入必须是原始 `sensor_msgs/msg/Image`，`cv_bridge` 转换为 BGR8；不是 `CompressedImage`。图像订阅采用 best effort、深度 1，兼容常见传感器 QoS；它不保证每帧必达，调用方应持续发布图像流。每次只保留最新待处理图像，处理不过来时覆盖等待图像。

### 话题和服务

| 默认接口                       | ROS 类型                             | 用途                                                                                   |
| ------------------------------ | ------------------------------------ | -------------------------------------------------------------------------------------- |
| `/yolo/detections`           | `vision_msgs/msg/Detection2DArray` | 检测结果，可靠传输、深度 1                                                             |
| `/yolo/status`               | `std_msgs/msg/String`，JSON 内容   | GPU 后端、运行／暂停／错误状态、帧数、结果年龄、丢帧统计、类别表；每秒发布，保留最近值 |
| `/yolo/image_raw`            | `sensor_msgs/msg/Image`            | camera／video 模式可供其他节点订阅的采集图像，best effort、深度 1                      |
| `/yolo/annotated/compressed` | `sensor_msgs/msg/CompressedImage`  | 开启`publish_annotated` 后的 JPEG 预览，best effort、深度 1                          |
| `/yolo/set_enabled`          | `std_srvs/srv/SetBool`             | `false` 暂停推理，`true` 恢复；相机采集仍可继续                                    |

topic 模式不会再发布 `/yolo/image_raw`。`ros2 run` 默认无命名空间时接口是 `/detections` 等，所以示例显式设置 `/yolo`；launch 自动设置此命名空间。

另一终端查看接口：

```bash
source ~/yolo_ws/scripts/activate_ros.sh
ros2 topic echo /yolo/detections --once
ros2 topic hz /yolo/detections
ros2 topic echo /yolo/status --once
ros2 service call /yolo/set_enabled std_srvs/srv/SetBool "{data: false}"
ros2 service call /yolo/set_enabled std_srvs/srv/SetBool "{data: true}"
```

暂停后不发布旧的在途结果；恢复后等待新图像。topic 模式没有图像时状态为 `waiting_for_image`。`available=true` 只表示当前 GPU 组件没有报告错误，不能替代检测结果的时间戳检查。空 `detections` 数组表示这一帧没有目标，不等于节点没工作。

### 其他节点怎样读结果

```bash
source ~/yolo_ws/scripts/activate_ros.sh
/usr/bin/python3 ~/yolo_ws/examples/detection_subscriber.py
```

示例展示 Python 回调。每个 `Detection2D` 的 `results[0].hypothesis.class_id` 为类别名称，例如 `person`；`score` 为置信度。框中心是 `bbox.center.position.x/y`，宽高是 `bbox.size_x/size_y`，**坐标以原图左上角为原点，x 向右、y 向下，单位像素**，不是缩放后的 640×640 坐标。数组和每个检测沿用同一输入 `header`。

当前没有目标跟踪 ID，也没有估计三维位姿。不要使用消息内默认 `pose` 当作物体位置。抓取和精对位还需要相机标定、深度或几何估计、相机到机器人外参及任务级时效检查。

使用 `Ctrl+C` 结束 launch；节点会关闭推理子进程并释放相机。启动配置错误、GPU 缺失、推理进程失败或相机断开会报错退出，由任务系统处理视觉不可用。

## 6. 换比赛模型

### Windows 训练与路径迁移

当前比赛方向为标准 Ultralytics YOLOv8 **detect** 模型，例如 `yolov8n.pt` 或 `yolov8s.pt` 起训；具体规模由比赛数据精度和上位机实测负载决定。YOLOv8 是模型系列名，`ultralytics 8.4.47` 是软件包版本，两者不是同一个版本号。Windows 训练端建议使用当前冻结的 Ultralytics 版本；训练用 CUDA 版 PyTorch 可以，上位机格式转换使用 CPU 版 PyTorch，不需要复制 Windows 虚拟环境。

`.pt` 会保存模型、权重和训练参数，其中可能包含 Windows 数据集或输出目录路径。普通推理及本项目当前 NCNN 导出不需要原训练数据集，不用在 Linux 复现 D 盘目录，也无需手动删除权重里的路径。当前加载器还处理了 WindowsPath／PosixPath 跨平台兼容。若在上位机继续训练或运行数据集验证，则需要复制对应数据集并改用 Linux 的 `data.yaml` 路径。自定义网络层或不同 YOLO 仓库保存的 `.pt` 仍可能需要相应代码，不能仅凭扩展名认定兼容。[保存实现](https://github.com/ultralytics/ultralytics/blob/v8.4.47/ultralytics/engine/trainer.py)、[加载实现](https://github.com/ultralytics/ultralytics/blob/v8.4.47/ultralytics/nn/tasks.py)可核对这些行为。

### 在上位机转换并接入 ROS

先把新权重保存到独立版本目录，例如 `~/yolo_ws/models/skyblock_v1/best.pt`，然后：

```bash
source ~/yolo_ws/scripts/activate_ncnn.sh
python ~/yolo_ws/scripts/export_model.py \
  --weights "$HOME/yolo_ws/models/skyblock_v1/best.pt"
```

生成 `best_ncnn_model/`，包含网络结构 `.param`、权重 `.bin` 和类别等元数据。脚本拒绝覆盖已存在的导出目录。先检查样例，再用于 ROS：

```bash
python ~/yolo_ws/scripts/predict_ncnn.py \
  --source /path/to/test.jpg \
  --model "$HOME/yolo_ws/models/skyblock_v1/best_ncnn_model"
deactivate
source ~/yolo_ws/scripts/activate_ros.sh
ros2 launch yolo_ws yolo.launch.py \
  model:="$HOME/yolo_ws/models/skyblock_v1/best_ncnn_model"
```

当前接口针对普通矩形框的 detect 模型，不支持直接换成分割、姿态或旋转框任务。换模型后重新验收类别表、FP16 精度、距离／光照／遮挡、误检漏检和定位并行负载，不能沿用 COCO 模型的结论。

## 7. 排查顺序

| 现象                            | 先检查什么                                                                       |
| ------------------------------- | -------------------------------------------------------------------------------- |
| `Package 'yolo_ws' not found` | 是否构建、是否在该终端 source`activate_ros.sh`                                 |
| 相机打不开                      | 是否被其他进程占用；`ls -l /dev/v4l/by-id/`；编号和权限是否改变                |
| topic 模式没有结果              | 图像类型／话题名／QoS／时钟；看`/yolo/status` 是否等待图像或增加过期计数       |
| GPU 初始化失败                  | 看启动错误和`check_environment.sh`；检查 Radeon ICD、render 节点权限和模型目录 |
| 报 NumPy／OpenCV 错误           | 是否错误地在推理虚拟环境运行 ROS 节点；用普通新终端重新 source ROS               |
| 有结果但帧率低                  | 看输入频率、推理耗时、过期计数；关闭画图、JPEG 预览和不必要订阅，再测并行负载    |
| 识别不到天石／地石              | 当前通用模型没学会比赛类别，应训练对应模型并验证                                 |

基础接口可用不代表比赛验收通过。后续重点是比赛权重精度、相机标定、真实定位并行和完整机器人流程；下位机继续负责电机闭环与失联安全。

ROS 启动命令的通用语法可参考 [ROS 2 Humble launch 官方说明](https://docs.ros.org/en/ros2_documentation/humble/How-To-Guides/Launch-file-different-formats.html)，检测消息属于 [ROS vision_msgs 标准消息包](https://index.ros.org/p/vision_msgs/)。
