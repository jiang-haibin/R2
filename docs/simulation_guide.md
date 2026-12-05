# R2 仿真环境搭建

2026-12-02 已在上位机3接通模拟 MCU 与平面理想底盘。当前雷达光心距轮下行驶面 60 cm，速度由 MCU 仲裁后送入 Gazebo，反馈使用 `/sim/chassis/odom`。下面的底盘设计按对应日期阅读。[启动与操作](../r2_sim_ws/README.md#mcu-通信与理想底盘)

初次编写：2026-09-30。最近更新：2026-12-02。

目标环境为**上位机3，Ubuntu 22.04.5 + ROS 2 Humble**。工作空间为 `/home/rc/r2_sim_ws`。对应本仓库中的 `r2_sim_ws/` 目录。

**当前优先推进。** 2026-11-23 用户确认 R2 整车尚未完成。首轮先验收 Gazebo、ROS 2 桥接、时钟、三维点云和 IMU，再录一份包并回放（第 3～6 节、第 13 节）。随后用简化底盘和教学场地验证 A 到 B，待机械参数明确后更新模型和外参。场景、桥接配置和统一启动入口已同步到上位机3，当前运行证据见第 16 节。

2026-11-24 用户将当前仿真任务收敛到比赛场地上的单雷达手动扫图和定位误差测试。国赛 V3 场景、虚拟 MID-360 与 FAST-LIO2 已在上位机3联调，使用入口和实测数据见 [国赛场地 MID-360 手动扫图](../r2_sim_ws/README.md)。

## 阅读导航

- 第 1～2 节：理解仿真、确认当前事实和技术路线。
- 第 3～6 节：检查环境、安装基础组件、运行附带传感器示例。
- 第 7～8 节：让小车移动，制作 R2 和场地模型、导航地图。
- 第 9～11 节：验证 MID-360 插件，接入 IMU、定位和导航。
- 第 12～15 节：任务流程、录包回放、性能、排障与验收。
- 第 16 节：官方资料与候选第三方项目。

## 1. 仿真到底替代了什么

真车上，上位机向下位机发送指令，下位机驱动机构，传感器反馈观测。仿真中，用软件计算机器人的运动和传感器读数，让上位机程序能提前接受测试。

```text
任务程序 → 导航/控制程序 → 仿真底盘 → 虚拟机器人在场地中移动
                  ↑                         ↓
              估计的位置 ← 定位程序 ← 虚拟点云 + 虚拟 IMU

仿真器还知道准确位置（ground truth），用于对照误差。
测试定位算法时，不把这份准确位置当成算法的观测输入。
```

初期调试导航时，可以暂时用准确位置替代定位输出，但必须标明“理想定位模式”。它与“传感器定位模式”是两个不同的测试条件。

### 1.1 常见词汇

| 名称 | 在本项目中负责什么 |
| --- | --- |
| Gazebo | 计算运动、碰撞和模拟传感器数据的仿真软件 |
| ROS 2 | 让传感器、算法、控制等程序传递消息的基础框架 |
| RViz | 查看模型、点云、坐标和路径；它本身不负责物理仿真 |
| SDF / world | 描述虚拟世界、物体、传感器和物理参数的文件 |
| URDF / xacro | 描述机器人部件、关节和安装关系；xacro 用于复用和参数化 |
| Topic（话题） | 程序间传递一类数据的通道，如点云、IMU、速度指令 |
| ros_gz_bridge | 在 Gazebo 消息与 ROS 2 消息之间做转换的桥接程序 |
| TF | 机器人不同坐标系之间的位置与方向关系 |
| rosbag | 录制和重放 ROS 消息的数据文件 |
| FAST-LIO | 融合激光雷达和 IMU 的里程计/建图算法；不是完整导航系统 |
| Nav2 | 路径规划、运动控制、恢复等导航功能的组件集合 |

### 1.2 仿真适合回答的问题

- 指令和反馈接口能否连通，单位和坐标方向是否一致？
- 给定位置和地图后，规划路径是否穿过障碍，车身是否能够通过？
- 在设定的传感器模型下，定位是否连续，故障后程序是否进入预期状态？
- 雷达安装高度、俯角、车架和抱持物对几何视野有什么影响？
- 任务超时、动作失败、重试和取消是否会卡住流程？

实际反光、漏点、轮胎打滑、机构柔性、供电、线缆、网络丢包和抓取接触不能仅靠简化模型判定。仿真通过后仍需真实录包和整车试验。

## 2. 当前事实、方案和待确认项

### 2.1 已有事实与证据范围

| 项目 | 目前可以确认的内容 |
| --- | --- |
| 上位机3硬件 | 2026-09-21 核实 Ryzen 7 8845HS、AMD 集显、16GB 内存；容量和余量需到机重查 |
| 系统与 ROS | 项目记录为 Ubuntu 22.04.5、ROS 2 Humble；当前新终端需显式加载 ROS 环境 |
| MID-360 实机 | 2026-09-27 在 `~/livox_ws` 完成过约 35 秒取流，抽样点云约 10 Hz、IMU 约 200 Hz |
| 软件进度 | 上述记录不等于长期稳定、定位、导航或仿真已经完成 |
| 定位硬件方向 | MID-360 优先验证，Odin1 保留备选，尚未最终定型 |
| 比赛场地资料 | 仓库保留了既往规则页渲染图；原始 PDF 未在此前整理中保留，本次未重新核对尺寸 |

依据：[项目目标](goal.md)、[上位机架构](architecture.md)、[MID-360 驱动说明](../livox_ws/README.md)。这些是已有检查记录，不是本次重新登录机器得到的状态。

### 2.2 本文建议的版本组合

| 组件 | 初步选择 | 理由 |
| --- | --- | --- |
| 操作系统 | 延续上位机3 Ubuntu 22.04 | 避免为了入门仿真立即迁移现有传感器环境 |
| ROS 2 | Humble | 与已有环境一致 |
| Gazebo | Fortress | 官方兼容表中与 Humble 配对 |
| ROS/Gazebo 通信 | Humble 对应的 `ros_gz` | 使用配套二进制包，减少跨版本编译 |
| 第一阶段传感器 | Gazebo 通用三维雷达 + IMU | 先验证基础链路，不依赖第三方 MID-360 插件 |
| MID-360 仿真 | 第 9 节第三方插件作为候选 | 必须另行构建、检查数据并与实机录包对照 |

**版本维护边界：**2026-09-30 查到的官方时间表把 ROS 2 Humble 和 Gazebo Fortress 的支持结束时间均列为 **2027 年 5 月**。本路线适合接续当前环境开展初步验证；若项目维护跨过该日期，应提前评估独立环境中的 Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic，再验证传感器、插件和算法迁移成本。不要把“目前兼容”理解为覆盖整个后续赛季，也不要直接升级当前机器人系统。来源：[配对表](https://gazebosim.org/docs/latest/ros_installation/)、[Gazebo 生命周期](https://gazebosim.org/docs/latest/releases/)、[ROS 生命周期](https://github.com/ros2/ros2_documentation/blob/humble/source/Releases.rst)。

Fortress 的命令通常是 `ign gazebo`，库名中常出现 `ignition`；较新教程可能使用 `gz sim`。Gazebo Classic 11 与 Fortress 也不是同一个插件接口。本文示例统一针对 Fortress，避免混抄三套命令。

### 2.3 开始制作 R2 模型前要收集的信息

| 待确认信息 | 影响 |
| --- | --- |
| 底盘是差速、麦克纳姆、舵轮还是其他形式 | 决定是否能横移，以及运动模型和控制插件 |
| 车体长宽高、轮径、轮距、机构伸出范围 | 决定碰撞形状、可通过空间和导航 footprint |
| 初步质量、重心、转动惯量 | 决定动力学；第一版近似值要标明假设 |
| 雷达与 IMU 的安装位置、方向 | 决定坐标变换、视野和定位接入 |
| 场地规则版本、尺寸页和实测偏差 | 决定模型几何、作业点、禁行区域 |
| 首先验证导航流程还是定位算法 | 决定是否先使用理想位置，以及需要多真实的传感器 |

高位前倾是当前雷达安装试验方向；曾讨论的高度、角度不是已标定外参。相机型号未定，第一版不把特定相机参数写成实机配置。

## 3. 到机前与到机后的只读检查

本文的 Bash 命令在上位机3的 Ubuntu 终端执行，不是在本机 Windows PowerShell 执行。需要三维窗口时使用上位机的桌面终端或已经可用的远程桌面；普通 SSH 能执行命令，不等于具备 OpenGL 图形会话。

先核对上位机是否已有 Gazebo 和 ROS 桥接。需要新增系统包时，按第 4.1 节预览具体事务并按项目约束确认影响。

### 3.1 先查看现状

```bash
date --iso-8601=seconds
hostname
cat /etc/os-release
uname -m
free -h
df -h / "$HOME"
command -v python3
command -v ign
command -v gz
printenv ROS_DISTRO ROS_DOMAIN_ID ROS_LOCALHOST_ONLY RMW_IMPLEMENTATION
printenv DISPLAY WAYLAND_DISPLAY
```

预期系统为 Ubuntu 22.04、架构 `x86_64`。`python3` 应是 Ubuntu 系统 Python，而不是 Conda 解释器。机器人 ROS 构建使用 Ubuntu 的 Python；本机辅助 Python 检查才使用项目指定的 Windows `yolo11` 环境。

```bash
source /opt/ros/humble/setup.bash
ros2 pkg prefix rviz2
ros2 pkg prefix ros_gz_bridge
dpkg-query -W 'ros-humble-ros-gz*' 'libignition-gazebo6*' ros-humble-rviz2 ros-humble-rosbag2
```

缺包时部分命令会报找不到，这是检查结果。不要因 `gz sim` 可用就假定 Fortress 已经安装，也不要为了“统一”而卸载其他软件。记录已装版本，先判断是否有混装冲突。

### 3.2 看已有工作空间

```bash
ls -ld ~/livox_ws ~/manifold_ws ~/r2_ws ~/r2_sim_ws
```

`~/r2_sim_ws` 若已存在，先检查其用途和改动，再决定复用或另建目录；不要覆盖已有同名文件。`livox_ws` 是真实雷达环境，仿真不修改其雷达 IP、JSON 或默认启动方式。

AMD 集显能否以目标帧率运行本项目场景，当前没有实测结论。先运行小场景，再根据实际 CPU、GPU、内存及仿真速度判断，不先购买硬件。

## 4. 安装基础组件与建立独立工作空间

### 4.1 预览安装事务，再安装

以下适用于 Ubuntu 22.04、Humble 和已有 ROS 软件源。首轮使用 Fortress、DART、OGRE2 和 ROS 桥接。上位机所用二进制包将 Gazebo 查找的 DART 和 OGRE2 插件链接放在对应的 `-dev` 包里，需要随运行库安装。桌面主窗口还需要下列 Qt Quick 模块。已有的 RViz2 和 rosbag2 可以直接复用。若下载报 404，先刷新索引，再重新预演。

```bash
sim_packages=(
  ignition-tools libignition-gazebo6 libignition-gazebo6-plugins
  libignition-physics5-dartsim-dev libignition-rendering6-ogre2-dev
  ros-humble-ros-gz-bridge
  qml-module-qtquick-controls qml-module-qtquick-controls2
  qml-module-qtquick-dialogs qml-module-qtquick-layouts
)

# 先预览：检查是否意外移除软件或引入不匹配的 Gazebo 版本。
apt-get -s install --no-install-recommends --no-upgrade --no-remove "${sim_packages[@]}"

# 预览符合预期后执行；保留 apt 的事务确认输出。
sudo apt-get install --no-install-recommends --no-upgrade --no-remove "${sim_packages[@]}"
```

`--no-upgrade` 用于避免顺便升级已安装的所列软件包，不等于保证所有依赖都不会变化；以事务清单为准。依赖冲突时停在这一层排查，不执行 `apt upgrade`、通配符批量安装、自动修复删除或网上的一键环境脚本。

第一轮只需要仿真、可视化和录包。建底盘模型时再检查 `robot_state_publisher` 和 `xacro`，接入导航时再检查 Nav2。

### 4.2 建立目录

在确认目录可用于本任务后：

```bash
mkdir -p ~/r2_sim_ws/examples
```

后续按需加入模型与场景包。导航和任务复用 `r2_ws` 中对应的 `r2_nav`、`r2_task`，仿真专用配置或模拟执行器按需放在 `r2_sim_ws`：

```text
/home/rc/r2_sim_ws/
├── examples/                  # 本指南附带教学场景和桥接配置
└── src/
    ├── r2_description/        # 待建：R2 结构、关节、外参
    └── r2_simulation/         # 待建：场地、传感器和仿真启动

/home/rc/robot_data/sim/
├── bags/                      # 录包，不进入源码目录
└── records/                   # 环境版本、实验条件、结果
```

不要先创建这些空包再误认为系统已经具备导航能力。做到对应阶段时再实现其职责。

### 4.3 每个仿真终端都设置独立环境

在启动场景、检查话题、录包和回放的所有仿真终端统一加载仿真环境脚本（默认收敛 Humble、`livox_ws`、可选 `lio_ws`、`r2_sim_ws` 及 `ROS_DOMAIN_ID=87`、`ROS_LOCALHOST_ONLY=1`、`IGN_PARTITION=r2_sim_87`）：

```bash
source ~/r2_sim_ws/scripts/activate_ros.sh
```

若在尚未构建 `r2_sim_ws` 的全新机器上首次只验证第 5 节基础传感器场景，也须在**启动终端与所有观察终端**保持完全一致的十进制域号（禁止使用 `010` 等带前导零写法）、回环限制和 Gazebo 分区：

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=87
export ROS_LOCALHOST_ONLY=1
export IGN_PARTITION="r2_sim_${ROS_DOMAIN_ID}"
```

`ROS_DOMAIN_ID` 隔离 ROS 通信域；`ROS_LOCALHOST_ONLY=1` 适合首轮单机测试；`IGN_PARTITION` 隔离 Gazebo Transport。它们不能代替正确的启动文件，仿真 launch 仍不能启动串口桥、真实 Livox 驱动或真实执行机构服务。

若以后需要第二台机器连接仿真，应专门配置网络与通信域，再调整 localhost 限制。不同 ROS 发行版之间通信不能当成天然兼容。

## 5. 第一个可检查的传感器场景

本指南附带：

- [sensor_sandbox.sdf](../r2_sim_ws/examples/sensor_sandbox.sdf)：地面、方箱、墙和一个放在地面的传感器台。
- [bridge.yaml](../r2_sim_ws/examples/bridge.yaml)：将场景时钟、三维点云和 IMU 单向转为 ROS 2 消息。
- [sensor_sandbox.launch.py](../r2_sim_ws/examples/sensor_sandbox.launch.py)：从同目录加载场景和桥接，配置独立通信域，支持桌面和无窗口启动。

**全部几何尺寸、雷达采样数和角度都是教学值，不是比赛尺寸，也不是 MID-360 精确参数。**场景没有车轮、移动控制器、定位或导航节点，向它发布速度不会使它移动。

### 5.1 放置附件

首次部署时，将本目录 `examples/` 的三个文件放到同一目录：

```text
/home/rc/r2_sim_ws/examples/sensor_sandbox.sdf
/home/rc/r2_sim_ws/examples/bridge.yaml
/home/rc/r2_sim_ws/examples/sensor_sandbox.launch.py
```

可通过已授权的文件传输工具完成；连接前核实当前 IP，不在命令和文档中写密码。目标文件已存在时先查看和备份，不直接覆盖别人的内容。

### 5.2 终端 A：启动场景和桥接

在 Ubuntu 桌面终端先按第 4.3 节加载仿真环境，再启动统一入口（与观察终端保持相同的 `ROS_DOMAIN_ID=87`、`ROS_LOCALHOST_ONLY=1` 和 `IGN_PARTITION=r2_sim_87`；若在尚未构建 `r2_sim_ws` 的全新空机上首测基础沙盒，改为执行第 4.3 节第二块手动环境命令后再运行 `ros2 launch` 即可）：

```bash
source ~/r2_sim_ws/scripts/activate_ros.sh
ros2 launch ~/r2_sim_ws/examples/sensor_sandbox.launch.py
```

通过 SSH 进行无窗口验证时，在同一命令末尾加 `headless:=true`。场景的 GPU 雷达通过 OGRE2 和 EGL 渲染。launch 默认继承当前终端的 `ROS_DOMAIN_ID`（未预设时为 `87`）；如显式传 `domain_id:=90` 切换，其他观察/录包终端也须统一使用相同的十进制域号 `90`。按 Ctrl+C 结束场景和桥接，任一进程退出也会请求关闭整组进程。启动后跳到第 5.4 节查看数据。参考 [Fortress 无窗口渲染](https://gazebosim.org/api/gazebo/6/headless_rendering.html)。

需要定位故障发生在 Gazebo 还是桥接时，停止统一入口，按第 4.3 节设置环境后分开启动：

```bash
ign gazebo -r -v 3 ~/r2_sim_ws/examples/sensor_sandbox.sdf
```

`-r` 表示开始运行。窗口应该显示地面、箱体和墙。若场景处于暂停状态，点击播放；暂停时传感器不会持续产生新的仿真采样。

本例从本地几何体构建场景，无需在线下载模型。首次运行若黑屏或崩溃，按第 14 节检查图形环境；不要一边处理显卡问题一边加入定位算法。

### 5.3 终端 B：查看 Gazebo 话题与手动桥接

先执行第 4.3 节，再查看：

```bash
ign topic -l
ign topic -i -t /sim/lidar/points
ign topic -i -t /sim/imu
```

预期存在 `/sim/lidar/points`、`/sim/imu` 和 `/world/r2_sensor_sandbox/clock`。三维点云为 `ignition.msgs.PointCloudPacked`，IMU 为 `ignition.msgs.IMU`。如果实际名称不同，先查场景日志和已装版本，不能只在 ROS 端反复改话题名。

使用第 5.2 节手动启动 Gazebo 时，再启动以下桥接，统一入口已包含这一步：

```bash
ros2 run ros_gz_bridge parameter_bridge --ros-args \
  -p config_file:="$HOME/r2_sim_ws/examples/bridge.yaml"
```

桥接配置把世界专用时钟映射到 ROS `/clock`，避免把多个世界的时钟混在一起。首次只启动一个场景和一个时钟桥接器。

### 5.4 终端 C：检查 ROS 数据

先执行第 4.3 节：

```bash
ros2 topic list -t
ros2 topic info /sim/points --verbose
ros2 topic echo /clock --once
ros2 topic echo /sim/points --field header --once --qos-reliability best_effort
ros2 topic echo /sim/imu --once --qos-reliability best_effort
timeout 10s ros2 topic hz /sim/points
timeout 10s ros2 topic hz /sim/imu
```

预期类型为 `sensor_msgs/msg/PointCloud2` 和 `sensor_msgs/msg/Imu`。SDF 中设定的点云目标为每仿真秒 10 帧、IMU 为每仿真秒 200 条；这是配置值，不是上位机已测性能。若仿真速度低于实时速度，按墙钟测量的接收频率会下降。`timeout` 到期的退出码 124 不是仿真崩溃。

### 5.5 终端 D：用 RViz 看点云

先执行第 4.3 节：

```bash
rviz2 --ros-args -p use_sim_time:=true
```

1. 从上一小节输出读取点云 `header.frame_id`，原样填到 RViz 的 `Fixed Frame`。
2. 添加 `PointCloud2`，选择 `/sim/points`；若无画面，检查 Reliability Policy，传感器数据可选 `Best Effort`。
3. 调整视角，应能看到箱体、墙和部分地面的点。没有击中的射线不应被当作障碍点。
4. 暂停世界，检查 `/clock` 与新传感器采样是否停止推进；恢复后继续更新。
5. 停止场景，在 SDF 副本中修改 `teaching_box` 的位置后重启，确认点云也发生相应变化。

这一阶段直接使用传感器坐标显示，不要求已经存在 `map → odom → base_link`。点云能显示只证明链路开始可用，不能证明定位成功。

**阶段验收**要求时钟递增、点云和 IMU 有有效数据且时间戳递增、正常退出后能重复启动，并按第 13 节完成一次录包回放。桌面验收再用 RViz 检查是否看得到障碍，以及修改场景后点云是否变化。

## 6. 统一时间、消息与坐标

### 6.1 仿真时间

仿真可以暂停、放慢、加速，甚至重置到零。因此定位、导航、机器人状态发布和 RViz 等使用时间的 ROS 节点应设置 `use_sim_time:=true`；仿真传感器的时间戳必须对应同一条 `/clock` 时间线。

```bash
ros2 node list
# 用实际节点名替换下面示例，不要照抄不存在的节点名。
ros2 param get /实际节点名 use_sim_time
ros2 topic info /clock --verbose
```

不要将桥接时间戳改成系统时间来掩盖问题。重置仿真后，旧定位状态、TF 缓存和任务状态可能失效，初期采用“结束本轮、重启相关节点”的可重复流程。

### 6.2 建议的整车接口

这是后续 R2 集成约定草案，不表示第 5 节示例或候选插件已经发布所有这些话题：

| ROS 话题 | 数据类型/职责 | 生产者与消费者 |
| --- | --- | --- |
| `/clock` | 仿真时间 | 唯一时钟源 → 使用仿真时间的节点 |
| `/sim/points` | 标准三维点云 | 基础仿真 → RViz/障碍处理 |
| `/livox/lidar` | 候选 MID 插件的 CustomMsg | MID 仿真 → 相容的定位程序 |
| `/livox/imu` | `sensor_msgs/msg/Imu` | 另行接好的虚拟 IMU → 定位程序 |
| `/cmd_vel` | `geometry_msgs/msg/Twist`，车体速度 | 手动测试或导航，二者选一 → 仿真底盘 |
| `/odom` | `nav_msgs/msg/Odometry` | 选定的里程计/融合输出 → 导航 |
| `/map` | `nav_msgs/msg/OccupancyGrid` | 地图服务 → 导航 |
| `/ground_truth/odometry` | 真值，具体原点与参考刚体须核对 | 仿真 → 独立评估程序 |

CustomMsg 不能直接用 RViz 的 PointCloud2 显示项查看；同一话题名也不等于消息兼容。真实驱动、回放和仿真不可同时向同一套输入发布。

### 6.3 坐标约定与 TF 所有权

采用 ROS 常用约定：车体 X 向前、Y 向左、Z 向上；长度为米、角度为弧度、速度为米每秒/弧度每秒。场地坐标原点另行定义并记录。参考 [REP-103](https://github.com/ros-infrastructure/rep/blob/master/rep-0103.rst) 和 [REP-105](https://github.com/ros-infrastructure/rep/blob/master/rep-0105.rst)。

```text
map → odom → base_link → lidar_link
                      └→ imu_link
```

- `map`：与场地导航地图一致的全局坐标。
- `odom`：局部连续的里程计坐标，允许随时间漂移。
- `base_link`：约定的车体参考位置，不能默认为任意模型中心。
- `lidar_link` / `imu_link`：各传感器参考坐标。

每一条 TF 边只有一个发布者。固定安装关系由机器人描述/静态 TF 管理；`odom → base_link` 由选定里程计或融合节点管理；`map → odom` 由全局定位/对齐方案管理。不要同时让仿真真值、轮速和 LIO 争着发布相同变换。

如果 LIO 输出的是 IMU 位姿，必须换算到车体参考点后才能作为底盘位姿使用。机器人顶部的安装俯角属于“传感器到车体”的关系，不能直接填写为 MID-360 内部“雷达到 IMU”的外参。

## 7. 让虚拟小车移动，再替换成 R2

### 7.1 先学习一个完整移动示例

使用 [Gazebo Fortress 官方移动机器人教程](https://gazebosim.org/docs/fortress/moving_robot/) 页面中的完整 world 文件，保存为 `~/r2_sim_ws/examples/moving_robot.sdf`。这是外部教学示例，本文没有把它复制进附件。阅读其插件和话题设置，确认属于 Fortress 后运行。

先退出第 5 节的场景和桥接器。所有新终端仍执行第 4.3 节。

```bash
# 终端 A：运行已经下载并查看过的官方示例。
ign gazebo -r ~/r2_sim_ws/examples/moving_robot.sdf
```

该官方教程配置了 `/cmd_vel` 输入。在终端 B 先用 Gazebo 自己的消息确认运动：

```bash
# 教学小车前进，数秒后立即发送下一条停止指令。
ign topic -t /cmd_vel -m ignition.msgs.Twist -p 'linear: {x: 0.2}'
ign topic -t /cmd_vel -m ignition.msgs.Twist -p 'linear: {x: 0.0}, angular: {z: 0.0}'
```

确认这一步正常，再在终端 B 启动 ROS 到 Gazebo 的单向速度桥：

```bash
ros2 run ros_gz_bridge parameter_bridge \
  '/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist'
```

终端 C：

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.2}, angular: {z: 0.0}}'
# 观察后发送零速；结束发布进程并不保证控制器自动清除旧指令。
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.0}, angular: {z: 0.0}}'
```

以上速度只是学习值。测试后停止世界。后续 R2 控制器需要明确命令超时行为；不能默认所有示例插件都具备失联停车。

### 7.2 制作真正服务 R2 的模型

按下列顺序逐步替换，不必先制作精美外观：

1. 建立车体外形、轮子和关节，尺寸来自机械组。
2. 增加碰撞形状、合理质量和惯量；避免重叠碰撞体或零惯量导致抖动。
3. 选择符合底盘运动形式的控制实现，测试前进、旋转；只有真实底盘支持横移时才测试横移。
4. 增加雷达、IMU 安装关系，并把第 5 节传感器集成进去。
5. 设置速度、加速度和命令超时等限制，明确机器人参考点。
6. 分别测试空载、抱石、机构伸出情况下的占地范围。

若底盘是麦克纳姆或舵轮，不能用差速示例的成功来证明 R2 运动模型正确。机构资料未齐时，可以先用理想平面运动模型开发任务流程，但要注明其不验证轮地接触、打滑和执行器动态。

## 8. 场地模型与导航地图怎么建立

### 8.1 三种对象不要混淆

| 对象 | 内容 | 用途 |
| --- | --- | --- |
| 三维仿真 world | 地面、围栏、柱子、石块等几何和物理属性 | 碰撞、传感器观测 |
| 二维导航地图 | 固定障碍、可用空间；规则禁行单独表达 | 路径规划 |
| 定位地图/在线局部地图 | 依定位算法而定的点云、特征等 | 估计机器人位置 |

画出导航地图不会自动产生机器人位置。二维图片也不能直接代替某个 LIO 工程要求的三维点云地图。

### 8.2 建立一份场地几何清单

先确认规则版本，逐项记录来源页码、名义尺寸、实测尺寸及差异。当前不从渲染图目测推导比赛定值，也不把教学场景改名成比赛场地。

建议一份参数清单同时生成 SDF、二维地图和作业点，以免三者分别手改后发生偏移。下面只是建议的数据结构；**对应生成器尚未实现**：

```yaml
# 教学数据，不是 ABU Robocon 场地尺寸。
units: meters
frame: map
revision: teaching-example-only
ground_z: 0.0
objects:
  - name: teaching_box
    shape: box
    size_xyz: [1.0, 1.0, 1.0]
    center_xyz: [3.0, 0.0, 0.5]
    yaw_rad: 0.0
    fixed: true
    blocks_robot: true
```

本例箱子底面位于 z=0，所以中心高度为高度的一半。整张场地必须使用同一套原点、轴方向、单位和位置含义，不能混用“左下角位置”和“几何中心位置”。

### 8.3 制作三维场地

1. 第一版只加入地面和影响运动/观测的固定结构。
2. 每个实体都检查 `visual`（可见形状）与 `collision`（碰撞形状）。不同传感器插件取几何的方式可能不同；两者应与测试目的相符。
3. 加入可变的石块、已建结构、机器人等测试对象，不将它们永久焊死在静态导航地图中。
4. 需要遮挡测试时，加入车架、夹爪和抱持物；不能为了点云好看把遮挡全部过滤掉。
5. 相机接入后再补颜色、材质、曝光和灯光变化；第一版不以画面逼真为验收条件。

资料：[SDF 场景教程](https://gazebosim.org/docs/fortress/sdf_worlds/)。

### 8.4 制作二维导航地图

推荐第一版按已经确认的固定几何直接栅格化，先验证导航。待研究建图时，再让虚拟雷达结合建图算法生成地图。

典型文件是 `field.pgm` 或 `field.png`，加一个说明文件 `field.yaml`。在 `negate: 0` 的常见三值配置中，白色表示空闲、黑色表示占用、中间灰度可以表示未知，实际分类由阈值决定。

```yaml
# 文件格式示例，不能脱离相配的图片单独用于比赛。
image: field.pgm
mode: trinary
resolution: 0.05
origin: [-6.0, -5.0, 0.0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.196
```

这里每像素 0.05 m 只是教学选择。若教学区域为 12 m × 10 m，则图片是 240 × 200 像素。原点表示图像左下方的地图参考位置；普通图像的行号从上往下增大，生成地图时必须处理 Y 方向翻转。

对不旋转的地图，世界点对应列号可写为 `floor((x-origin_x)/resolution)`，从下往上数的格号为 `floor((y-origin_y)/resolution)`，图像行号为 `height-1-格号`。落在边界之外的点先判越界；带旋转的地图还需先变换坐标。障碍栅格化要按面积覆盖处理，不能只画物体中心的一个像素。

地图制作验收：

- 选择至少三个不共线的参考位置，比对 SDF、地图和作业点的坐标。
- 在 RViz 中叠加地图、机器人和观测，检查平移、旋转、镜像和比例问题。
- 导航 footprint 覆盖实际车身及当前抱持物，另设适当安全余量；地图分辨率不能充当定位精度指标。
- 地面规则禁区要通过已核实规则配置到禁行区域/过滤层；不能为了限制路径就凭空造一堵雷达可见的实体墙。
- 低矮、悬空结构按机器人真实碰撞高度处理，避免简单投影忽略危险或堵死可通行区域。
- 红蓝方转换依据规则建立，未确认对称关系前不默认镜像或旋转 180°。

地图加载方式见 [Nav2 Humble 地图服务](https://github.com/ros-navigation/navigation2/blob/humble/nav2_map_server/README.md)。本指南未附比赛地图；上面的 YAML 也没有对应图片，不能直接启动比赛导航。

## 9. MID-360 专用仿真：作为独立候选验证

### 9.1 为什么不能只给通用雷达换名字

MID-360 仿真需要关注扫描分布、逐点时间、帧的组织方式、有效回波及消息字段。通用 GPU 雷达生成 PointCloud2，并不自动具有真实 Livox 的所有时间语义。

仅把标准点云包装成 CustomMsg，或者给每个点随意填一个时间，不能证明运动去畸变输入正确。雷达测量应与该点采样时刻的运动相匹配。

### 9.2 当前候选与证据强度

候选：[jongbob1918/livox_mid360_gz_sim_ros2](https://github.com/jongbob1918/livox_mid360_gz_sim_ros2)。它不是 Livox 官方驱动。

2026-09-30 核对到的 README 声明了 Humble/Fortress 支持、MID-360 扫描图案、CustomMsg 输出、逐点时间和运动插值。**本次只核对到公开说明，尚未取得可复现构建结果、固定提交或源码审计结论。**不能把作者验证环境等同于队内已验证。

README 的基础输出表列出点云和真值；本指南不假定它已经提供可供 LIO 使用的完整 IMU 链路。虚拟 IMU 要单独接入并验收。

### 9.3 在独立工作空间取源码和固定版本

先完成第 5 节，再进行本候选验证。停止其他场景；执行第 4.3 节，然后只加载已有 Livox 消息包，不启动真实驱动：

```bash
source ~/livox_ws/install/local_setup.bash
ros2 pkg prefix livox_ros_driver2
ros2 interface show livox_ros_driver2/msg/CustomMsg

mkdir -p ~/r2_sim_ws/src
cd ~/r2_sim_ws/src
# 仅当目标目录不存在时执行；已有目录先检查，不能强制覆盖。
git clone https://github.com/jongbob1918/livox_mid360_gz_sim_ros2.git \
  livox_mid360_gz_sim
git -C livox_mid360_gz_sim rev-parse HEAD
git -C livox_mid360_gz_sim status --short
```

将取得的完整 commit SHA 和日期写入验证记录；后续复现实验使用该 SHA。下载默认分支只用于首次评估，不把浮动的 `main` 当成长期版本锁。仓库变化、删除或无法取得时，仍可继续第 5 节通用传感器路线，不靠未经核验的镜像替代。

### 9.4 检查依赖后构建

查看项目实际 `README.md`、`package.xml`、`CMakeLists.txt`、launch 和插件源码，确认使用 Fortress 对应库、支持当前 Livox 消息包，并了解是否会发布额外 TF/时钟。完成源码检查再运行。

```bash
cd ~/r2_sim_ws
# 先模拟依赖安装；系统尚未配置 rosdep 时，先完成对应基础配置。
rosdep install --from-paths src --ignore-src --rosdistro humble --simulate

# 依赖方案正确后执行；若 livox_ros_driver2 解析失败，先检查下层工作空间。
rosdep install --from-paths src --ignore-src --rosdistro humble

# 并发数为保守起点，目标是降低首次构建的内存压力。
MAKEFLAGS="-j4 -l4" CMAKE_BUILD_PARALLEL_LEVEL=4 \
  colcon build --symlink-install --packages-select livox_mid360_gz_sim \
  --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/local_setup.bash
ros2 pkg prefix livox_mid360_gz_sim
```

以上包名和 demo 名来自候选 README，属于待到机验证命令。如果实际源码版本不同，应先核对差异，不通过重装 Livox SDK 或覆盖真实驱动来解决仿真插件问题。

### 9.5 运行候选自身的最小 demo

```bash
ros2 launch livox_mid360_gz_sim demo.launch.py --show-args
# 先检查 launch 是否启动了世界、时钟桥接、机器人状态发布等组件。
ros2 launch livox_mid360_gz_sim demo.launch.py
```

另一个同样设置仿真环境、加载 Livox 与仿真工作空间的终端：

```bash
ros2 topic list -t
ros2 topic type /livox/lidar
ros2 topic info /livox/lidar --verbose
ros2 topic echo /livox/lidar --once --no-arr --qos-reliability best_effort
timeout 10s ros2 topic hz /livox/lidar
```

按候选说明，`/livox/lidar` 应为 `livox_ros_driver2/msg/CustomMsg`，可视化点云为 `/livox/lidar/points`。RViz 的 Fixed Frame 用实际消息中的 frame，而不是盲目沿用真实驱动的 `livox_frame`。有些可视化输出仅在存在订阅者时构造，需开启 RViz 或实际订阅后再判断。

本步骤不要沿用第 5 节 `bridge.yaml`：它绑定了另一个世界和话题。候选若直接发布 ROS 点云，不再为它额外建立同名点云桥；时钟和 IMU 是否需要桥接，则按 demo 实际实现决定。

### 9.6 接入虚拟 IMU 与 R2 后的验收

- 将虚拟 IMU 固定在机器人对应安装坐标，输出加速度和角速度；按需桥接为 `/livox/imu`。
- 点云和 IMU 都使用仿真时钟，时间戳单调；检查暂停、恢复与重启。
- 核对 `CustomMsg.timebase`、`offset_time` 的单位、扫描起止时间及算法预处理约定，不能只比较 header。
- 核对雷达—IMU 外参以及两者到车体的关系。先用静止、直线、转弯三类运动检查方向和时间。
- 静止时角速度应接近设定偏置；加速度涉及重力/比力约定，不以“三轴都为零”为正确标准。
- 加入车体和抱持物后检查遮挡；区分“返回点的自体过滤”和“真实射线被车体挡住”。删除自体点不应让射线穿透机构看到后面的墙。
- 若测试算法只使用 IMU 加速度、角速度，不额外把仿真器的完美姿态喂给它。
- 比较不同扫描参数和噪声条件，记录它们与真实 MID-360 录包的差距。

逐点字段定义参考 [Livox ROS Driver 2](https://github.com/Livox-SDK/livox_ros_driver2)。只有上述链路验收后，才考虑把该插件作为团队默认仿真传感器。

## 10. 接入定位：先证明输入正确，再评价精度

### 10.1 选择 ROS 2 实现

[FAST-LIO 官方主仓库](https://github.com/hku-mars/FAST_LIO)的安装示例是 ROS 1 体系。不能直接把其中 `catkin`、`roslaunch` 命令照搬到 Humble。本项目的 ROS 2 移植版本、固定提交和对应启动方式尚未在本指南中选定。

选型时检查：Humble 是否可构建、是否支持 `livox_ros_driver2/msg/CustomMsg`、MID-360 预处理、时间单位、初始化、IMU 参数、外参、输出坐标和许可。先独立启动并看清它发布的 TF/里程计，再接整车。

### 10.2 输入与初始化检查

1. 检查点云有效点数、范围、单位及逐点时间，不能只看到话题名。
2. 检查 IMU 轴方向、重力约定、采样时间、噪声和偏置设定。
3. 运行所选算法要求的静止初始化过程，不把某个固定等待秒数当成通用规范。
4. 先运行没有额外随机误差的基线，再依次加入测距误差、IMU 偏置、时延、点丢失等条件。
5. 不在同一次实验中同时修改传感器参数、外参和算法参数，否则难以归因。

### 10.3 理想位置与估计位置分开验收

| 模式 | 位置来源 | 能得出的结论 |
| --- | --- | --- |
| 理想定位模式 | 仿真真值，经坐标适配后提供给导航 | 导航/任务接口在理想位置下是否正常 |
| 传感器定位模式 | 点云 + IMU → LIO/融合 → 车体位姿 | 该模拟条件下的定位和导航表现 |

两种模式二选一地控制用于导航的位姿和 TF。真值继续独立记录，禁止再以“兜底”方式偷偷补给待测定位节点。

### 10.4 对照误差时先对齐参考系

明确真值和估计量各自对应雷达、IMU还是车体中心，并换算到同一刚体；再对齐起始参考系、时间和坐标轴。候选插件的真值可能以首次雷达姿态为原点，不能直接当作比赛场地 `map`。

记录平面位置误差、朝向误差、漂移、失效时刻和恢复过程。比较同一时刻的数据，必要时插值；仅把两条轨迹画在一张图里不等于完成精度评估。

本项目希望减少对现场预建图的依赖。因此应分别验证“已知起点 + 在线里程计/场地对齐”和“加载先验地图重定位”两条路线的条件，不因仿真有完整三维场地就默认真实定位可以获得同样先验。

## 11. 接入导航：先 A 到 B，再完整任务

### 11.1 开始前必须具备

- 与场地同坐标的二维地图，或者明确设计的无静态地图导航模式。
- 稳定的机器人位姿/里程计、完整且无冲突的 TF。
- 正确的车身 footprint、速度/加速度限幅和底盘运动形式。
- 可工作的速度输入与停车行为。
- 障碍观测坐标和时间正确。

三维雷达点云可以通过相容的代价地图层处理，也可以经明确的高度筛选转换为二维观测。高位前倾的 MID-360 不能直接假设只取一条水平扫描就覆盖所有低矮障碍；必须用具体场景检查盲区。

### 11.2 分阶段增加 Nav2

正式部署时先刷新 ROS 软件包索引，再预演并核对实际包清单。2026-12-01 在上位机3发现旧索引仍能通过预演，但其中的包地址已失效，详见第 11.4 节。

```bash
apt-get -s install --no-upgrade ros-humble-navigation2 ros-humble-nav2-bringup
sudo apt-get install --no-upgrade ros-humble-navigation2 ros-humble-nav2-bringup
```

安装这些包不会自动获得 R2 导航。仍需编写自己的 launch 和参数文件，明确地图服务、定位来源、规划器、控制器、代价地图、行为恢复及生命周期管理。

若采用 LIO/已知起点对齐，`map → odom` 仍只由选定的定位来源发布。后续按最终定位方案编写 `r2_nav` 的启动入口。

### 11.3 测试顺序

| 顺序 | 场景 | 观察重点 |
| --- | --- | --- |
| 1 | 空旷区域，前方单目标点 | 正确前进、减速、停止，终点误差 |
| 2 | 需要转向的目标点 | 角速度方向、转弯空间、终点朝向 |
| 3 | 固定障碍绕行 | 路径与实际车身是否碰撞 |
| 4 | 与车体尺度相关的窄通道 | footprint、余量和运动可行性 |
| 5 | 路径中出现新障碍 | 重规划、等待、取消或失败反馈 |
| 6 | 定位失效或传感器中断 | 明确停车/任务暂停，不沿用无限期旧指令 |

是否达到比赛要求，要由机械余量、作业需求和实机误差预算决定；本指南不凭空规定厘米级精度阈值。

### 11.4 上位机3的 Nav2 部署可行性（2026-12-01）

**建议开始同一台面上的 A 到 B 粗导航仿真。整场比赛采用 Nav2 的可行性仍待验证。** 安装和接线有明确做法。路线能否采用，取决于定位出现偏差时还剩多少台沿余量，以及发出停车指令后抱石底盘实际会停在哪里。

11 月 24 日的单雷达仿真短测曾记录到一次 **0.613 m 水平误差**。该值对应起点对齐后的单次轨迹样本，误差在台沿法向上的分量及实车表现都待测。另一次静态几何评估中，水平安装在 L2 取样的 8 个姿态下，竖直面回波全部来自同一圆柱基座，单凭这些回波很难区分绕柱位置和车头方向。即使 Nav2 在地图上避开了台沿，错位的底盘仍可能越沿。应在相关路线检验旧图匹配能否识别误配、从误配到停车车体又向台沿移动了多远。[仿真轨迹记录](../r2_sim_ws/README.md#上位机3-验证记录)

以场地 SDF 为例，模型中坡道宽度为 **1.00 m**（2026-12-03 规则勘误与路线确认：R2 地面上 L1 仅走坡道，不再考虑南侧楼梯，见第 11.5 节）。若保守地要求整个外廓保持在通道投影内，居中直行、横向外廓宽为 `W` 米时，单侧名义余量只有 `(1.00 − W) / 2` 米。需要把实际姿态下的外廓、朝边缘方向的定位和跟踪偏差、故障后到停稳的额外位移放入同一预算。现有虚拟雷达关闭了重力，无法用它测轮胎打滑、制动或坡道驻停。可先在平地画等宽通道，测空载、抱石和中途取消时的最小剩余距离，再在带重力/接触的条件下验证坡道通行与驻停。如果实测余量不足，应调整速度、路线或底盘。只有一条可行通道的进场段，可优先比较限定航点跟踪与遇阻停车，把 Nav2 自由绕行留给存在第二条可行路径的台面。[场地模型](../r2_sim_ws/worlds/nvwa_v3.sdf) · [雷达模型](../r2_sim_ws/models/mid360.sdf) · [R2 任务框架](r2_task.md)

**软件包核查。** SSH 只读检查 `pc-Default-string`，系统为 Ubuntu 22.04.5 amd64，CPU 为 Ryzen 7 8845HS，已配 16 GB 内存，根分区可用约 402 GiB。Gazebo Fortress 6.18.0 和 `ros_gz_bridge` 0.244.27 已安装，Nav2 未安装。系统默认 ROS 源的本地索引停在 9 月 23 日，抽查 `navigation2`、`nav2-bringup`、`nav2-controller` 三个旧包地址均返回 404。使用 11 月 24 日仓库签名索引在临时内存目录重新预演，前两个包的上游版本均为 **1.1.20**，预计新增 **83 个包、零升级、零卸载**，下载约 48 MB，额外占盘约 314 MB。三个对应的新包地址均读到了 Debian 包头。数字按本机现有 Ubuntu 依赖索引计算，本次只做依赖求解与抽查，系统 APT 索引保留原状。[ROS 2 Jammy 仓库索引](http://packages.ros.org/ros2/ubuntu/dists/jammy/InRelease)

上位机 `r2_ws` 目前只构建了 `r2_msgs`、`r2_mcu` 和 `r2_start`，`lio_ws` 只构建了 `fast_lio` 和 `point_lio`。后续把导航参数和启动入口放在 `r2_nav`。仿真环境入口 `activate_ros.sh` 已可选加载 `r2_ws` 安装层，操作者只需 `source ~/r2_sim_ws/scripts/activate_ros.sh`。[现有仿真环境入口](../r2_sim_ws/scripts/activate_ros.sh)

| 接口 | 已核实的起点 | 首轮要补的内容 |
| --- | --- | --- |
| 底盘和速度 | 2026-12-02 已支持 `mcu:=true`（`transport=sim`），将仲裁速度送入 Gazebo 并由 `/sim/chassis/odom` 反馈实速 | 后续按机械确认参数加入带碰撞体、真实运动学与足迹的底盘模型。[雷达与理想底盘模型](../r2_sim_ws/models/mid360.sdf) · [MCU 节点](../r2_ws/src/r2_mcu/r2_mcu/mcu_node.py) |
| 定位和里程计 | FAST-LIO2 `/Odometry` 为 `camera_init → body`，原生 `twist` 未给有效速度。当前仿真真值也只填相对雷达起点的位姿 | 第一轮用已知出生位姿、车体外参和仿真底盘速度生成 `map → odom → base_link` 及 `/odom`。第二轮切换到 LIO 与旧图匹配，按同一时刻校正 `map → odom`，每条 TF 只保留一个发布者，真值独立评分。外部定位工作时单独启用 `map_server` 和生命周期管理，避免默认 `localization_launch.py` 同时启动 AMCL。[定位方案](architecture.md#r2-定位初步方案) · [仿真真值实现](https://github.com/jongbob1918/livox_mid360_gz_sim_ros2/blob/f098433a5d662041392d45dee75df1a6b05c74b9/src/livox_mid360_gz_plugin.cpp#L491-L513) · [Humble 定位启动文件](https://github.com/ros-navigation/navigation2/blob/1.1.20/nav2_bringup/launch/localization_launch.py) |
| 地图和障碍 | 上位机 `robot_data/sim/maps` 中有两份 PCD，所查 R2 地图、配置目录未见二维通行图。仿真额外提供 `/livox/lidar/points`，原始 `/livox/lidar` 为 `CustomMsg` | 先从场地 SDF 制作本方 L1 的二维占据图，用地标对齐作业点。全局规划和局部控制都要服从台沿禁行边界。局部障碍层接带正确时间和外参的 `PointCloud2`，滤去地面、车体及所抱石块自身的回波。遮挡区按未知处理，另用可见障碍验证其移走后能清除。实车沿用单一雷达采集链路。[场地模型](../r2_sim_ws/worlds/nvwa_v3.sdf) · [点云话题](../r2_sim_ws/models/mid360.sdf) · [Humble 障碍层](https://github.com/ros-navigation/navigation2/blob/1.1.20/nav2_costmap_2d/plugins/obstacle_layer.cpp) |

**速度话题需按 R2 的约定接线。** Humble 1.1.20 默认启动文件把控制器输出映射到 `cmd_vel_nav`，速度平滑器订阅它，再把平滑结果发到 `cmd_vel`。现有 `r2_mcu` 恰好订阅 `cmd_vel_nav`，直接套用会取到平滑前的指令。建议给控制器和获准的运动恢复动作单独的内部速度话题，将平滑器的最终 `geometry_msgs/msg/Twist` 接到 `/cmd_vel_nav`，再由 `r2_mcu` 选择 NAV、ALIGN、MANUAL 或 STOP。台沿附近首轮遇阻先停车并报告任务层，默认行为树中的倒退和原地旋转须按该区域余量单独验证。[Humble 速度重映射](https://github.com/ros-navigation/navigation2/blob/1.1.20/nav2_bringup/launch/navigation_launch.py) · [默认恢复动作](https://github.com/ros-navigation/navigation2/blob/1.1.20/nav2_bt_navigator/behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml)

**建议分三个阶段验收。**

1. 在仿真域 `87`、`use_sim_time=true` 下用理想定位跑同一台面的 A 到 B，包括转向到点、绕开单个障碍、堵路和中途取消。记录导航结果、底盘实速回零、全车轮廓的最小台沿距离。宽阔台面可先用 NavFn + DWB。使用 NavFn 的圆形近似时，按包住整车的半径设置全局通行余量。DWB 按底盘配置，差速模型约束 `vy=0`，全向模型按实际横移能力限幅。抱石后在窄处单独核验外伸轮廓转动时的余量。[NavFn 的轮廓假设](https://github.com/ros-navigation/navigation2/blob/1.1.20/nav2_navfn_planner/README.md) · [DWB 适用底盘](https://github.com/ros-navigation/navigation2/blob/1.1.20/nav2_dwb_controller/README.md)
2. 同一路线切到 MID-360、FAST-LIO2 与旧图匹配。11 月 24 日现有短测的 126 个配对样本为三维轨迹 RMSE 0.323 m。导航另测终点水平和航向误差、入视觉接管范围的成功率、定位中断后的停车距离，并与理想定位结果对照。[原始短测口径](../r2_sim_ws/README.md#上位机3-验证记录)
3. 整车完成后，接真实下位机速度反馈和失联保护，在空载、抱石两种状态测制动与驻停。固定进场的坡道通行以及 L1 ↔ L2 的 `300 mm` 高差跨台按第 11.5 节分别验收，再交回台面导航。Nav2 到作业接近位后，经 STOP 和实速停稳确认交给视觉/近距激光精对位。联合运行定位、导航、视觉和录包时记录控制周期超时和内存峰值，通过条件由最窄通道、台沿余量和局部对位接手范围确定。[R2 任务框架](r2_task.md)

<a id="platform-nav-plan"></a>

### 11.5 上 L1 路线、L1/L2 跨台与全向裁剪版 Nav2 实现方案（2026-12-04 确认方向，2026-12-05 完成 L1 理想定位基线验证）

国赛 V3 第 3.2.3、4.3.2 条与国际赛 V1.1 第 4.3.2 条均允许 R2 从地面走坡道或阶梯上 L1；2026-12-03 确认**不再考虑走南侧楼梯，地面固定进场仅按 `地面 → 坡道 → 传递区 → L1` 推进**（[`worlds/nvwa_v3.sdf`](../r2_sim_ws/worlds/nvwa_v3.sdf) 中南侧楼梯几何仅作为赛场真实固定结构保留供雷达扫描，不纳入 R2 导航与爬阶方案）。**2026-12-04 进一步确认 R2 底盘采用舵轮（全向），并按以下全向重度裁剪版 Nav2 思路落地 `r2_nav`（2026-12-05 已在上位机3 域 `87` 通过 L1 理想定位 + STVL 基线验收，见 [`r2_sim_ws/README.md`](../r2_sim_ws/README.md#上位机3-验证记录)）。** 后续仍需在具备坡度和接触动力学的 3D 简化底盘仿真及实车上核对坡口、坡顶、净空、打滑、转舵延迟、失定位驻停以及整车进入 L1 后的切图交接；当前无重力平面理想底盘不构成坡道验收。**全流程只有 L1 ↔ L2 之间存在 `300 mm` 竖直高差台阶**。重试位置仍按规则和裁判指令选用。

#### 1. 全流程运动分工与目录拆分

```text
① 启动区 → 坡道 → 传递区 → L1（同一套 r2_nav 三段接力，待带重力 3D 仿真与实车验证）
   地面至西坡底对正位：entry_map 裁剪版 Nav2 对正坡道中线 x=-3.5 停稳
   ──▶ 9.73° 坡道至传递区：关自由重规划与常规水平 z_rel 切片（防把斜坡当墙），锁 yaw 直爬、严限 vy/wz，遇阻仅停车
   ──▶ 1.0×1.0 m 传递区中心停稳：舵轮锁 yaw 纯横移 vy 过 1.00 m 开口入 L1（防原地转向擦边及转舵甩偏）
   ──▶ 进 L1 落稳：/map_server/load_map 切封死坡道口的 l1_map + 清代价地图残影（防赛中违规回坡道）

② L1 ↔ L2 上下台阶（仅 300 mm 竖直高差，绝不走 Nav2）
   台沿 align_node（MODE_ALIGN）对正 ──▶ McuAction 顶升跨台（锁死 MODE_STOP，上位机串口实时发车底定位给下位机闭环）
   ──▶ 跨台落稳：load_map 切 l2_map / l1_map + clear_entirely_*_costmap 清残影

③ 台面水平巡航（L1 / L2，MODE_NAV）
   全向重度裁剪版 Nav2（全向 DWB）──▶ 仅在纯水平面上绕开已建石塔与对方 R2，送到目标前 35~50 cm“接近位”
   （注：狭小的 3×3 m L2 平台同步保留“固定安全航点平移 + 前向点云遇障停车”作轻量保底对照）

④ 末端 35~50 cm（抓石 / 落放建塔 / L1↔L2 台沿对正）
   切回 align_node（MODE_ALIGN）──▶ 结合局部视觉（YOLO11n+CV）与车头双近距激光候选做厘米级精对位
```

代码拆分（通用业务放在 `r2_ws/src/r2_nav`，仿真替身放在 `r2_sim_ws`，便于上实车直接复用）：

```text
r2_ws/src/r2_nav/                     # 仿真与实车共用的导航包（已落库并完成 L1 理想定位验证）
├── config/
│   ├── nav2_l1.yaml                  # 全向 DWB、动态矩形 footprint、限速与 mcu.yaml 对齐
│   ├── nav2_stvl_override.yaml       # STVL 时间衰减局部障碍层覆盖配置
│   ├── nav2.rviz                     # 预配好的 L1/L2 导航俯视监控视图
│   └── bt_navigate_simple.xml        # 极简行为树（删掉 BackUp / Spin）
├── docs/                             # 离线可打开的依赖拓扑与多坐标系交互沙盒 HTML
├── launch/
│   └── nav2.launch.py                # 单启 map_server + planner + controller + bt + smoother（不启 AMCL）
└── r2_nav/
    ├── pointcloud_filter.py          # 点云刚体变换、z_rel 切片与空爪/抱石 Self-CropBox 算法核
    └── cloud_filter_node.py          # ROS 2 点云预处理节点（align_node 留待精对位阶段补齐）

r2_sim_ws/
├── maps/                             # 由 nvwa_v3.sdf 自动生成的 l1_map / l2_map / entry_map 与 waypoints.yaml
└── tools/
    ├── gen_2d_maps.py                # 从 SDF 导出 2D 占据图（台沿内缩涂黑）+ 逐厘米自检
    ├── sim_ideal_odom.py             # 仅阶段 1 理想定位用：/sim/chassis/odom → 标准 TF 与 /odom（切 LIO 时关闭）
    └── nav_ab_smoke.py               # L1 自动导航与中途取消验收脚本
```

- **为什么 L1 ↔ L2 上下台阶绝不走 Nav2**：① 跨越 `300 mm` 竖直高差是顶升/腿轮毫秒级协同的离散越障动作（车身保持水平顶升推进），上位机 `10–20 Hz` 平面速度模型无法匹配下位机 `1 kHz` 相位控制，半途混入平面绕障横移/转向极易卡死或掉台；② 2D 代价地图会将 `300 mm` 台阶竖直立面直接涂为不可逾越的死墙，且跨越动作中不能在台沿上做自由平面绕行；③ [`r2_mcu/mcu_node.py`](../r2_ws/src/r2_mcu/r2_mcu/mcu_node.py) 受理 `McuAction` 期间强制锁定 `MODE_STOP` 清零上位机速度——改为“台沿对正后发 `McuAction` 跨台，串口实时下发车底 `base_link` 定位 `(x, y, z, yaw, valid)` 由下位机闭环防打滑纠偏”与现有安全互锁完全自洽。

#### 2. 全向裁剪版 Nav2 的 5 项具体适配改法（与官方原装对照）

底层安装官方标准 ROS 2 Humble 二进制包（`ros-humble-navigation2`、`ros-humble-nav2-bringup` 及 `STVL` 插件），但不照搬官方默认 `bringup`、默认行为树与默认代价层，台面水平巡航须完成以下 5 处定制：

1. **单启 `map_server` 砍掉 AMCL，保证 TF 单发布者**
   - 不使用官方 `localization_launch.py`（会拉起 AMCL 抢发 `map → odom`），仅单独拉起 `map_server` 与生命周期管理；
   - 阶段 1 由 `sim_ideal_odom.py` 提供理想定位 TF 与 `/odom`，阶段 2 整体关闭并切换为 `lio_ws` 的 FAST-LIO2 + 赛前 PCD 旧图匹配，真值仅用于独立评分。
2. **防悬崖掉台 + `STVL` 消无围墙动态“鬼影”**
   - **静态禁区防跌落**：激光雷达扫不到台沿悬崖负障碍，直接从 `nvwa_v3.sdf` 导出分层静态图 `l1_map.pgm` 与 `l2_map.pgm`，在图上将台沿及跌落口内缩安全带涂黑（`l1_map` 同时封死坡道口，满足规则进台后不回地面/不伸入坡道）。每次进台或 L1 ↔ L2 跨台落稳后，由 `r2_task` 按顺序执行 `/map_server/load_map` 与 `clear_entirely_global/local_costmap`（清掉坡面或台阶立面残影），再切入 `MODE_NAV`。
   - **时间衰减消鬼影**：高台四周无远端高围墙（L1 围挡仅 `5 cm`），射线穿过移走的对方 R2 或石块后射向场外空中无回波（`0/Inf`），会导致默认 `ObstacleLayer` 的射线擦除（Raytrace Clearing）失效并留下永久假障碍黑点。局部障碍层改用 **`spatio_temporal_voxel_layer`（STVL 时空体素层）**，设置 `voxel_decay: 0.5 ~ 1.0 s`（`clearing: false`）按时间自动淘汰移走障碍；同时前置 `cloud_filter_node.py` 将去畸变点云转至贴合台面的水平车体系 `base_footprint`，仅截取 `z_rel ∈ [0.08, 1.20] m`，天然滤除本层地板与台下地面。
3. **避开车尾仰角盲区，删掉危险恢复行为（`Spin` / `BackUp`）**
   - MID-360 前倾安装（`10°` 或 `20°`）后正后方最低射线仰角向上（`+3°` / `+13°`），看不到车后低矮方块与台沿。用极简行为树 XML 替换官方默认恢复树，彻底移除盲目后退 `BackUp` 与原地自旋 `Spin`，遇阻直接失败回传 `r2_task` 切 `MODE_STOP` 停车或换塔位：
     ```xml
     <!-- bt_navigate_simple.xml：仅保留规划与路径跟踪，禁止在台上盲目倒车或原地自旋 -->
     <root main_tree_to_execute="MainTree">
       <BehaviorTree ID="MainTree">
         <PipelineSequence name="NavigateOnPlatform">
           <RateController hz="2.0">
             <ComputePathToPose goal="{goal}" path="{path}" planner_id="GridBased"/>
           </RateController>
           <FollowPath path="{path}" controller_id="FollowPath"/>
         </PipelineSequence>
       </BehaviorTree>
     </root>
     ```
   - 控制器同步严限反向速度上限（必要时外挂 `RotationShimController`，优先将具备下视视野的车头转向路径方向再前向行驶）。
4. **真实多边形动态 `footprint` 过 `1.0 m` 窄口 + 防旧图误吸越沿**
   - 禁用粗糙圆形 `robot_radius`（`0.70 × 0.70 m` 车体外接圆直径达 `0.99 m`，圆形膨胀会直接堵死 `1.00 m` 转运区开口），改配真实矩形多边形 `footprint`，并在空爪/抱石状态切换时动态更新包络，配合舵轮摆正车头纯横移顺畅过口且符合规则 4.3.3 垂直投影边界。
   - 定位侧按 [排除脏数据干扰计划](../livox_ws/docs/排除脏数据干扰.md) 用 `Self-CropBox` 剔除自家抱石回波，并对旧图匹配更新 `T_map_odom` 加残差门槛与单步跳变限幅，防止被场上新垒石塔带偏。
5. **舵轮全向 DWB、必补 `/odom.twist`、速度话题防撞名与转舵延迟保护**
   - **主选全向 DWB**：开启 `min_vel_y` / `max_vel_y` 发挥舵轮横移能力，不再以差速型 `RegulatedPurePursuit` 为主力；因此切 LIO 时，在 `lio_bringup` 中对连续位姿做平滑差分或融合下位机真实轮速**补齐车体系 `/odom.twist` 列为必做项**（避免 FAST-LIO2 / Point-LIO 原生零速锁死 DWB 动态窗口）。
   - **速度接线与限速/看门狗对齐**：在 `r2_nav` 中将 `controller_server` 输出重映射到内部 `/cmd_vel_nav_raw`，经 `velocity_smoother` 限幅平滑后发到 `/cmd_vel_nav` 交给 `r2_mcu` 仲裁（避开 Humble 默认把平滑前速度发到 `cmd_vel_nav` 的撞名问题）；Nav2 速度上限须与 [`mcu.yaml`](../r2_ws/src/r2_mcu/config/mcu.yaml) 对齐防静默截断，仿真联调时须同步关注 `r2_mcu` 的 `0.25 s` 墙钟（`STEADY_TIME`）看门狗在低 `RTF` 下误触发停车。
   - **舵轮转舵延迟与斜坡约束**：`velocity_smoother` 限制纵/横向加速度突变；传递区等 `90°` 折线拐点拆为两段目标先停稳归零再纯横移，并与电控确认底层具备劣弧反转及舵向未对齐前的余弦降速/驱动抑制保护；`9.73°` 斜坡段严限 `vy`/`wz` 防打滑。
6. **L2 狭小台面的保底 Plan B**
   - L2 平台总共 `3 × 3 m` 且中央有半径 `0.135 m` 圆柱基座，登台后距四角建塔点仅约 `0.5 ~ 1.2 m`。若实车联调发现 L2 双车与四塔环境下无需复杂栅格重规划，在 L2 上可直接停用全局规划，改由 `align_node` 按固定安全航点直线平移并配前向点云遇障停车，将裁剪版 Nav2 聚焦于跑动范围更大的 L1 台面。

## 12. 加入取石、放置和任务流程

第一版使用动作模拟接口：接到抓取/放置请求后，按设定延迟反馈成功、失败、超时或取消。任务程序据此推进、重试或停止，不必立即模拟夹爪与石块的所有接触细节。

任务示例可以是“到指定作业点 → 请求抓取 → 等待反馈 → 到放置点 → 请求释放”，具体比赛顺序和条件以后按核实规则和队内策略确定。

建议模拟接口至少包含动作编号、目标、超时、执行状态、结果与取消状态。重复请求不得触发不受控的重复动作。转运区继续使用固定场地坐标；天石、地石的识别接口与任务调度分开。

颜色/几何/深度识别、天石朝上颜色及方向后续再接入相机或点云仿真。Mustika 与中央柱顶部精对位保留为备用接口。即使仿真抓取成功，也不能据此认定真实夹持和完全释放条件成立。

## 13. 记录版本、实验条件与 rosbag

### 13.1 每轮记录最少这些信息

```text
实验日期 / 操作者：
机器 / 系统 / ROS / Gazebo 包版本：
工作空间 / 场景文件摘要：
机器人尺寸与底盘模型来源：
传感器参数 / 外参 / 噪声 / 随机种子：
第三方插件与算法的完整 commit SHA：
模式：理想定位 / 传感器定位
场地规则版本与已确认尺寸 / 教学场景：
运行命令 / 输入目标 / 持续时间：
仿真时间推进比例 / 接收频率 / CPU / 内存：
碰撞、终点误差、故障和恢复结果：
录包位置 / 已知限制 / 下轮只修改的变量：
```

```bash
date --iso-8601=seconds
dpkg-query -W 'ros-humble-ros-gz*' 'ignition-gazebo*'
sha256sum ~/r2_sim_ws/examples/sensor_sandbox.sdf \
  ~/r2_sim_ws/examples/bridge.yaml ~/r2_sim_ws/examples/sensor_sandbox.launch.py
```

记录的是实际值，不从本文复制“预期频率”充当测量结果。不要归档整个 shell 历史或输出无关凭据。

### 13.2 基础场景录包

同样执行第 4.3 节后，确认场景已运行且 `/clock` 已到达：

```bash
mkdir -p ~/robot_data/sim/bags
ros2 bag record --use-sim-time \
  -o "$HOME/robot_data/sim/bags/sensor-sandbox-$(date +%Y%m%d-%H%M%S)" \
  /clock /sim/points /sim/imu
```

先录约 30 秒，再按 Ctrl+C 正常结束。这个时长只是首次录包检查建议。查看实际新建目录：

```bash
# 替换为刚才实际生成的完整目录，不能直接运行占位内容。
ros2 bag info /home/rc/robot_data/sim/bags/实际录包目录
```

确认话题类型、消息数量、持续时间正确。接入整车后按实验目的增加 `/tf`、`/tf_static`、里程计、真值、速度与任务状态等话题；录 CustomMsg 时，读取机器也要加载消息定义。

### 13.3 回放与时钟

先停止现场仿真、传感器桥接及会发布相同数据的节点。下面选择“播放 bag 内已录的 `/clock`”这一种方式：

```bash
ros2 bag play /home/rc/robot_data/sim/bags/实际录包目录
```

消费者设置 `use_sim_time:=true`。**这个包已经录入 `/clock`，此处不再加 `--clock` 生成第二份时钟。**若使用不含 `/clock` 的其他包，可以另选 rosbag 的 `--clock` 方式；两种方案不要混用，回放后检查 `/clock` 的发布来源和时间推进。

回放只能重演录制数据，不能根据新的导航指令改变当时的传感器轨迹，因此不能替代闭环仿真。评估录包时还要记录播放倍率，不能把加速回放的 CPU 负载当成真实在线负载。

## 14. 性能与常见问题

### 14.1 性能从小场景测起

首先只开一个场景、一个雷达、一个 IMU；RViz 仅显示必要信息。先观察仿真时间相对真实时间推进多少，再解释接收频率。

- 点数、传感器频率、物体数量和渲染复杂度都会影响开销。
- 仿真慢可以用于逻辑调试，但不能据此宣称算法满足比赛实时性。
- 减少点数或频率会改变观测条件，必须记录，不能与原配置混作同一实验。
- 关闭 Gazebo GUI 可以减少界面负担，但 GPU 雷达可能仍需要可用渲染环境；“无界面”不等于完全不依赖图形栈。
- 同机仿真还额外消耗物理和渲染资源；算法在此时的 CPU 占用不能直接代表真车只运行算法时的资源需求。

### 14.2 按层排障

| 现象 | 优先检查 | 避免的误判 |
| --- | --- | --- |
| `ign: command not found` | Fortress 是否真正安装、环境和软件包版本 | 不盲目改成 `gz sim` 后继续混用库 |
| 窗口黑屏、OpenGL 错误 | 桌面会话、渲染日志、驱动和显示环境 | SSH 能连不代表图形环境可用 |
| 世界能打开但无传感器数据 | 是否播放、Sensors/Imu 插件是否加载、Gazebo 话题 | 不先怀疑 ROS 定位算法 |
| Gazebo 有数据，ROS 没数据 | bridge 的名字、类型、方向、配置路径和仿真域 | 修改 RViz 无法修复桥接失败 |
| ROS 有话题但 RViz 无点云 | 消息非空、frame、QoS、仿真时间 | Topic 名存在不代表测量有效 |
| 帧率明显下降 | 仿真时间比例、点数、渲染负载、订阅负载 | 不立即判定真实 MID-360 性能不足 |
| TF extrapolation | 时钟混用、不同步、重复发布或重置后残留状态 | 不以改系统时间掩盖错误 |
| 给 `/cmd_vel` 但不动 | 模型是否有对应控制器、桥接方向、是否暂停 | 第 5 节传感器台本来不能驱动 |
| 机器人抖动、飞起、穿地 | 碰撞重叠、惯量、关节和步长 | 不先调导航参数 |
| 定位静止也漂或初始化失败 | IMU、逐点时间、坐标与外参、初始化条件 | 不只调滤波器参数 |
| 点云在动但地图叠加错位 | world/map/传感器变换、尺度、图像 Y 翻转 | 不凭视觉拖到大致重合就验收 |
| 模拟成功但真车失败 | 模型假设、遮挡、材质、时间、驱动和执行器差异 | 不把仿真结果外推为实机结论 |

### 14.3 退出与恢复

移动测试先发零速并确认停止，再结束导航/任务、定位、桥接和世界进程；静态示例直接 Ctrl+C 正常退出。只处理本次启动的进程，不用批量 `killall` 清理整机。

本方案使用独立目录和临时终端环境，因此日常退出不需要改回真实雷达配置。若实际安装发生依赖变更，保存 apt 事务和测试记录，按具体包分析恢复方式；不执行泛化 `autoremove`，也不删除已有机器人工作空间。

## 15. 阶段里程碑与待办

| 阶段 | 完成物 | 可判定通过的证据 | 当前状态 |
| --- | --- | --- | --- |
| S0 基础环境 | 版本记录、Gazebo、ROS bridge | 场景可启动并正常退出 | 已安装，已通过无窗口启动和退出检查 |
| S1 传感器教学 | SDF、桥接配置、统一启动入口 | 点云、IMU、时钟有效，完成录包回放和 RViz 检查 | 无窗口、桌面 Gazebo 和录包回放通过，RViz 待验 |
| S2 底盘模型 | 简化底盘，后续更新为 R2 模型 | 指令/反馈、方向、停车正确 | 简化模型待实现，R2 参数待机械确认 |
| S3 场地与地图 | 有来源的三维场地、二维图、作业点 | 尺寸、坐标、通行性一致 | 待规则及实测核对 |
| S4 MID 仿真 | 固定提交的候选插件 + IMU | 消息、逐点时间、遮挡、外参检查 | 待评估 |
| S5 定位 | 已选 ROS 2 算法与配置 | 对照真值、初始化、运动和故障记录 | 待选型与实现 |
| S6 导航 | R2 专属 Nav2 配置 | A 到 B、绕障、失败反馈可重复 | 待实现 |
| S7 任务 | 动作模拟器与任务状态机 | 成功/失败/超时/取消均有明确行为 | 待实现 |
| S8 实机对照 | 真实录包和整车测试记录 | 明确仿真与实机差异 | 待执行 |

建议第一轮只验收 S0、S1，再做官方移动示例。R2 参数尚不齐时可以并行整理机械与场地清单，但不要靠猜测把 S2、S3 标成完成。

按实测结果更新本页和 [仓库总览](../README.md)。

## 16. 资料与本次验证范围

官方基础资料（2026-09-30 访问核对）：

- [ROS/Gazebo 配对与安装](https://gazebosim.org/docs/latest/ros_installation/)：Humble/Fortress 与 `ros_gz` 安装入口。
- [Gazebo 生命周期](https://gazebosim.org/docs/latest/releases/)与 [ROS 发行版生命周期](https://github.com/ros2/ros2_documentation/blob/humble/source/Releases.rst)。
- [Fortress 传感器教程](https://gazebosim.org/docs/fortress/sensors/)：GPU 雷达、IMU 和所需系统插件。
- [Fortress GPU 雷达实现](https://github.com/gazebosim/gz-sensors/blob/ign-sensors6/src/GpuLidarSensor.cc)：三维点云输出，与二维 LaserScan 区分。
- [Humble ros_gz_bridge](https://github.com/gazebosim/ros_gz/tree/humble/ros_gz_bridge)：消息类型、YAML 配置和桥接方向。
- [Fortress 移动教程](https://gazebosim.org/docs/fortress/moving_robot/)与 [场景教程](https://gazebosim.org/docs/fortress/sdf_worlds/)。
- [REP-103](https://github.com/ros-infrastructure/rep/blob/master/rep-0103.rst)、[REP-105](https://github.com/ros-infrastructure/rep/blob/master/rep-0105.rst)：单位、坐标和移动机器人参考系。
- [Nav2 Humble 地图服务](https://github.com/ros-navigation/navigation2/blob/humble/nav2_map_server/README.md)。
- [Humble rosbag 录制参数](https://github.com/ros2/rosbag2/blob/humble/ros2bag/ros2bag/verb/record.py)：`--use-sim-time` 与等待首条 `/clock` 的行为。
- [Livox ROS Driver 2](https://github.com/Livox-SDK/livox_ros_driver2)与 [FAST-LIO](https://github.com/hku-mars/FAST_LIO)：消息和定位接入要求。

第三方候选：[MID-360 Gazebo Sim 插件](https://github.com/jongbob1918/livox_mid360_gz_sim_ros2)。此链接仅作为待验证候选，不构成团队选型或质量保证。

静态语法与配置检查记录（2026-09-30）：

| 检查项 | 结果 | 说明 |
| --- | --- | --- |
| Markdown 代码围栏 | 通过 | 成对闭合 |
| 文档内 8 处本地相对链接 | 通过 | 目标均存在 |
| SDF XML 与桥接 YAML | 通过 | 分别由 XML 解析器、PyYAML 读取 |
| 传感器、世界时钟与桥接话题 | 通过 | 三条桥接配置与教学场景对应 |
| 实体外观/碰撞几何 | 通过 | 附件中两类几何一致 |
| 根目录入口 | 通过 | 已加入本指南链接 |

**上述检查不是 SDF 引擎语义验证。未进行 Gazebo 引擎加载、ROS 2 编译、图形渲染、插件源码全面审计、上位机性能或实机验证。**安装事务和命令运行结果仍须按上述阶段到机核对。

### 2026-11-23 上位机3接入记录

- SSH 核实上位机3系统为 Ubuntu 22.04.5。RViz2 与 rosbag2 已装，检查时 Gazebo 和 ROS 桥接尚缺，`cup.target` 为 inactive，未见所查的 CUP、Livox、Odin 或 R2 通信进程。
- 已创建 `/home/rc/r2_sim_ws/examples` 并同步三个示例，SHA-256 均与本机一致。干净的系统 Humble 环境执行 `ros2 launch ~/r2_sim_ws/examples/sensor_sandbox.launch.py --show-args` 成功，默认域为 `86`，支持 `headless:=true`。
- 已安装 Gazebo Fortress `6.18.0` 和 Humble `ros_gz_bridge` `0.244.27`。首轮运行发现 DART 和 OGRE2 的无版本插件链接位于配套 `-dev` 软件包，补装后通过。两次成功事务分别新增 96 和 62 包，合计约 320 MB，零升级、零卸载。下载遇到过期索引 404 后刷新 Ubuntu 索引。ROS 软件包通过临时镜像取得，APT 校验 ROS 索引签名和软件包哈希，系统源文件哈希保持一致。
- `headless:=true` 在 ROS 域 86 通过数据检查。约 5 秒采样中，`/clock`、点云和 IMU 时间戳均递增，点云约 10 Hz、IMU 约 200 Hz（按仿真时间计算）。一帧点云为 360×16，其中有 1390 个有限 XYZ 点，静止 IMU 加速度模长为 9.81 m/s²。
- 录包目录为 `/home/rc/robot_data/sim/bags/sensor-sandbox-20261123-221613`。约 8.8 仿真秒内记录 88 帧点云、1759 条 IMU 和 8795 条时钟消息。结束场景及桥接后播放原包，三路时间戳继续递增且点云有效，播放器退出码为 0。
- 安装事务和传感器检查结果位于上位机 `/home/rc/robot_data/sim/records/`，成功的在线和回放报告分别为 `sensor-sandbox-live-20261123-221543.json`、`sensor-sandbox-replay-20261123-221744.json`。当前场景使用教学传感器台。
- 首次桌面启动的 Ubuntu 报告记录 `ign gazebo gui` 以信号 11 退出。Gazebo GUI 日志显示主窗口缺少 `QtQuick.Controls`、`QtQuick.Controls.Material`、`QtQuick.Dialogs` 和 `QtQuick.Layouts`。补装上述 Qt 软件包和依赖共 14 个、约 14.6 MB，零升级、零卸载。
- 原启动命令已在上位机 X11 桌面复验。Gazebo 主窗口可见并加载 3D View，5 秒内收到递增的时钟、50 帧点云和 999 条 IMU。桌面日志与数据报告为 `sensor-sandbox-desktop-20261123-223629.log` 和 `sensor-sandbox-desktop-check-20261123-223707.json`。RViz 显示仍待验。
