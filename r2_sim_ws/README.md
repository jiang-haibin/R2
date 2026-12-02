# R2 国赛场地手动扫图指南

在上位机3用键盘移动一台虚拟 MID-360，边扫描边用 FAST-LIO2 建图，查看对照 Gazebo 真值的轨迹误差，最后保存 PCD 点云。运行环境为 Ubuntu 22.04、ROS 2 Humble 和 Gazebo Fortress。2026-11-24 用户反馈使用流程已跑通。

## MCU 通信与理想底盘

上位机3仿真域 87。在第一个终端启动场景和模拟 MCU。

```bash
source ~/r2_sim_ws/scripts/activate_ros.sh
ros2 launch ~/r2_sim_ws/launch/field.launch.py mcu:=true lio:=false
```

在第二个终端切入导航速度模式，持续发送前进指令。按 Ctrl+C 停止发送，MCU 命令超时后模型停住。

```bash
source ~/r2_sim_ws/scripts/activate_ros.sh
ros2 service call /set_mode r2_msgs/srv/SetMode '{mode: 1}'
ros2 topic pub -r 10 /cmd_vel_nav geometry_msgs/msg/Twist '{linear: {x: 0.18}}'
```

`/mcu_state.commanded_velocity` 记录 MCU 已受理的命令。`/sim/chassis/cmd_vel` 把仲裁后的车体系速度送给 Gazebo，`/sim/chassis/odom` 的 `twist.twist` 根据模型位姿变化给出仿真实速。前进、左移为 m/s，逆时针转向为 rad/s。可在已加载仿真环境的终端用 `ros2 topic echo /sim/chassis/odom --field twist.twist` 观察反馈。键盘联调选择 `mode: 3` 后运行 `python3 ~/r2_sim_ws/tools/teleop.py --ros-args -r /sim/mid360/cmd_vel:=/cmd_vel_manual`。机构抓放使用模拟 Action，夹持传感器状态仍为未知。

雷达光心默认位于本次轮下水平行驶面上方 **0.60 m**。默认 L1 台面场地 Z 为 0.60 m，光心 Z 为 1.20 m。换层起测时，同时指定该层的平面位置和 `surface_z`。例如地面可追加 `spawn_x:=-4.4 spawn_y:=-4.4 surface_z:=0`，L2 可追加 `spawn_x:=-0.8 spawn_y:=-0.8 surface_z:=0.90`，对应光心 Z 为 0.60 m 和 1.50 m。理想底盘在选定高度平移和转向。手动扫图的绝对光心高度仍可用 `spawn_z` 显式覆盖。以上为仿真安装口径，实车参数待机械定型。

## 启动和操作

在**上位机3的桌面**打开终端。每个新终端只需加载统一环境脚本（已收敛 Humble、`livox_ws`、`lio_ws`、`r2_sim_ws` 及默认 `ROS_DOMAIN_ID=87`、`ROS_LOCALHOST_ONLY=1`、`IGN_PARTITION=r2_sim_87`）：

```bash
source ~/r2_sim_ws/scripts/activate_ros.sh
```

**终端 1 打开 Gazebo 并启动定位。**

```bash
ros2 launch ~/r2_sim_ws/launch/field.launch.py
```

**终端 2 启动误差显示。** 移动前先运行，等它开始打印误差。第一对有效位姿用于对齐起点和航向。

```bash
python3 ~/r2_sim_ws/tools/lio_error.py
```

**终端 3 控制雷达。** 焦点留在这个终端。W/S 前后，A/D 左右，Q/E 转向，空格停车，X 退出。停止输入约 0.28 秒后速度清零。

```bash
python3 ~/r2_sim_ws/tools/teleop.py
```

**另开一个桌面终端查看点云。** Gazebo 窗口显示既定场地和雷达位置，RViz 显示算法测到的点云。若需要手动选显示项，`Fixed Frame` 用 `camera_init`，`/cloud_registered` 显示已配准扫描，`/Laser_map` 显示累计地图。

```bash
rviz2 -d "$(ros2 pkg prefix --share fast_lio)/rviz/fastlio.rviz" --ros-args -p use_sim_time:=true
```

**扫完后停住雷达，再保存点云。** 用已加载环境的终端运行保存命令。

```bash
ros2 service call /map_save std_srvs/srv/Trigger '{}'
```

等待服务返回 `success=True`，再按终端 1 打印的完整路径确认 PCD 文件。每次启动生成一个新的目标文件名，路径在 `~/robot_data/sim/maps/`。保存完可按 X 退出键盘控制，再用 Ctrl+C 退出误差和场地进程。

默认起点在红方 L1，场地坐标 `(-2.2, 0.5, 1.2)` m。Z 以地面为零，默认雷达比 L1 顶面高 0.60 m，手动平移保持出生高度。换位置时指定 `spawn_x`、`spawn_y`，换行驶面时同时指定 `surface_z`。单独对照绝对高度时使用 `spawn_z`。从 SSH 启动可加 `headless:=true`，只试扫雷达可加 `lio:=false`。

## 文件和构建位置

上位机运行目录是 `/home/rc/r2_sim_ws`，对应本仓库中的 `r2_sim_ws/`。

| 相对路径 | 负责的事 |
| --- | --- |
| [`worlds/nvwa_v3.sdf`](worlds/nvwa_v3.sdf) | 摆放赛场固定几何和地面标识 |
| [`models/mid360.sdf`](models/mid360.sdf) | 定义单雷达、内置 IMU 和 Gazebo 速度插件 |
| [`config/field_bridge.yaml`](config/field_bridge.yaml) | 配置 Gazebo 和 ROS 之间的话题方向 |
| [`config/mid360_fastlio.yaml`](config/mid360_fastlio.yaml) | 设置 FAST-LIO2 的输入、点云滤波和外参 |
| [`launch/field.launch.py`](launch/field.launch.py) | 启动场地、生成雷达、配置通信域并按需启动定位 |
| [`scripts/activate_ros.sh`](scripts/activate_ros.sh) 和 [`scripts/build_ros.sh`](scripts/build_ros.sh) | 一键加载仿真运行环境与隔离构建仿真插件 |
| [`tools/teleop.py`](tools/teleop.py) 和 [`tools/lio_error.py`](tools/lio_error.py) | 分别负责终端键盘和轨迹误差显示 |

上位机的 MID-360 插件源码在 `r2_sim_ws/src/livox_mid360_gz_sim/`，由 `colcon` 构建到 `r2_sim_ws/install/`。FAST-LIO2 独立构建在 `~/lio_ws/install/`，源码在 `~/lio_ws/src/FAST_LIO_ROS2/`。两个构建都复用 `~/livox_ws` 的消息定义。场景 SDF、桥接 YAML 和本项目 Python 入口由运行时直接读取。点云及日志存放在 `~/robot_data/sim/`。

## MID-360 仿真怎么部署进去

### 1. 把扫描算法编成 Gazebo 能加载的插件

使用第三方 `livox_mid360_gz_sim` 的固定版本。上位机直拉较慢，当时在电脑上核对提交 `f098433a5d662041392d45dee75df1a6b05c74b9` 后打包传到上位机的 `~/r2_sim_ws/src/livox_mid360_gz_sim/`。编译时用 Fortress 开发库，并从 `~/livox_ws` 加载已经编译好的 `livox_ros_driver2/msg/CustomMsg` 定义。实机驱动进程不需要启动。 [固定版本源码](https://github.com/jongbob1918/livox_mid360_gz_sim_ros2/tree/f098433a5d662041392d45dee75df1a6b05c74b9)

下面是上位机已有源码和依赖时，使用隔离构建脚本复现这一步的构建命令。

```bash
bash ~/r2_sim_ws/scripts/build_ros.sh --packages-select livox_mid360_gz_sim
```

CMake 会生成实际的 C++ 共享库 `build/livox_mid360_gz_sim/liblivox_mid360_gz_sim_plugin.so`。`install/livox_mid360_gz_sim/lib/` 下同名文件指向它。扫描图案 `mid360-real-centr.csv` 随包安装到 `share/livox_mid360_gz_sim/config/`。当你执行 `source ~/r2_sim_ws/scripts/activate_ros.sh` 时，包的环境钩子把库所在目录加到 Fortress 的 `IGN_GAZEBO_SYSTEM_PLUGIN_PATH`，Gazebo 才能按库名找到它。

### 2. 让雷达模型声明插件，再生成到比赛场地

`models/mid360.sdf` 定义雷达刚体 `mid360_link`。文件中给这个模型挂了扫描插件和 `VelocityControl`，还在 `mid360_link` 下定义了 Gazebo 自带的 IMU。下面是扫描插件的实际关键配置节选。 [雷达模型](models/mid360.sdf)

```xml
<plugin filename="liblivox_mid360_gz_sim_plugin.so"
        name="livox_mid360_gz_sim::LivoxMid360GzPlugin">
  <link_name>mid360_link</link_name>
  <frame_id>mid360_link</frame_id>
  <topic>/livox/lidar</topic>
  <csv_file_name>__MID360_PATTERN__</csv_file_name>
  <update_rate>10.0</update_rate>
  <samples>20000</samples>
  <downsample>2</downsample>
</plugin>
```

`field.launch.py` 通过 ROS 包索引取得 CSV 的绝对路径，替换 `__MID360_PATTERN__`，然后把整段模型 XML 交给 `ros_gz_sim create`。`create` 调用世界 `nvwa_v3` 的生成服务，Gazebo 在指定位置创建模型并加载它的 `.so`。因此只在 Gazebo 打开 `worlds/nvwa_v3.sdf` 会看到场地，要用 `field.launch.py` 才会插入雷达。 [模型生成代码](launch/field.launch.py)

### 3. 插件怎么算出 MID-360 的扫描

插件从 CSV 读取每条射线的角度，按图案顺序发射。它以两次更新之间的模拟时间作为扫描区间，在区间内插值雷达的平移与旋转，让每条射线从其采样时刻对应的位姿出发。射线和场地 SDF 里的方盒、平面碰撞体求交，再应用距离噪声和丢点配置。目标为 10 Hz，每帧从 20000 个图案位置隔点取样，发布 10000 条发射记录。无回波槽位保留为零坐标，所以发射记录数会大于有效回波数。

`CustomMsg` 的 `header.stamp` 和 `timebase` 对应扫描起点，`offset_time` 是每个点相对起点的纳秒偏移。插件直接向 ROS 2 发 `/livox/lidar`，另提供用于显示的 `/livox/lidar/points` 和用于评估的 `/sim/ground_truth/odometry`。200 Hz 的 IMU 数据和 `/clock` 由 `ros_gz_bridge` 转回 ROS。FAST-LIO2 走原有的 Livox 消息接口，仿真雷达和 IMU 同轴同原点。 [扫描与消息发布源码](https://github.com/jongbob1918/livox_mid360_gz_sim_ros2/blob/f098433a5d662041392d45dee75df1a6b05c74b9/src/livox_mid360_gz_plugin.cpp) · [桥接配置](config/field_bridge.yaml)

如果想单独看雷达，按上手步骤加载仿真环境，把场地命令加上 `lio:=false`。另开同一 ROS 域的终端，用下面两条看消息类型和实际频率。启动日志出现 `Loaded 800000 CSV rays` 表示整个扫描图案已加载。比赛场地的有效回波数还取决于射线能打到多少碰撞表面。

```bash
ros2 topic type /livox/lidar
ros2 topic hz /livox/lidar
```

## 技术路线

### 1. 用 SDF 摆出场地，给虚拟雷达提供可测表面

场地取女娲补天竞技赛 V3 的图 1–4、术语定义和附录 3。坐标原点是场地中心，X 向图上东侧，Y 向北侧，Z 向上。场内地面 11 × 11 m，L1 6 × 6 m、顶面高 0.60 m，L2 3 × 3 m、顶面高 0.90 m。SDF 的 `visual` 定义你在 Gazebo 看到的形状，`collision` 定义模拟扫描可查询的形状。当前扫描插件查询方盒和平面，坡道用斜盒，圆柱基座的扫描外轮廓用六个交叉方盒近似，地面标识只配置 `visual`。 [国赛组委会 V3 发布页](https://www.robocon.org.cn/sys-nd/136.html)

### 2. 把按键传给雷达，把传感器读数传回 ROS

`teleop.py` 将按键变为速度消息 `Twist`，发到 `/sim/mid360/cmd_vel`。桥接把它送给 Gazebo 的 `VelocityControl` 插件，由插件移动单个雷达刚体。下面一行用单调时钟判断按键命令是否仍有效，循环超时后发布零速度。 [键盘实现](tools/teleop.py)

```python
publisher.publish(command if time.monotonic() < expires else Twist())
```

雷达扫描插件沿 CSV 指定的非重复图案取样，并在一帧内插值各条射线发出时的雷达位姿。以 10 Hz 为目标发布 `/livox/lidar`，消息 `CustomMsg` 带逐点时间 `offset_time`。仿真 IMU 和仿真时钟分别经桥接成为 `/livox/imu` 与 `/clock`。雷达点云与真值来自扫描插件的 ROS 发布接口。 [雷达模型](models/mid360.sdf) · [桥接配置](config/field_bridge.yaml)

### 3. FAST-LIO2 用点云和 IMU 同时跟踪位置并建图

IMU 提供旋转和加速度，逐点时间让算法能补偿同一帧扫描期间的运动。FAST-LIO2 将点云和已累积地图匹配，再更新位姿与局部地图。当前仿真让雷达和 IMU 共轴、同原点，因此使用单位旋转和零平移外参。实车要换成测得的雷达至 IMU 外参。下面是仿真配置中直接接入两路数据的部分。 [定位参数](config/mid360_fastlio.yaml)

```yaml
common:
  lid_topic: /livox/lidar
  imu_topic: /livox/imu
  time_sync_en: false
  time_offset_lidar_to_imu: 0.0
```

`field.launch.py` 为 FAST-LIO2 设置 `use_sim_time=True`，让这些时间戳都对应 Gazebo 仿真时间。输出 `/Odometry` 是估计的连续位姿，扫描结果用 `/cloud_registered` 和 `/Laser_map` 查看，`/map_save` 保存 PCD。这条链路用于同次建图期间的里程计评估。 [启动入口](launch/field.launch.py)

### 4. 让误差工具单独比较估计位姿和真值

`lio_error.py` 取 `/Odometry` 的估计时间戳，在两帧 `/sim/ground_truth/odometry` 之间插值真值。两帧需夹住该估计时刻，间隔最多 0.15 s。先在第一对有效样本上对齐起点与航向，再对后续轨迹求差。真值话题只用于评估。 [误差实现](tools/lio_error.py)

| 输出 | 含义 |
| --- | --- |
| `XY` | 当前水平距离误差，单位 m |
| `Z` | 当前垂直误差，单位 m，正值表示估计更高 |
| `Yaw` | 当前航向误差绝对值，单位度 |
| `3D RMSE` | 对齐以来，所有已配对三维位置误差的均方根，单位 m |
| `N` | 已纳入计算的样本数 |

## 用数据流排查

先按上手步骤加载环境。`field.launch.py` 默认继承启动终端的 `ROS_DOMAIN_ID`（未预设时为 `87`）；在其他终端看不到数据时，先用 `echo $ROS_DOMAIN_ID` 确认观察终端与启动仿真时使用的 `domain_id` 完全一致，再运行下面的检查命令。

```bash
ros2 topic list -t --no-daemon
ros2 topic echo /clock --once
ros2 topic echo /Odometry --once
```

若有时钟，继续确认 `/livox/lidar` 为 `livox_ros_driver2/msg/CustomMsg`，`/livox/imu` 为 `sensor_msgs/msg/Imu`。定位启动日志会在 IMU 初始化、地图初始化后给出提示。若能收到 `/Odometry` 但误差不刷新，再检查 `/sim/ground_truth/odometry` 是否同步发布。

## 第三方版本

- MID-360 扫描插件固定到 `f098433a5d662041392d45dee75df1a6b05c74b9`。该版本按实际 CSV 图案发射非重复扫描，每帧处理 10000 条射线（从 20000 个位置隔点采样），目标 10 Hz。 [插件源码](https://github.com/jongbob1918/livox_mid360_gz_sim_ros2/tree/f098433a5d662041392d45dee75df1a6b05c74b9)
- FAST-LIO2 使用 `FAST_LIO_ROS2` 的 `2fffc570a25d0df172720bac034fbdb6a13d2162` 和提交固定的 ikd-Tree。只加载 `livox_ws` 的 ROS 消息定义。 [定位源码](https://github.com/Ericsii/FAST_LIO_ROS2/tree/2fffc570a25d0df172720bac034fbdb6a13d2162)

## 上位机3 验证记录

2026-11-24（东京时间）。场景与模型均通过 Fortress 的 `ign sdf -k`。MID-360 插件构建在 `/home/rc/r2_sim_ws/install/`，FAST-LIO2 构建在 `/home/rc/lio_ws/install/`。Gazebo 桌面和无窗口启动均通过。通过实际键盘程序检查前后、左右、转向，以及松键后停止。

默认 `spawn_z=1.2 m` 的桌面短测中，首帧的 10000 条发射记录里有 110 个非零回波。对 126 个时间对齐的估计位姿，累计三维位置 RMSE 为 0.323 m，其中一次打印的水平误差为 0.613 m。该数字对应这条短路线、雷达高度和点云配置。此场景开阔且固定结构低，回波稀疏是已观察到的条件。

成功保存的桌面试扫点云位于 `/home/rc/robot_data/sim/maps/nvwa-v3-20261123-230507-062826.pcd`，PCD 头记录 1905 个点。键盘检查和时间对齐误差记录分别是 `/home/rc/robot_data/sim/records/nvwa-v3-desktop-keyboard-check-20261123-230525.json` 和 `nvwa-v3-aligned-errors-20261123-230525.log`，文件名使用上位机时区。
