# MID-360 + FAST-LIO2 部署指南：统一 lio_ws 方案

## 上位机3实机部署与启动

接雷达、启动 FAST-LIO2、切到 Point-LIO、录制保存 PCD 或打开 RViz，统一按 [MID-360 使用说明](README.md) 操作。

2026-11-26 已在上位机3 `pc-Default-string` 的 Ubuntu 22.04 / ROS 2 Humble 环境部署两套定位程序。两者共用 `/home/rc/lio_ws` 和 `/home/rc/livox_ws` 的驱动消息。FAST-LIO2 复用已有可执行文件。Point-LIO 采用固定提交 `155f46da0b1eb3fc7c7facf43b00cb124631c807`，已在该机完成 Release 构建。[Point-LIO 固定源码](https://github.com/LihanChen2004/Point-LIO/tree/155f46da0b1eb3fc7c7facf43b00cb124631c807)

两份参数均来自对应算法完整的 MID-360 模板，使用 `use_sim_time=false`，订阅 `/livox/lidar`（`livox_ros_driver2/msg/CustomMsg`）和 `/livox/imu`（`sensor_msgs/msg/Imu`）。雷达与内置 IMU 的平移保留模板初值 `[-0.011, -0.02329, 0.04412]` m，车体安装外参需另行标定。首次运行采用里程计配置，两者均关闭自动存 PCD，FAST 同时关闭累计整图发布。

2026-11-26 离线检查时，两个进程分别加载了上述参数。ROS 图可见 FAST 的 `/Odometry` 和 Point 的 `/aft_mapped_to_init` 发布接口，当时两路输入的发布者数均为 0。

11 月 26 日使用 `bash ~/lio_ws/scripts/build_ros.sh --packages-select point_lio` 构建了 Point-LIO。该脚本加载构建环境并限制编译并行度。

### 2026-11-30 真雷达短测

上位机3 `pc-Default-string` 的 `enp3s0`（`192.168.1.50/24`）直连 MID-360（`192.168.1.102`），3 次 ping 均收到回复。在实机 ROS 域 `81` 用 `msg_MID360_launch.py` 启动一份驱动，依次运行两个算法。收到的首帧 Livox `CustomMsg` 有 20,256 个点。重启驱动后的 8 秒窗口内，收到 80 帧点云和 1,601 条 IMU 消息，按各自首末接收时间计算分别为 10.00 Hz 和 200.00 Hz。

| 算法 | 里程计话题 | 收到首条后约 12 秒的采样 |
| --- | --- | --- |
| FAST-LIO2 | `/Odometry` | 121 条，10.00 Hz |
| Point-LIO | `/aft_mapped_to_init` | 121 条，10.00 Hz |

两组位姿均为 `camera_init → body`，时间戳逐条递增，位置为有限值，四元数模长与 1 的差均小于 0.01。FAST-LIO2 初始化时跳过一次扫描，随后建立局部地图并持续输出。两次短测均无独立位置参考，动态轨迹精度、旧图重定位和长时间运行仍待验证。

**驱动退出异常。** 两次停止默认驱动时，均在 SDK 打印反初始化完成后报退出码 `-7`（`SIGBUS`）。其中一次只向 `ros2 launch` 发送 Ctrl+C，由 launch 转发给节点。单次临时加 `--disable-external-lib-logs` 仍复现。三次内核记录的故障位置均在 `libspdlog.so.1.9.2`。异常后重新启动可恢复两路数据。

#### 驱动退出原因与修复验证

2026-11-30 在上位机3使用真实 MID-360 和单独的 ROS 域 `82`，只运行 Livox 驱动和观测节点。Ctrl+C 后，SDK 完成反初始化。调试器捕获到进程退出时 SDK 的 `std::shared_ptr<spdlog::logger>` 析构，进入系统 `libspdlog.so.1.9.2` 的 `_M_dispose()` 后触发 `SIGBUS`。SDK 1.3.1 带的 spdlog 为 1.3.1，系统 ROS 日志库使用 spdlog 1.9.2。在该机按两侧头文件分别编译测得 `sizeof(spdlog::logger)` 为 120 和 208 字节。动态链接跟踪也确认 SDK 的同名析构函数绑定到了系统库。SDK 的日志对象跨了两个不兼容的 C++ 二进制接口。[Livox SDK 日志对象源码](https://github.com/Livox-SDK/Livox-SDK2/blob/v1.3.1/sdk_core/base/logging.cpp) · [SDK 随附的 spdlog 版本](https://github.com/Livox-SDK/Livox-SDK2/blob/v1.3.1/3rdparty/spdlog/spdlog/version.h)

使用 `~/third_party/Livox-SDK2-build-local` 中同一批 Release 目标文件对照。原样重新链接所得文件与原系统 SDK 共享库的 SHA-256 一致。临时版本只在链接时把匹配 `*spdlog*` 的符号设为库内私有，相关导出定义从 421 个降到 0，其余导出符号名称集合相同。每轮均核对驱动实际加载的库，并在收到 48 帧真点云、650 条 IMU 消息后向该驱动发送一次 SIGINT。

| 运行顺序 | 使用的 SDK | 驱动进程退出结果 |
| --- | --- | --- |
| 第 1 轮 | 原系统 SDK 共享库 | `-7`（`SIGBUS`） |
| 第 2 至 4 轮 | 日志符号私有的临时库 | 连续 3 次退出码 `0` |
| 第 5 轮 | 原系统 SDK 共享库 | 再次 `-7` |

在没有雷达数据的隔离网络中也捕获了另一种退出故障。停止 4 秒后主线程仍停在 `DriverNode::~DriverNode() → std::thread::join()`，两个采集线程分别停在 `Semaphore::Wait()`。原接口 `Lds::RequestExit()` 只设置退出标志。

#### 正式部署与复验

2026-11-30 将修复部署到上位机3 `/home/rc/livox_ws`。构建时把 PIC 版 Livox SDK 1.3.1 静态链接进驱动组件，用 `--exclude-libs,liblivox_lidar_sdk_static.a` 将 SDK 符号限制在组件库内。验收时检查了组件的动态依赖和实际进程映射。安装区替换的是 `liblivox_ros_driver2.so`，实际加载的 launch 与 MID-360 JSON 已核对校验值。

停止时先把退出标志原子地设为真，再同时唤醒点云和 IMU 等待线程。线程在醒来后先检查退出标志。初始化后的 3 秒等待也能被停止请求提前解除。[驱动补丁及构建脚本](livox_shutdown_fix.patch)

| 正式版本的验收工况 | 实测结果 |
| --- | --- |
| 实机域 `81`，真 MID-360，按日常 `msg_MID360_launch.py` 启停 3 轮 | 点云约 10 Hz，IMU 约 200 Hz。三轮均正常退出，约 0.77～1.27 秒 |
| 同一次实机采集中分别启动 FAST-LIO2 和 Point-LIO | 各采到 80 条递增时间戳的里程计，均为 10 Hz |
| 隔离网络，SDK 初始化后约 0.22 秒停止 | 无点云和 IMU 输入，约 1.37 秒正常退出 |
| 隔离网络，SDK 初始化后无输入等待约 7 秒再停止 | 无点云和 IMU 输入，约 1.57 秒正常退出 |

无输入验收在具有相同主机地址的独立网络命名空间内完成。真雷达物理拔线后的停机和恢复另待现场验证。测试所启的节点已退出，接收端口已释放。

维护入口为 `bash ~/livox_ws/scripts/build_ros.sh`，负责加载干净的 Humble 环境、构建组件专用 SDK 和 Livox 驱动。原源码、原组件库、补丁、校验清单及实测日志保存在上位机 `~/robot_data/deployment/mid360-shutdown-20261130/`。正式驱动组件的 SHA-256 为 `dbf133b0f939881b25e652304f389bad7b1ddce98dfb96afc18ec9124f82538b`。[重建说明](env_setup.md#5-构建-ros-2-驱动)

#### 单终端扫描入口与退出自动存图

2026-11-30 在上位机3 `/home/rc/lio_ws` 部署 `launch/scan.launch.py` 与 `config/scan.rviz`，支持单终端拉起 `msg_MID360_launch.py`、选定前端（`algorithm:=fast|point`）、RViz（`rviz:=true|false`）及建图落盘开关（`save_pcd:=true|false`、`pcd_path`），并在启动前核验实机域、UDP 接收端口与既有节点占用。

上游 `FAST_LIO_ROS2` 原版将 `pcl_wait_save` 累积代码注释、仅在 `/map_save` 服务回调中写出 `pcl_wait_pub`，且 `SigHandle` 调用 `rclcpp::shutdown()` 后信号处理器恢复为 `SIG_DFL`，会被 `ros2 launch` 转发的二次 `SIGINT` 直接终止（退出码 `-2`）。已在 `/home/rc/lio_ws/src/FAST_LIO_ROS2/src/laserMapping.cpp` 补齐退出时自动写出非空 `pcl_wait_pub` 并在 `rclcpp::shutdown()` 后将重复 `SIGINT`/`SIGTERM` 设为 `SIG_IGN`，用 `bash ~/lio_ws/scripts/build_ros.sh --packages-select fast_lio` 重建。隔离域 `83` 连续两次 `SIGINT` 实测：FAST-LIO2 与 Point-LIO 均以退出码 `0` 正常结束并自动落盘写出非空 `.pcd`（Point-LIO 由 `scan.launch.py` 自动从 `PCD/scans.pcd` 归档至 `~/robot_data/maps/pointlio/`）。备份与补丁位于上位机 `~/robot_data/deployment/fastlio-exit-save-20261130/`。[退出自动存图补丁](fastlio_exit_save.patch) · [日常快捷命令](README.md)

## 2026-10-22 工程方案与历史操作

本文负责 FAST-LIO2 的里程计、建图和重定位步骤，并说明两算法共用工程的安排；Point-LIO 的算法细节见 [Point-LIO 部署指南](point_lio_guide.md)。

下文保留 10 月 22 日的源码可行性核查、建图和重定位设计。已有上位机3的操作入口见 [MID-360 使用说明](README.md)。统一启动包和车体接口适配器仍属后续设计。

## 1. 可行性核查结论

**可以采用“一个定位工程、两个独立算法包、一个统一启动入口、运行时二选一”。源码结构上未发现阻断；实际联合构建与运行仍待上位机验证。**

| 核查项 | 已核实的源码事实 | 结论 |
| --- | --- | --- |
| ROS 包 | FAST 为 fast_lio，Point 为 point_lio，均为 ament_cmake | 可由 colcon 分包构建，不合并 CMake |
| 可执行文件 | fastlio_mapping 与 pointlio_mapping，分别安装到各自 lib/包名 | 未发现可执行名和安装目标冲突 |
| 配置安装 | 分别进入 share/fast_lio 和 share/point_lio | 同名配置文件不会互相覆盖 |
| 自有库和消息 | FAST 的生成消息归属 fast_lio；Point 没有与它同名的共享库安装目标 | 未发现直接的库名、消息包名冲突 |
| 内部头文件 | 各自在自己的 include 中编译 | 相似头文件名不要求合并源码 |
| 依赖 | 两者使用 Livox Driver 2、PCL、Eigen、Python 开发库和 OpenMP | 可复用相同 underlay；实际 ABI、编译器和链接仍须实编 |
| 运行输出 | 两者存在同名点云、轨迹和原生 frame | 必须二选一；统一入口还需隔离原生输出 |
| 文件路径 | 两者含编译时 ROOT_DIR，用于日志或地图 | 迁移后重新构建，不能只搬 install |

证据：[FAST 固定 CMake](https://github.com/Ericsii/FAST_LIO_ROS2/blob/2fffc570a25d0df172720bac034fbdb6a13d2162/CMakeLists.txt)、[Point 固定 CMake](https://github.com/LihanChen2004/Point-LIO/blob/155f46da0b1eb3fc7c7facf43b00cb124631c807/CMakeLists.txt)。package.xml 不是完整依赖清单，例如 Point 的内部头文件还直接引用 [glog](https://github.com/LihanChen2004/Point-LIO/blob/155f46da0b1eb3fc7c7facf43b00cb124631c807/include/ivox/ivox3d.h)。

这里明确使用 **FAST-LIO2 第二代实现**。仓库和 ROS 包仍沿用 FAST_LIO、fast_lio 名称；所选移植 README 明确包含 [FAST-LIO 2.0](https://github.com/Ericsii/FAST_LIO_ROS2/blob/2fffc570a25d0df172720bac034fbdb6a13d2162/README.md#fast-lio-20-2021-07-05-update)。后文 lidar_type=1 是 Livox 类型编号，与算法代数无关。

## 2. 工程组织与统一入口设计

建议的**上位机目录**如下，尚未在本轮创建：

~~~text
/home/rc/livox_ws/                   复用已有驱动和消息定义，不复制第二份
/home/rc/lio_ws/
  src/
    FAST_LIO_ROS2/                  独立 fast_lio 包
    Point-LIO/                      独立 point_lio 包
    lidar_localization_ros2/         需要重定位时增加的公共定位模块
    ndt_omp_ros2/                    公共定位模块的依赖
    lio_bringup/                     待实现的薄启动与接口包
  config/
    fastlio/                        FAST 的完整参数
    pointlio/                       Point 的完整参数
    localization.yaml               公共地图定位参数
/home/rc/robot_data/
  bags/mid360/                      两算法共用的原始数据
  maps/fastlio/<地图版本>/           PCD、参数、生成版本与坐标说明
  maps/pointlio/<地图版本>/          同上，独立保存
~~~

同一工程可以有公共定位依赖和一个薄包装包；两个算法核心仍独立。不要把驱动再次 clone 到 lio_ws，也不要将两套 CMake 用 add_subdirectory 拼成一个包。

| 计划中的统一启动参数 | 含义 |
| --- | --- |
| algorithm | fastlio 或 pointlio，启动时只选择一个 |
| mode | odometry、mapping、localization |
| start_driver | 复用已有单实例，或由入口启动一份；禁止重复采集 |
| frontend_config | 所选算法的完整参数路径 |
| map | 定位时使用的地图及版本、坐标记录 |
| use_sim_time | 实时或 bag 回放，禁止同时启动真实源 |

**这张表是接口约定，统一 launch 尚未实现；当前不能执行 lio_bringup 启动命令。** 在实现前，后文使用各算法原生入口分步验证，不能把这些原生输出当作已经统一的车体接口。

统一入口后续只负责选择前端、加载参数、控制模式和生命周期；另一个小适配节点负责真实坐标变换与有效性。没有必要增加多层脚本，也不合并算法核心。

## 3. 共用环境与工作空间的后续搭建

### 3.1 先核查旧环境

依据 [软件架构与现状](../../docs/architecture.md) 和 [安装与配置说明](env_setup.md)，上位机3已有 Humble 和 `livox_ws` 的构建及实机取流验证。2026-11-30 核对雷达口为 `enp3s0`、主机 `192.168.1.50`、雷达 `192.168.1.102`；接板或换雷达时仍以现场核查为准。

CUP 与 RC 共机，实机工作前仍应核查后台与手动实例（同机 CUP 赛后归档位于本机离线资料目录，2026-12-09 已在上位机3 远程停用 CUP 自启依赖并复核 `cup.target` 为 `disabled/inactive`、无残留进程）。不因 CUP 结束而删除共享依赖或随意覆盖公共配置。

以下命令均在上位机 Ubuntu Bash 执行：

~~~bash
hostname
date -Iseconds
ip -br addr
ip route get 192.168.1.102
df -h / "$HOME"
free -h
systemctl status cup.target 'cup@*.service' --no-pager
pgrep -af 'livox|LivoxViewer|livox_viewer|fastlio|pointlio|lidar_localization|odin'
~~~

实际地址改变时使用现场值。已有 SDK 和驱动优先复用。从零安装见 [MID-360 安装与排查](env_setup.md)。官方驱动 `build.sh` 会清理构建和安装目录，项目重建入口为 `~/livox_ws/scripts/build_ros.sh`。

核对 Livox 包时，在新 Bash 终端加载驱动工作空间。

~~~bash
source ~/livox_ws/scripts/activate_ros.sh
ros2 pkg prefix livox_ros_driver2
~~~

各终端须使用一致的 ROS_DOMAIN_ID、RMW 和 DDS 配置；需要代理或图形显示时显式恢复必要环境。不要自动加载旧 fastlio_ws、pointlio_ws、localization_ws。

### 3.2 固定两套源码

| 组件 | 固定提交 |
| --- | --- |
| Ericsii/FAST_LIO_ROS2，ros2 分支 | 2fffc570a25d0df172720bac034fbdb6a13d2162 |
| LihanChen2004/Point-LIO，grid_map_ros2 分支 | 155f46da0b1eb3fc7c7facf43b00cb124631c807 |

仅对全新目录执行；已有目录先检查版本与改动，不覆盖、不 reset：

~~~bash
mkdir -p ~/lio_ws/src
git clone --branch ros2 --recursive \
  https://github.com/Ericsii/FAST_LIO_ROS2.git ~/lio_ws/src/FAST_LIO_ROS2
git -C ~/lio_ws/src/FAST_LIO_ROS2 checkout --detach \
  2fffc570a25d0df172720bac034fbdb6a13d2162
git -C ~/lio_ws/src/FAST_LIO_ROS2 submodule update --init --recursive

git clone --branch grid_map_ros2 \
  https://github.com/LihanChen2004/Point-LIO.git ~/lio_ws/src/Point-LIO
git -C ~/lio_ws/src/Point-LIO checkout --detach \
  155f46da0b1eb3fc7c7facf43b00cb124631c807
~~~

旧工作空间已有源码改动时，先保存 diff、实际参数和地图，明确补丁用途；不要把旧 build/install 拷进新工程。新方案不要求此前 Point 的 TF 改名或整函数点云补丁。

### 3.3 依赖和构建验收顺序

先模拟联合依赖事务：

~~~bash
sudo apt-get -s install --no-upgrade \
  libeigen3-dev libpcl-dev libgoogle-glog-dev python3-dev \
  ros-humble-pcl-ros ros-humble-pcl-conversions \
  ros-humble-visualization-msgs
~~~

确认事务后，安装实际缺项。上位机3重建两套算法使用现有构建脚本，`--packages-select` 后填写要重建的包名。只改一套时填写 `fast_lio` 或 `point_lio`。

~~~bash
cd ~/lio_ws
rosdep check --from-paths src --ignore-src --rosdistro humble
bash ~/lio_ws/scripts/build_ros.sh --packages-select fast_lio point_lio
~~~

先分别排错，再检查同工作空间联合构建。sequential 避免两个包各自并行编译造成内存峰值叠加；最后一条若是增量构建，不能记作“全新冷构建已通过”。确需冷构建验收时，另用明确的新构建/安装目录，不删除既有成果；后续 source 也必须对应新安装目录，并保留编译时 ROOT_DIR 指向的源码。

~~~bash
source ~/lio_ws/scripts/activate_ros.sh
ros2 pkg prefix fast_lio
ros2 pkg prefix point_lio
ros2 pkg executables fast_lio
ros2 pkg executables point_lio
~~~

2026-10-22 的记录只覆盖源码可行性核查。上位机3实际构建、取流与启停结果见 [实机部署与验证](#上位机3实机部署与启动)。

### 3.4 两份参数分别管理

后续在上位机首次创建配置时，从各自完整上游模板复制，不用几个键拼出缺省文件：

~~~bash
mkdir -p ~/lio_ws/config/fastlio ~/lio_ws/config/pointlio
cp -i ~/lio_ws/src/FAST_LIO_ROS2/config/mid360.yaml ~/lio_ws/config/fastlio/mid360.yaml
cp -i ~/lio_ws/src/Point-LIO/config/mid360.yaml ~/lio_ws/config/pointlio/mid360.yaml
~~~

已有配置先检查或备份；按提示不覆盖未核对内容。算法运行参数在启动时读入内部变量，修改 YAML 后重启，不把 ros2 param set 当作已确认热更新入口。

## 4. MID-360 数据入口与 FAST-LIO2 里程计

按 [实机日常启动](README.md) 启动一份 `CustomMsg` 驱动和 FAST-LIO2，数据类型和频率见 [启动与验证](env_setup.md#9-启动与验证)。保留点级 `offset_time` 和 IMU 原始时间戳，核查同一时域、单调性与单位。[官方驱动入口](https://github.com/Livox-SDK/livox_ros_driver2/blob/1.2.6/launch_ROS2/msg_MID360_launch.py)

FAST 完整参数中重点核查：

| 参数 | 本指南起点 |
| --- | --- |
| feature_extract_enable | false，FAST-LIO2 直接点到地图路线 |
| common.lid_topic / imu_topic | /livox/lidar、/livox/imu |
| preprocess.lidar_type / scan_line | 1、4 |
| common.time_sync_en / time_offset_lidar_to_imu | false、0.0，未标定不叠加软件补偿 |
| mapping.extrinsic_R/T | LiDAR→IMU 内部外参，不是车体外参 |
| mapping.extrinsic_est_en | 内部外参可靠时 false |
| publish.scan_publish_en | true |
| publish.scan_bodyframe_pub_en | 里程计显示可按需；原生重定位用 world 云 |
| publish.map_en / pcd_save.pcd_save_en | 里程计阶段 false；建图保存阶段 true |
| map_file_path | 建图时指定已存在目录内的绝对路径 |

上游内部平移初值为 [-0.011,-0.02329,0.04412] m、旋转单位阵，须核对设备。体素 0.5 m 等原始值只用于先排通链路，再据同一 bag 调参。[固定参数模板](https://github.com/Ericsii/FAST_LIO_ROS2/blob/2fffc570a25d0df172720bac034fbdb6a13d2162/config/mid360.yaml)

先静置完成初始化，再慢速运动。在另一个新终端检查原生里程计和 TF。

~~~bash
source ~/lio_ws/scripts/activate_ros.sh
ros2 topic echo /Odometry --once
timeout 10s ros2 topic hz /Odometry
ros2 run tf2_ros tf2_echo camera_init body
~~~

/Odometry 是 IMU 参考位姿；/cloud_registered 位于 camera_init，/cloud_registered_body 位于 IMU body。原生 TF 为 camera_init→body。其 twist 未赋有效速度，不能把默认零值当作静止；原生 frame 和姿态也不能直接等同于已标定车体或场地坐标。

## 5. FAST-LIO2 建图、存图和回放

### 5.1 建图与保存

上位机3日常直接使用单终端快捷入口 `ros2 launch "$HOME/lio_ws/launch/scan.launch.py" save_pcd:=true`（启动即累积，按一次 `Ctrl+C` 退出自动落盘至 `~/robot_data/maps/fastlio/`），详见 [使用说明第 1.2 节](README.md#12-扫图并录制保存-pcd-地图save_pcdtrue统一-1-个终端)。单独调试底层节点时，也可在完整配置基础上显式覆盖建图参数：

~~~bash
mkdir -p ~/robot_data/maps/fastlio/site_20261022
ros2 run fast_lio fastlio_mapping --ros-args \
  --params-file "$HOME/lio_ws/config/fastlio/mid360.yaml" \
  -p publish.map_en:=true -p pcd_save.pcd_save_en:=true \
  -p map_file_path:="$HOME/robot_data/maps/fastlio/site_20261022/map.pcd"
~~~

文件名按真实日期和场地修改。静置后缓慢覆盖稳定结构，测闭合误差、尺度和遮挡影响；回到起点不代表回环优化完成。

2026-11-30 补丁后，按一次 `Ctrl+C` 退出时会自动把累积在 `pcl_wait_pub` 的全局图写到 `map_file_path`；如需不退出中途保存快照，也可在另一个已加载环境的终端调用：

~~~bash
ros2 service call /map_save std_srvs/srv/Trigger '{}'
ls -lh ~/robot_data/maps/fastlio/site_20261022/map.pcd
stat ~/robot_data/maps/fastlio/site_20261022/map.pcd
~~~

该固定移植按 1 Hz 地图回调向 `pcl_wait_pub` 积累点云（`pcd_save.interval` 的旧分片代码被上游注释）。保存后须检查本轮修改时间、点数、覆盖、尺度和重影；长时积累会增加内存。[上游源码](https://github.com/Ericsii/FAST_LIO_ROS2/blob/2fffc570a25d0df172720bac034fbdb6a13d2162/src/laserMapping.cpp) · [退出保存补丁](fastlio_exit_save.patch)

两算法的地图分别留存 PCD、实际完整参数、CLI 覆盖、源码 commit/diff、原始 bag、安装外参和生成坐标。PCD 不自带完整 frame 语义；相同 camera_init 名称不表示不同运行的原点相同。

### 5.2 原始录包与回放

录制命令和格式核对见 [录包与回放](env_setup.md#10-录包与回放)。

回放时停止真实驱动和旧前端。先启动 FAST：

~~~bash
source ~/lio_ws/scripts/activate_ros.sh
ros2 run fast_lio fastlio_mapping --ros-args \
  --params-file "$HOME/lio_ws/config/fastlio/mid360.yaml" \
  -p use_sim_time:=true -p pcd_save.pcd_save_en:=false -p publish.map_en:=false
~~~

另开一个终端回放，将示例中的 `实际bag目录` 替换为已有录包目录。

~~~bash
source ~/lio_ws/scripts/activate_ros.sh
ros2 bag play "$HOME/robot_data/bags/mid360/实际bag目录" --clock 100 --delay 3
~~~

RViz 使用 sim time，固定系 camera_init。每次独立比较重启前端，不向未重置的滤波器循环倒退时间。半速回放仅用于调试，不算实时性通过。

## 6. 公共重定位模块：先验证原生链，再接统一接口

### 6.1 能力与版本边界

两前端自身不提供完整旧 PCD 重定位入口。候选使用 CPU PCL/OpenMP 的 rsasaki0109/lidar_localization_ros2，固定 fe2b7d9a53131058a26cfdb79febde8984fccb68；依赖 ndt_omp_ros2 的 humble 分支，固定 63bf15b965b71d3a53db1757abe8e31b6114372a。

维护者主目标为 Jazzy、声明支持 Humble，但物理硬件和长时运行证据有限。这里是待编译、回放和实测的候选；基础 launch 不启动任意位置全局搜索。先验收“旧图＋粗初值”的静止重定位，再验运动跟踪。

后续需要时将两依赖也放入同一 lio_ws：

~~~bash
cd ~/lio_ws/src
git clone https://github.com/rsasaki0109/lidar_localization_ros2.git
git -C lidar_localization_ros2 checkout --detach \
  fe2b7d9a53131058a26cfdb79febde8984fccb68
git clone --branch humble https://github.com/rsasaki0109/ndt_omp_ros2.git
git -C ndt_omp_ros2 checkout --detach \
  63bf15b965b71d3a53db1757abe8e31b6114372a
cd ~/lio_ws
rosdep install --simulate --from-paths src --ignore-src --rosdistro humble
~~~

审阅事务后补确切缺项，不运行整机 bootstrap，再构建：

~~~bash
bash ~/lio_ws/scripts/build_ros.sh --packages-up-to lidar_localization_ros2
~~~

构建完成后在新终端加载 `~/lio_ws/scripts/activate_ros.sh`。

依据：[定位器构建声明](https://github.com/rsasaki0109/lidar_localization_ros2/blob/fe2b7d9a53131058a26cfdb79febde8984fccb68/CMakeLists.txt)。

### 6.2 原生阶段的参数和运行

尚无统一适配器时，用原生 TF 验证定位模块。后续在上位机准备 ~/lio_ws/config/localization.yaml，参数示例如下；本轮没有创建这个文件：

~~~yaml
/**:
  ros__parameters:
    global_frame_id: map
    odom_frame_id: camera_init
    base_frame_id: body
    enable_map_odom_tf: true
    use_odom_tf_prediction: true
    level_map_to_odom: false
    constrain_odom_tf_prediction_to_planar: false
    constrain_odom_tf_prediction_height_only: false
    use_pcd_map: true
    map_path: /home/rc/robot_data/maps/fastlio/site_20261022/map.pcd
    set_initial_pose: false
    registration_method: NDT_OMP
    ndt_resolution: 1.0
    ndt_step_size: 0.1
    ndt_num_threads: 4
    ndt_max_iterations: 35
    transform_epsilon: 0.01
    voxel_leaf_size: 0.2
    scan_min_range: 1.0
    scan_max_range: 100.0
    scan_period: 0.1
    score_threshold: 2.0
    reject_above_score_threshold: true
    use_odom: false
    use_twist_prediction: false
    use_imu: false
    use_imu_preintegration: false
    use_continuous_time_deskew: false
    publish_bridge_pose_when_lost: false
    enable_reinitialization_request_output: true
~~~

先启动一个前端，关闭 PCD 累积，保留世界云和原生 TF。再运行：

~~~bash
ros2 launch lidar_localization_ros2 lidar_localization.launch.py \
  localization_param_dir:="$HOME/lio_ws/config/localization.yaml" \
  cloud_topic:=/cloud_registered publish_lidar_tf:=false publish_imu_tf:=false
~~~

FAST 原生阶段 base_frame=body；Point 原生阶段改为 aft_mapped，具体命令见另一指南。上述三个调平/平面约束在固定版本默认也为 false，原生参考系可能俯倾时保持三维关系，不擅自归零。定位器会按输入真实 frame 和点云时刻转帧，不能只把世界云 header 改成 body。[输入处理](https://github.com/rsasaki0109/lidar_localization_ros2/blob/fe2b7d9a53131058a26cfdb79febde8984fccb68/src/component_scan_preparation.cpp#L228)

原生阶段 /initialpose 表达所选 IMU 参考点在旧 PCD 中的位姿，frame=map。俯倾安装或地图调平后不能把 roll/pitch/z 省略。可用 RViz 给合适的平面初值，或在同一 YAML 的 ros__parameters 内设 set_initial_pose=true 并填写 initial_pose_x/y/z、initial_pose_qx/qy/qz/qw；四元数必须有效且归一化。

/pcl_pose 在给初值时也可能立即发布，不能据此认定已收敛。检查 /alignment_status、/pcl_pose、map→camera_init 和外部实测位置；/reinitialization_requested=true 只是重新初始化请求，不是恢复成功。其持久消息可用 --qos-durability transient_local 读取。

定位失效先停车，重新给当前正确粗初值；LIO 重启或切换后重新启动定位器，不能沿用旧全局变换。回放定位时前端、定位器和 RViz 都使用 sim time。

## 7. 统一车体坐标与有效性的待实现约定

### 7.1 坐标不能只改名

计划隔离所选算法的原生 /tf、里程计、点云和轨迹，隔离仅作用于算法节点。适配器和定位器继续使用公共 /tf，不修改上游核心或 Point 的原生 TF 名称。

定义 T_A_B 为 B→A。统一车体输出需要：

~~~text
T_native_base = T_native_IMU × T_IMU_base
T_odom_native = T_odom_base(起始指定姿态) × inverse(T_native_base(首帧))
T_odom_base(t) = T_odom_native × T_native_base(t)
~~~

T_IMU_base 必须实测；起始姿态必须确认。FAST 的初始化设置重力向量，不应据此假定俯倾安装下 native world 已 z-up。[初始化实现](https://github.com/Ericsii/FAST_LIO_ROS2/blob/2fffc570a25d0df172720bac034fbdb6a13d2162/src/IMU_Processing.hpp)

计划中的公共树：

~~~text
map → odom                     仅旧地图定位模式，由定位器发布
       ├─ camera_init          适配器固定发布 T_odom_native，不默认 identity
       └─ base_link            适配器动态发布车体位姿
~~~

世界云保留真实 camera_init 坐标，经这条 TF 链转到车体；不伪改 frame_id。不得再额外发布另一条 camera_init→base_link，造成多父或竞争。T_odom_native 在一次运行内固定，算法切换、重启或原点重置后重新建立。

统一阶段定位器应改为 odom_frame=odom、base_frame=base_link，/initialpose 也随之改成**底盘**在旧地图中的位姿。这与前一节原生验证阶段不同，不能混用。

旧 PCD 的点坐标不会因 TF 改名而调平。应保留生成坐标及其到场地的标定，或实际转换 PCD 并记录变换；不能把不同算法、不同首帧生成的地图直接拼接或无记录互换。

### 7.2 对外接口与有效性

建议统一输出车体 PoseStamped、状态及对应 TF；是否需要标准 Odometry 应另定义速度和协方差。两原生 twist 的默认零、Point 默认零 covariance 不能当作有效测量。不必为凑齐消息字段伪造精度。

有效性至少分两层：

- 局部运行有效：数据新鲜、有限、四元数有效、时间单调，安装与起始姿态已确认，没有超出候选门槛的位姿跳变。
- 全局定位有效：还需本次初始化周期内连续接受地图匹配、同时间戳位姿与诊断配对、新鲜度满足要求，未触发恢复请求或全局校正跳变。

固定定位器诊断项名为 lidar_localization_ros2/alignment。接受检查应识别 level=0、message=ok、has_converged、有限 fitness_score 与 effective_score_threshold、map_received、initialpose_received，以及恢复请求状态。不存在可直接照搬的原生 valid 键。/pcl_pose 单独新鲜不是充分条件。[诊断定义](https://github.com/rsasaki0109/lidar_localization_ros2/blob/fe2b7d9a53131058a26cfdb79febde8984fccb68/include/lidar_localization/alignment_diagnostics_policy.hpp)

同时检查源时间和接收 watchdog；匹配拒绝、超时、新初值、重启、切换要清空旧有效状态。适配器崩溃时无法发送最后一个 false，下游也必须超时保护。运行检查通过不等于绝对定位精度已证明。

## 8. 实机验证顺序与迁移边界

1. 只读核对实际环境、占用、源码和参数，保存旧工作空间与改动；不搬旧 build/install，不删除旧地图。
2. 在同一 lio_ws 先分别编译，再联合构建，记录命令、依赖版本、输出与日期。
3. 对同一原始 bag 分别跑两前端，验证初始化、时间、输出和停止；不同时运行竞争资源。
4. 分别验收里程计、地图读写、尺度与闭合误差，再测试给初值重定位和错误初值拒绝。
5. 实现薄统一入口和接口适配后，验证二选一、唯一驱动、TF 无冲突、车体外参、有效性与停车切换。
6. 再接真实 YOLO、通信和整车负载，测消息年龄、内存、CPU、温度、断流及恢复；比赛前锁定一套默认方案。

当前可确认的是源码结构与接口设计可行；仍待确认的是共同环境编译、传感器时间、地图质量、车体标定、重定位成功率及整车稳定性。没有现场旧地图时只能另做已知起点初始化与漂移校正方案，不能认为换成 MID-360 或共用工程就自动免预建图。

本轮仅维护这份 FAST-LIO2 指南和 [Point-LIO 指南](point_lio_guide.md)，保留驱动历史记录；未创建或保留运行脚本与配置工程。

---

## 9. 2026-12-12 冻结先验图模式（Prior-Map FAST-LIO2）合入说明

为解决无外墙或朝向空旷区域时的长期漂移问题，2026-12-12 经用户授权在上位机3 正式 `/home/rc/lio_ws/src/FAST_LIO_ROS2/src/laserMapping.cpp` 中合入静态先验地图冻结模式，并使用 `bash ~/lio_ws/scripts/build_ros.sh --packages-select fast_lio` 隔离编译通过（`40.7 s`，合入后文件 SHA-256 前 16 位 `209eb5bb08304e6d`）。原版源码与完整 diff 补丁备份于上位机3 `/home/rc/robot_data/deployment/prior-fastlio-merge-20261212/{laserMapping.cpp.orig,prior_fastlio.patch}`。

### 9.1 源码改造清单（`lio_ws/src/FAST_LIO_ROS2/src/laserMapping.cpp`）

1. **全局变量与 ROS 2 参数声明/读取**（`L124–L129`、`L849–L854`、`L891–L896`）：新增 6 个 `prior.*` 参数，默认关闭且门限维持 `5.0`，保证不开启时与原版行为逐字节一致。
2. **IESKF 平面近邻最大平方距离参数化**（`L723`）：将 `h_share_model()` 中硬编码的 `pointSearchSqDis[NUM_MATCH_POINTS - 1] > 5` 替换为 `> prior_max_match_sq_dist`，冻结先验模式下收紧至 `0.64`（`0.8 m` 半径），抑制动态抱石、人墙或空旷区远点跨区误匹配。
3. **禁用局部滑窗裁图**（`L1017`）：改为 `if (!freeze_prior_map) lasermap_fov_segment();`，保留完整先验场图。
4. **首帧静态先验 `ikd-Tree` 初始化**（`L1027–L1068`）：当 `freeze_prior_map && !prior_map_path.empty()` 时，首帧通过 `pcl::io::loadPCDFile` 载入 `PointXYZI` 先验点云，依据 `prior.init_pos/quat` 构造 `T_map_camera_init` 并做逆变换 `p_c = R_cm * (p_m - t_mc)` 映射至 `camera_init`，再按 `prior.voxel_size` 体素滤波一次性构建静态 `ikdtree`。
5. **禁用增量写图实现冻结**（`L1135`）：改为 `if (!freeze_prior_map) map_incremental();`，每帧仅执行 IMU 前向传播 + IESKF 点面紧耦合更新而不向地图追加新点。

### 9.2 新增 ROS 2 参数与默认兼容性

| 参数名 | 默认值 | 说明 |
| --- | --- | --- |
| `prior.freeze_map` | `false` | 冻结先验地图总开关；默认 `false` 时 **100% 退化为原版 FAST-LIO2**，不影响实机日常扫图与历史启动入口 |
| `prior.map_path` | `""` | 赛前先验 `.pcd` 绝对路径（`PointXYZI`） |
| `prior.voxel_size` | `0.06` | 构建静态 `ikd-Tree` 前的体素降采样分辨率（m；仿真验证推荐 `0.05`） |
| `prior.max_match_sq_dist` | `5.0` | IESKF 平面近邻最大平方距离门限（`m²`；默认 `5.0` 与原版完全一致；冻结先验模式下推荐收紧至 `0.64` 即 `0.8 m` 半径，防止空旷区或动态地石跨区误匹配） |
| `prior.init_pos` | `[0.0, 0.0, 0.0]` | 初始时刻雷达光心在 `map` 下的位置 `t_map_camera_init`（`[x, y, z]`，单位 m） |
| `prior.init_quat` | `[0.0, 0.0, 0.0, 1.0]` | 初始时刻雷达光心在 `map` 下的姿态四元数 `q_map_camera_init`（`[qx, qy, qz, qw]`） |

### 9.3 联动接入与实机迁移边界

- **仿真侧联动接入**：`r2_sim_ws/launch/field.launch.py` 在 `prior_fastlio:=true`（默认）时自动按出生位姿与雷达外参计算 `T_map_camera_init` 注入上述参数，并与旧双层 `prior_pcd_reloc`（`--legacy-reloc`）保持互斥并存；`lio_odom_bridge.py` 直接将 `/Odometry` 经固定 `T_map_camera_init` 输出为 `map → odom → base_link` 及 `/r2_nav/odom`，不再叠加外挂点云重定位节点。
- **验收数据（2026-12-12 上位机3 域 `87`）**：居中 `44 cm / 10°` + `prior_fastlio` 完成 37 步 3D 物理双公共区落石闭环（`dual_shared_place.yaml`），交接区 `-90°` 朝空旷抓石真值误差 `0.55–0.57 cm`，南/北双块均 `0.0°` 落入 `500 mm` 绿框得分（余量 `+2.12 / +4.19 cm`）。
- **实机启用前提（待验证）**：真车人工摆车存在约 `5–10 cm / 3–5°` 初值偏置，正式实机启用前必须补齐开机静置粗对齐（或首帧初值配准注入 `prior.init_pos/quat`），并确保赛前扫图 `.pcd` 已剔除动态人墙/石块且精确调平至场地 `map`。

---

## 10. 2026-12-12 预处理动态包络盒与看图模式 `/Laser_map` 清理合入说明

为遵循“随车移动的车架、升降夹爪与抱持地石在 `FAST-LIO2` 入口即滤除，车外交接区待抓地石与公共区已建石塔完整保留”的原则，并消除看图模式下 `/Laser_map` 累积拖尾叠加在冻结先验图上的干扰，2026-12-12 已通过可复现补丁 [`../../r2_sim_ws/tools/patch_fastlio_envelope.py`](../../r2_sim_ws/tools/patch_fastlio_envelope.py) 将动态包络盒过滤正式合入 `lio_ws/src/FAST_LIO_ROS2`（原文件备份于上位机3 `/home/rc/robot_data/deployment/fastlio-envelope-crop-20261212/`，`bash ~/lio_ws/scripts/build_ros.sh --packages-select fast_lio` 隔离编译 `39.7 s` 通过）。

### 10.1 源码改造清单

1. **预处理入口盒裁切（`src/preprocess.h`、`src/preprocess.cpp`）**：
   - 在 `Preprocess` 类新增 `envelope_enable`、`envelope_carrying_block`、刚性外参 `(R_base_lidar, t_base_lidar)` 与两套轴对齐包络盒 `body_box` / `block_box`，提供 `set_envelope_extrinsic(...)`、`set_envelope_box(...)` 与 `is_in_envelope(x, y, z)`；
   - 在 `avia_handler`（Livox `CustomMsg` 特征提取与直出双分支）与 `mid360_handler` 中原地执行 `p_base = R_base_lidar * p_lidar + t_base_lidar` 判断，保留全部通过筛选点的原始逐点 `offset_time`（`curvature`），零拷贝、不破坏运动去畸变。
2. **ROS 2 参数、运行期热更新与看图模式清理（`src/laserMapping.cpp`）**：
   - 新增 6 个 `envelope.*` 参数（默认 `envelope.enable=false`，不影响原扫图流程）；
   - 注册 `add_on_set_parameters_callback`，在 `mtx_buffer` 锁保护下支持运行期原子热更新 `envelope.enable`、`envelope.carrying_block`、`envelope.body_box`、`envelope.block_box` 并拒绝非法数组或 `min >= max` 边界；
   - 在 `map_publish_callback()` 中对 `freeze_prior_map == true` 提前返回，停发 `/Laser_map` 累加点云（普通扫图模式不受影响）。

### 10.2 参数表与仿真验收结果

| 参数名 | 默认值 | 说明 |
| --- | --- | --- |
| `envelope.enable` | `false` | 预处理包络盒总开关（`false` 时零开销关闭） |
| `envelope.lidar_pos` | `[0.0, 0.0, 0.0]` | 雷达光心在 `base_link` 下的平移 `[x, y, z]`（m） |
| `envelope.lidar_rpy_deg` | `[0.0, 0.0, 0.0]` | 雷达相对 `base_link` 的 Z-Y-X 欧拉角 `[roll, pitch, yaw]`（度） |
| `envelope.body_box` | `[-0.41, 0.365, -0.44, 0.32, 0.02, 0.73]` | 常驻车体包络盒 `[x_min, x_max, y_min, y_max, z_min, z_max]`（m） |
| `envelope.carrying_block` | `false` | 动态抱石包络盒开关（抓起置 `true`，释放落稳置 `false`） |
| `envelope.block_box` | `[-0.21, 0.21, -0.69, -0.27, 0.03, 0.45]` | 动态抱石包络盒（升降过渡期可按起止 Z 并集热调） |

- **上位机3 域 `87` 实测验收（2026-12-12）**：`field.launch.py` 新增 `envelope_crop:=auto|true|false`（真车模型自动开启），`sim_manipulator.py` 在抓起/升降/落放/释放四节点同步热更新 `/laser_mapping` 与 `/cloud_filter`。实跑 37 步 `dual_shared_place.yaml` 全通关（`139.56 s`，抓石误差 `0.62 / 0.36 cm`，南/北绿框得分余量 `+1.06 / +4.35 cm`）；定点双工况点云审计确认：抱石巡航（原始 `163.1` 点/帧）与高举二层（原始 `1166.2` 点/帧）在 `/cloud_registered_body` 中均严格滤至 **`0.0` 点/帧**，抓前与释放后车外地石保留 **`16.8 / 17.2` 点/帧**，看图模式 `/Laser_map = 0`（扫图模式正常发 `13` 帧）。实车装机后按 [`r2_ws/README.md`](../../r2_ws/README.md#场景-5实车--仿真-10-秒点云活动包络盒标定tool) 实测替换 `body_box`/`block_box`。
