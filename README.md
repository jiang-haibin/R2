# R2 — ABU Robocon 2027 (RC26) R2 自动机器人上位机工程

本仓库承载 ABU Robocon 2027 赛季（队内称 RC26）**R2 全自动机器人**的上位机自主系统代码、仿真平台、交互工具与核心方案文档。

- **目标平台**：Ubuntu 22.04 LTS + ROS 2 Humble（AMD Ryzen 7 8845HS / Radeon 780M）
- **上下位机分工**：上位机负责感知、定位、导航规划与顶层任务决策；下位机单片机保留电机闭环、机构执行、物理急停与失联停车保护。

---

## 1. 仓库结构

采用**“底层驱动与推理底座 + 定位空间 `lio_ws` + 业务空间 `r2_ws` + 仿真空间 `r2_sim_ws` + 现场资产骨架 `robot_data`”**的多工作空间分层结构：

```text
R2/
├── scripts/
│   └── ros_env.sh                    # 公共 ROS 2 环境加载器（实机域 81 / 仿真域 87 隔离与幂等叠加）
│
├── r2_ws/                            # [核心业务] R2 上位机 ROS 2 业务包（实机域 81）
│   ├── scripts/                      # activate_ros.sh / build_ros.sh（env -i 纯净隔离构建）
│   ├── tool/                         # 实车/仿真 10 秒点云活动包络盒标定脚本（measure_envelope.py / run_measure_envelope.sh）
│   ├── src/
│   │   ├── r2_msgs/                  # 纯 rosidl 接口定义（McuState / McuAction / SetMode）
│   │   ├── r2_mcu/                   # 唯一底层控制出口：模式互斥、单调时钟看门狗与 Action 服务端
│   │   ├── r2_start/                 # 启动编排、静态 TF 校验（comm.launch.py）与轻量 Web 监控（web/index.html）
│   │   └── r2_nav/                   # 全向裁剪版 Nav2、极简行为树与点云切片自裁节点（cloud_filter）
│   └── tests/                        # ROS 2 隔离通信域集成与边界验收脚本
│
├── r2_sim_ws/                        # [仿真平台] 国赛 V3 场地、真车 3D 模型、定位与任务仿真（域 87）
│   ├── worlds/nvwa_v3.sdf            # 女娲补天竞技赛 V3 场地几何模型
│   ├── models/                       # 仿真车型（见 models/README.md）
│   │   ├── mid360.sdf                # 简化平面底盘 + 虚拟 MID-360 与 200 Hz IMU
│   │   ├── earth_block.sdf           # 350 mm 物理刚体地石模型（1.2 kg，按需动态生成与抓放）
│   │   └── r2_real/                  # 机械组 SW 装配体轻量化分色模型（r2_real.sdf / r2_real_3d.sdf + 11 组 STL，默认居中 44 cm / 10° 雷达 + 3 关节可动夹爪）
│   ├── maps/                         # 分层 2D 占据图与三维先验点云
│   │   ├── ground.{yaml,pgm}         # 地面进场 + 坡道连通图
│   │   ├── L1.{yaml,pgm}             # L1 台面封口正式巡航图
│   │   ├── L1_open.{yaml,pgm}        # L1 开放传递口窄口测试图
│   │   ├── L2.{yaml,pgm}             # L2 (3×3 m) 台面巡航图
│   │   ├── field.pcd                 # 场地标准三维先验点云（供冻结先验图 Prior-Map FAST-LIO2 与重定位使用）
│   │   └── waypoints.yaml            # 标称作业点与测试航点表
│   ├── config/
│   │   ├── missions/                 # 统一仿真任务 YAML（默认居中 44 cm/10° + 冻结先验图 prior_fastlio）
│   │   │   ├── demo.yaml             # 默认全流程：启动区 -> 侧爬西坡 -> L1 全域 9 点环巡
│   │   │   ├── quick.yaml            # L1 台上快速 4 点验证（约 40 s）
│   │   │   ├── build.yaml            # 上坡 -> 交接区外抓石对位 -> L1 公共建造区搭建对位
│   │   │   ├── build_tower.yaml      # 3D 物理双轮取石并在南公共区叠 2 层红石塔
│   │   │   ├── dual_shared_place.yaml# 3D 物理全流程：南/北双公共区红方无越线精准落石得分（37 步）
│   │   │   └── stress.yaml           # 上坡入 L1 连续 2 圈重定位压测
│   │   ├── field_bridge.yaml         # Gazebo <-> ROS 2 话题桥接
│   │   ├── mid360_fastlio.yaml       # 仿真 FAST-LIO2 参数
│   │   └── *.rviz                    # 3D 点云导航与 PCD 回看视图配置
│   ├── launch/field.launch.py        # 场地、车型（lidar_mount:=center|front）、MCU、理想定位 / prior_fastlio / 旧重定位统一入口
│   ├── scripts/                      # activate_ros.sh / build_ros.sh / run_mission.sh / edit_mission.sh / 桌面启动器
│   ├── tools/                        # 地图与点云生成、先验桥接、重定位、四舵轮、3D 抓放与绿框审计（sim_manipulator.py）、任务引擎与 mission_editor.html
│   └── examples/                     # 独立传感器仿真教学场景
│
├── lio_ws/                           # [三维定位] 实机 MID-360 里程计前端（FAST_LIO_ROS2 / Point-LIO）
│   ├── launch/scan.launch.py         # 实机驱动 + LIO + RViz 单终端入口（支持退出自动存 .pcd）
│   └── config/                       # 面向实机 MID-360 的 FAST-LIO2 / Point-LIO 参数
│
├── yolo_ws/                          # [GPU 感知] Radeon 780M NCNN + Vulkan FP16 推理底座
│   ├── src/yolo_ws/                  # ROS 2 检测节点（系统 Python 与独立 GPU venv 子进程隔离）
│   ├── scripts/                      # 模型导出、环境校验与实时相机测试脚本
│   └── examples/                     # 检测订阅示例与首块放置区 CV 原型（placement_cv.py）
│
├── livox_ws/                         # [雷达驱动] Livox MID-360 ROS 2 驱动、退出修复补丁与操作文档
├── depth_ws/                         # [深度相机] Orbbec DaBai SDK 接入与取流验证脚本
├── imu_ws/                           # [备选传感] 外接串口 IMU ROS 2 驱动与通信库
├── manifold_ws/                      # [备选传感] Manifold Odin1 驱动与里程计配置
├── robot_data/                       # [资产骨架] 标定、权重、实测地图、rosbag 与日志目录模板（大文件不入 Git）
└── docs/                             # [核心文档] 架构、任务框架、串口协议评审稿与交互式 HTML 工具集
    ├── architecture.md               # 上位机目录分层、坐标与接口约定
    ├── r2_task.md                    # 固定进场状态机与台上行为树框架
    ├── serial_protocol.md            # R2 双向串口电控评审稿（15B 速度 / 19B 状态）
    └── interactive/                  # 6 个独立前端交互可视化小工具（见 interactive/README.md）
```

---

## 2. 功能模块说明与开发计划

### 2.1 底层通信、控制仲裁与运行监控（`r2_msgs` / `r2_mcu` / `r2_start`）
- **做什么**：作为上位机与下位机之间的唯一控制出口，统一管理底盘速度来源、机构动作生命周期、静态外参发布和整车运行状态可视化。
- **已实现**：
  - 定义 `McuState`、`McuAction`、`SetMode` ROS 2 接口；
  - `r2_mcu` 内部显式模式互斥（`STOP` / `NAV` / `ALIGN` / `MANUAL`），采用独立单调时钟看门狗（不受仿真 `/clock` 影响），机构动作受理期间及结束后强制锁 `STOP`；
  - 跑通 `mock` 与 Gazebo `sim` 通道闭环；`r2_start` 实现静态 TF 严格校验与轻量 Web 监控页原型（`web/index.html`）；
  - 完成 15 字节速度命令 + 19 字节底盘状态的双向串口电控评审稿与逐字节拆包实验室。
- **计划实现**：
  - 与电控最终确认串口帧格式、字段定义及机构指令；
  - 在 `r2_mcu` 中接入真实串口收发、CRC 校验、半包/粘包解析与断线重连，完成下位机台架联调与失联停车实测；
  - 补齐实车比赛一键启动、日志留档与监控面板上位机集成。

### 2.2 三维激光定位与场地重定位（`livox_ws` / `lio_ws` / `r2_sim_ws`）
- **做什么**：基于 Livox MID-360（Odin1 保留备选）提供高频连续底盘里程计（`odom → base_link`），并通过赛前点云地图匹配实时校正场地全局位姿（`map → odom`）。
- **已实现**：
  - 实机 MID-360 驱动取流与退出 `SIGBUS` 修复，支持单终端一键启动 FAST-LIO2 / Point-LIO 并在退出时自动落盘 `.pcd`；
  - 在 `lio_ws/src/FAST_LIO_ROS2` 合入**冻结先验图 `Prior-Map FAST-LIO2`** 模式（`prior.freeze_map` 默认 `false` 不影响原扫图；开启后一次载入先验 PCD 构建并冻结 `ikd-Tree`，`prior.max_match_sq_dist=0.64`，零外挂后端延迟）及**预处理动态包络盒过滤**（`envelope.*`，支持运行期热更新 `carrying_block` / `block_box` 滤除随车车架与抱石点云，看图模式同步停发 `/Laser_map` 累加拖尾）；
  - 仿真默认切至**正装居中 `44 cm / 10°` 雷达 + `prior_fastlio` 单系统闭环 + 预处理包络盒**（同步保留 `--front-lidar` 与 `--legacy-reloc` 旧双层 `pcd_localizer` 一键并存对照），在 37 步双公共区落石中将朝南 `-90°` 抓石误差压至 `0.36–0.62 cm`、抱石与高举二层自体回波在 `FAST-LIO2` 输出中严格滤至 `0.0` 点/帧。
- **计划实现**：
  - 沉淀实机 `lio_bringup` 薄适配包，补齐开机静置粗对齐（消化人工摆车 `5–10 cm / 3–5°` 初始偏置）与可信速度里程计输出；
  - 建立赛前实地扫图 `.pcd` 去动态人墙/调平与场地 `map` 标定对齐流程；
  - 完善定位有效性判断、失定位降级停车与重初始化；
  - 与机械组核对实车中心折臂净空并实测复核最终雷达安装外参。

### 2.3 分层导航与跨台运动控制（`r2_nav`）
- **做什么**：负责地面进场、斜坡上 L1、台面（L1/L2）全向自主避障巡航，以及末端作业前与台沿的厘米级精对位。
- **已实现**：
  - 构建全向重度裁剪版 Nav2（单启 `map_server` 砍掉 AMCL、删除 `BackUp`/`Spin` 的极简行为树、矩形足迹、全向 DWB、`/cmd_vel_nav_raw → velocity_smoother → /cmd_vel_nav` 防绕过平滑器、按 `ground`/`L1`/`L2` 自动分档限速）；
  - 集成 `STVL` 时间衰减层与 `cloud_filter` 点云切片及按真车实测外廓校准的右侧 `-Y` 抱石包络盒节点（支持运行期热更新 `body_box`/`block_box`）；
  - 仿真侧跑通“红方启动区 → 地面绕行 → 四舵轮锁 `yaw=0°` 侧爬西坡 → 过传递区入 L1 → 自动切封口 `L1.yaml` 降速 → L1 全域巡航”。
- **计划实现**：
  - 验证动态障碍绕障、STVL 消鬼影与贴边转向的整车足迹余量（空爪与抱石态）；
  - 实现末端 `35–50 cm` 精对位节点 `align_node`（`FineAlign` Action + `ALIGN` 模式）；
  - 联调 L1 ↔ L2 `300 mm` 跨台阶交接（台沿对正后经 `McuAction` 锁 `STOP` 下发 `base_link` 定位由下位机闭环顶升），并保留 L2 固定安全航点 + 遇障停车兜底方案。

### 2.4 目标识别与末端视觉精对位（`yolo_ws` / 规划 `r2_yolo`）
- **做什么**：识别交接区天地石、判断抱持后天石朝上颜色及方向、定位首块绿框放置区与石塔承接面，输出车体坐标系下的抓取/落放偏差。
- **已实现**：
  - 在上位机 AMD Radeon 780M 核显上跑通 **NCNN + Vulkan GPU FP16** 推理链路与系统 ROS / GPU venv 子进程隔离架构；
  - 完成首块 `500×500 mm` 绿框放置区传统 CV 离线原型（`yolo_ws/examples/placement_cv.py`）。
- **计划实现**：
  - 采集实拍样本并训练 RC 比赛专用 **YOLO11** 模型权重；
  - 新建 `r2_yolo` 业务包，落地交接区天地石识别、抱持校色、承接面中心与高度解算；
  - 结合框内几何 CV 与正面近距测距，打通抓石与落放末段对位闭环。

### 2.5 顶层任务决策与整车联调（规划 `r2_task`）
- **做什么**：统筹整场比赛流程，调度导航、精对位与机构动作，统一处理安全检查、异常取消、空抓重试与失联保护。
- **已实现**：
  - 确定“固定进场状态机 + 台上行为树”架构框架与模块交接安全约定（见 [docs/r2_task.md](docs/r2_task.md)）。
- **计划实现**：
  - 实现 `r2_task` 顶层节点，先跑通单次“取石 → 接近 → 精对位 → 放石”闭环与故障恢复；
  - 联调确定台上建塔、翻顶与拿石优先级，完成三分钟完整赛程的整车并行负载验收。

### 2.6 3D 独立仿真验证平台（`r2_sim_ws`）
- **做什么**：在实车组装定型前，提供独立通信域（`ROS_DOMAIN_ID=87`）的可重复三维物理、传感器、定位、导航与任务测试环境。
- **已实现**：
  - 搭建国赛 V3 实心斜坡场地、导入机械组 SolidWorks 装配体为轻量化分色 3D 四舵轮模型 `r2_real_3d`（默认居中 `44 cm / 10°` 雷达 + 右侧 3 关节可动夹爪 + 独立 350 mm 物理刚体地石 `earth_block.sdf`，并存 `lidar_mount:=front` 前装）；
  - 提供从场地 SDF 自动导出 `ground`/`L1`/`L1_open`/`L2` 占据图与先验点云 `field.pcd` 的工具链；
  - 上线 3D 物理抓放与 `500 mm` 绿框真实旋转四顶角得分审计节点 `sim_manipulator.py`（抓起/升降/落放/释放全流程同步热更新 `/laser_mapping` 与 `/cloud_filter` 包络盒）、统一 YAML 任务引擎（`mission_runner.py` + `demo`/`quick`/`build`/`build_tower`/`dual_shared_place`/`stress` 预设，实测双公共区落石南 `+1.06 cm` / 北 `+4.35 cm` 均 `0.0°` 绿框内得分）及带系统原生选框的网页任务工作台（`mission_editor.html` + `mission_editor_server.py`）。
- **计划实现**：
  - 补充动态障碍物与任务层机构超时/空抓故障注入用例；
  - 待机械与电控定型后，替换为实车整备质量、惯量、非对称足迹与真实舵轮转舵延迟模型。

---

## 3. 核心工程规范

1. **`~/.bashrc` 零污染与域隔离**：禁止在 `~/.bashrc` 中自动 `source` ROS 或工作空间，所有空间统一经 [`scripts/ros_env.sh`](scripts/ros_env.sh) 加载；实机默认域 `81`，仿真独占域 `87`，跨模式混叠自动拦截。
2. **纯净隔离构建**：所有工作空间统一使用各自 `scripts/build_ros.sh`（内部 `env -i`）构建，隔离宿主机虚拟环境与旧安装区污染。
3. **单向依赖**：严格按 `Humble → 驱动/推理底座 → lio_ws → r2_ws` 单向依赖，定位层不反向依赖业务接口。

---

## 4. 文档与交互工具入口

- **核心文档**：[软件架构与接口约定](docs/architecture.md) · [任务状态机与行为树](docs/r2_task.md) · [双向串口电控评审稿](docs/serial_protocol.md)
- **交互式 HTML 小工具**：[全部交互页总览](docs/interactive/README.md)（进度看板、串口实验室、MID-360 视野、导航沙盘、模块依赖图、视觉导图、仿真任务编辑器与运行监控）
- **工作空间手册**：[`r2_ws`](r2_ws/README.md) · [`r2_nav`](r2_ws/src/r2_nav/README.md) · [`r2_start`](r2_ws/src/r2_start/README.md) · [`r2_sim_ws`](r2_sim_ws/README.md) · [`仿真车型说明`](r2_sim_ws/models/README.md) · [`lio_ws`](lio_ws/README.md) · [`livox_ws`](livox_ws/README.md) · [`yolo_ws`](yolo_ws/README.md) · [`depth_ws`](depth_ws/README.md) · [`imu_ws`](imu_ws/README.md) · [`manifold_ws`](manifold_ws/README.md) · [`robot_data`](robot_data/README.md)

---

## 5. 本地电脑仿真环境配置指南

面向想在自己电脑上体验 3D 场地、四舵轮爬坡、冻结先验图 `Prior-Map FAST-LIO2`（含预处理包络盒与并存旧重定位对照）与 Nav2 仿真的队员。

### 前置要求
- **系统与 ROS 版本**：原生/双系统 **Ubuntu 22.04 LTS (`x86_64`)** + **ROS 2 Humble**（`ros-humble-desktop`）；不建议在无 GPU 硬件加速的虚拟机中开 Gazebo 图形窗口（若无桌面环境可追加 `--headless` 无界面验收）。
- **保持终端干净**：**不要**在 `~/.bashrc` 里自动 `source /opt/ros/humble/setup.bash` 或工作空间；构建与运行前确保退出 Conda/Python venv（`conda deactivate`）。

### 第一步：安装 Gazebo Fortress、Nav2 与编译依赖

确认已配置好 ROS 2 Humble 官方/镜像软件源后，安装仿真、导航与点云构建所需系统包：

```bash
sudo apt update
sudo apt install --no-install-recommends \
  git build-essential cmake pkg-config python3-colcon-common-extensions \
  libapr1-dev libeigen3-dev libpcl-dev libgoogle-glog-dev \
  python3-numpy python3-scipy python3-yaml zenity \
  ignition-tools libignition-gazebo6 libignition-gazebo6-dev libignition-gazebo6-plugins \
  libignition-physics5-dartsim-dev libignition-rendering6-ogre2-dev \
  qml-module-qtquick-controls qml-module-qtquick-controls2 \
  qml-module-qtquick-dialogs qml-module-qtquick-layouts \
  ros-humble-ros-gz-bridge ros-humble-ros-gz-sim \
  ros-humble-pcl-ros ros-humble-pcl-conversions \
  ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-spatio-temporal-voxel-layer
```

> 若提示找不到 `libignition-gazebo6*`，请先按 [Gazebo Fortress 官方安装说明](https://gazebosim.org/docs/fortress/install_ubuntu/) 添加 `packages.osrfoundation.org` 软件源后再执行上述命令。

### 第二步：克隆仓库并软链至家目录

各工作空间的隔离构建与激活脚本默认按 `~/<工作空间>` 查找路径。将仓库克隆到 `~/R2` 后统一软链到 `~/`，既能保持单一 Git 目录方便 `git pull`，又能直接兼容全部脚本：

```bash
git clone https://github.com/jiang-haibin/R2.git ~/R2
ln -s ~/R2/{scripts,livox_ws,lio_ws,r2_ws,r2_sim_ws,robot_data} ~/
```

> 如果家目录下已有同名旧目录，先备份移走再建立软链。

### 第三步：拉取仓库外两项第三方源码

为控制主仓库体积，`Livox-SDK2` 与含 25 MB 扫描图案表的 MID-360 Gazebo 插件需按固定版本单独拉取：

```bash
# 1. Livox-SDK2 v1.3.1（livox_ws 编译 CustomMsg 与驱动依赖）
mkdir -p ~/third_party
git clone --branch v1.3.1 --single-branch \
  https://github.com/Livox-SDK/Livox-SDK2.git ~/third_party/Livox-SDK2

# 激活 livox_ros_driver2 的 ROS 2 清单文件
cp ~/livox_ws/src/livox_ros_driver2/package_ROS2.xml \
   ~/livox_ws/src/livox_ros_driver2/package.xml

# 2. MID-360 非重复扫描仿真插件（固定提交）
mkdir -p ~/r2_sim_ws/src
git clone https://github.com/jongbob1918/livox_mid360_gz_sim_ros2.git \
  ~/r2_sim_ws/src/livox_mid360_gz_sim
git -C ~/r2_sim_ws/src/livox_mid360_gz_sim checkout f098433a5d662041392d45dee75df1a6b05c74b9
```

### 第四步：按依赖顺序隔离构建 4 个工作空间

依次使用各空间自带的 `build_ros.sh`（内部 `env -i` 隔离编译，无需提前 `source`）：

```bash
# 1. 编译 Livox 消息定义与驱动
bash ~/livox_ws/scripts/build_ros.sh

# 2. 仅编译仿真定位所需的 FAST-LIO2（省内存）
bash ~/lio_ws/scripts/build_ros.sh --packages-select fast_lio

# 3. 编译 MID-360 Gazebo 仿真插件
bash ~/r2_sim_ws/scripts/build_ros.sh --packages-select livox_mid360_gz_sim

# 4. 编译 R2 核心业务包（r2_msgs / r2_mcu / r2_start / r2_nav）
bash ~/r2_ws/scripts/build_ros.sh
```

> `lio_ws/scripts/build_ros.sh` 已内置 `-j2` 限并发控制内存占用，按顺序等待编译完成即可。

### 第五步：运行仿真演示与可视化任务编辑器

编译完成后，打开任意新桌面终端直接运行（脚本自动隔离进入仿真域 `ROS_DOMAIN_ID=87`，无需手动 `source`）：

```bash
# 1. 一键跑完默认全流程（demo.yaml：启动区 -> 侧爬西坡 -> L1 全域 9 点环巡），跑完保留窗口观察
bash ~/r2_sim_ws/scripts/run_mission.sh --keep-open

# 2. 跑 3D 物理双公共区落石得分全流程（居中 44 cm/10° + 冻结先验图 Prior-Map FAST-LIO2）
bash ~/r2_sim_ws/scripts/run_mission.sh --mission ~/r2_sim_ws/config/missions/dual_shared_place.yaml --keep-open

# 3. 打开可视化任务编辑器工作台（浏览器拖拽航点、切换预设并导出 YAML）
bash ~/r2_sim_ws/scripts/edit_mission.sh
```

更多单步调试模式（RViz 鼠标指点导航、手动扫图、切换 `quick.yaml`/`build.yaml`/`build_tower.yaml`/`stress.yaml` 及 `--legacy-reloc` / `--front-lidar` 并存对照）详见 [`r2_sim_ws/README.md`](r2_sim_ws/README.md)。

### 常见问题排查

| 现象 | 原因与处理 |
| --- | --- |
| 报错“检测到已激活 Python venv 或 Conda” | 先执行 `conda deactivate`（或新开未激活 Conda 的终端）再运行脚本 |
| `livox_ws` 编译提示找不到包或 SDK | 检查第三步是否已把 `package_ROS2.xml` 复制为 `package.xml`，且 `~/third_party/Livox-SDK2` 存在 |
| 打开 Gazebo 窗口黑屏/闪退或通过 SSH 运行 | 确认已安装 `qml-module-qtquick-*` 且显卡 OpenGL 驱动正常；无图形桌面时改加 `--headless` 跑无窗口验收 |
| 其他调试终端看不到仿真话题 | 新终端需先执行 `source ~/r2_sim_ws/scripts/activate_ros.sh` 切入仿真域 `87` |

