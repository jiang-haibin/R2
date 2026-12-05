# R2 — ABU Robocon 2027 (RC26) R2 自动机器人上位机工程

本仓库承载 ABU Robocon 2027 赛季（队内称 RC26）**R2 全自动机器人**的上位机软件架构、核心业务包、定位与仿真工作空间及共享传感器接入层。目标运行环境为 **Ubuntu 22.04 LTS + ROS 2 Humble**（默认计算平台：AMD Ryzen 7 8845HS / Radeon 780M）。

---

## 1. 分层工作空间结构

采用**“底层驱动与推理底座 + 独立定位层 `lio_ws` + RC 业务层 `r2_ws` + 独立仿真层 `r2_sim_ws` + 现场资产目录 `robot_data`”**的多工作空间分层架构（部署至上位机 `/home/rc/` 对应同名目录）：

```text
R2/
├── scripts/
│   └── ros_env.sh              # 公共 ROS 2 环境加载器：统一通信域、幂等去重与跨模式混叠拦截
├── docs/                       # 核心架构、目标、任务状态机/行为树与仿真指南
│   ├── architecture.md         # 上位机目录分层、接口契约与分期落地方案
│   ├── goal.md                 # 视觉组五大工作板块定义
│   ├── r2_task.md              # R2 阶段状态机与台上行为树设计
│   └── simulation_guide.md     # Gazebo Fortress 传感器、定位与导航仿真指南
│
├── r2_ws/                      # [核心自研] RC 业务工作空间（ROS_DOMAIN_ID=81）
│   ├── scripts/                # activate_ros.sh / build_ros.sh（env -i 纯净隔离构建）
│   ├── src/
│   │   ├── r2_msgs/            # 纯 rosidl 接口定义（McuState / McuAction / SetMode）
│   │   ├── r2_start/           # 启动编排、静态 TF 严格校验（comm.launch.py）与轻量网页监控
│   │   ├── r2_mcu/             # 唯一底层控制出口：模式互斥、单调时钟看门狗与 Action 服务端
│   │   └── r2_nav/             # 全向裁剪版 Nav2、极简行为树、点云切片（cloud_filter）与交互图解
│   └── tests/                  # 独立通信域 ROS 2 集成与边界验收脚本
│
├── r2_sim_ws/                  # [仿真验证] 国赛 V3 场地、虚拟 MID-360、FAST-LIO2 与 Nav2 联调（域 87）
│   ├── worlds/nvwa_v3.sdf      # 女娲补天竞技赛 V3 场地几何模型
│   ├── models/mid360.sdf       # 虚拟雷达、简化车体（纯视觉）、IMU 与速度控制模型
│   ├── maps/                   # 由场地 SDF 导出的四套分层 2D 占据图与安全航点表
│   ├── launch/field.launch.py  # 场地生成、ros_gz_bridge、理想定位与 LIO 一键联调入口
│   ├── tools/                  # 2D 地图生成、理想定位适配、Nav2 自动验收、键盘与误差工具
│   └── src/README.md           # livox_mid360_gz_sim 固定提交拉取说明
│
├── lio_ws/                     # [三维定位] 激光惯性里程计与重定位工作空间
│   ├── launch/scan.launch.py   # 实机 MID-360 + FAST-LIO2/Point-LIO + RViz 单终端快捷入口
│   ├── config/                 # 面向实机 MID-360 调优的 FAST-LIO2 / Point-LIO 参数与 scan.rviz
│   ├── scripts/                # 依赖 livox_ws 消息定义的隔离构建与激活脚本
│   └── src/                    # FAST_LIO_ROS2 与 Point-LIO 候选前端源码
│
├── yolo_ws/                    # [GPU 感知] Radeon 780M NCNN + Vulkan FP16 推理底座与 ROS 2 节点
│   ├── src/yolo_ws/            # ROS 2 检测包（系统 Python 与独立 GPU venv 子进程隔离）
│   ├── scripts/                # 模型导出、实时相机测试、环境检查与构建脚本
│   └── models/README.md        # 模型权重存放与导出说明（大权重不入 Git）
│
├── livox_ws/                   # [雷达驱动] Livox MID-360 ROS 2 驱动与静态网口配置
├── depth_ws/                   # [深度相机] Orbbec DaBai 取流脚本、标定核验与 SDK 接入说明
├── imu_ws/                     # [备选传感器] 外接串口 IMU ROS 2 驱动与 YbImuLib 通信库
├── manifold_ws/                # [备选传感器] Manifold Odin1 驱动与里程计配置
└── robot_data/                 # [现场资产模板] 标定、权重、PCD/2D 地图、rosbag 与部署记录骨架
```

---

## 2. 环境与工程准则

1. **`~/.bashrc` 零污染、公共加载器去重与跨模式防串台**：
   禁止在上位机 `~/.bashrc` 中自动 `source` 系统 ROS 或任何工作空间。各工作空间的 `scripts/activate_ros.sh` 统一委托给顶层 [`scripts/ros_env.sh`](scripts/ros_env.sh)：
   - **通信域对齐与隔离**：实机全链路（`livox_ws` / `lio_ws` / `yolo_ws` / `depth_ws` / `imu_ws` / `manifold_ws` / `r2_ws`）统一默认 `ROS_DOMAIN_ID=81`、`ROS_LOCALHOST_ONLY=1`；仿真 `r2_sim_ws` 独占 `ROS_DOMAIN_ID=87` 与 `IGN_PARTITION=r2_sim_87`。
   - **同模式幂等叠加**：新终端通常只需 `source` 目标空间的 `activate_ros.sh`；即使在同一实机终端依次 `source` 多个空间的 `activate_ros.sh`，`Humble` 与已加载的 `local_setup.bash` 也会自动跳过不重复执行。
   - **跨模式互斥拦截**：同一终端内禁止混叠 `real`（实机域 81）、`sim`（仿真域 87）与 `ncnn`（GPU 虚拟环境），检测到跨模式调用时立即报错拒绝，防止通信域串台或清空 ROS `PYTHONPATH`。
   ```bash
   source ~/<workspace>/scripts/activate_ros.sh
   ```
2. **纯净隔离构建（`env -i`）**：
   各工作空间统一通过 `bash ~/<workspace>/scripts/build_ros.sh` 构建，内部使用 `env -i` 清空终端残留的 Conda/venv/`PYTHONPATH` 及自身旧 `install/` 污染，配合 `--symlink-install` 实现配置与 Python 源码软链生效。
3. **单向依赖与唯一控制出口**：
   - 依赖方向固定为：`Humble` → 传感器驱动（`livox_ws` / `depth_ws` / `yolo_ws`）→ `lio_ws` → `r2_ws`；定位层对外输出标准 `Odometry` / `TF`，不反向依赖 `r2_msgs`。
   - 底盘速度与机构动作统一收敛至 `r2_mcu` 内部显式模式机（`STOP` / `NAV` / `ALIGN` / `MANUAL`），机构动作执行期间及结束后强制保持 `STOP`；下位机保留电机闭环、急停与失联保护。

---

## 3. 快速开始

将本仓库各工作空间目录同步或软链至上位机 `/home/rc/` 对应路径后，可按模块独立构建与验证：

### 3.1 R2 核心业务包构建与集成自检（`r2_ws`）
```bash
bash ~/r2_ws/scripts/build_ros.sh
source ~/r2_ws/scripts/activate_ros.sh
/usr/bin/python3 ~/r2_ws/src/r2_mcu/test/test_transport.py
/usr/bin/python3 ~/r2_ws/src/r2_nav/test/test_nav_core.py
/usr/bin/python3 ~/r2_ws/tests/ros_integration.py
ros2 launch r2_start comm.launch.py
```

### 3.2 MID-360 驱动与三维定位（`livox_ws` + `lio_ws`）
```bash
bash ~/livox_ws/scripts/build_ros.sh
bash ~/lio_ws/scripts/build_ros.sh
source ~/lio_ws/scripts/activate_ros.sh
# 单终端一键启动驱动 + FAST-LIO2 + RViz（切 Point-LIO 加 algorithm:=point，建图存 PCD 加 save_pcd:=true）
ros2 launch "$HOME/lio_ws/launch/scan.launch.py"
```
详见 [`lio_ws/README.md`](lio_ws/README.md) 与 [`livox_ws/docs/`](livox_ws/docs/)。

### 3.3 国赛 V3 场地 Gazebo 仿真、理想底盘与全向 Nav2 联调（`r2_sim_ws` + `r2_nav`）
先按 [`r2_sim_ws/src/README.md`](r2_sim_ws/src/README.md) 拉取固定版本的 `livox_mid360_gz_sim` 插件并编译，随后执行：
```bash
source ~/r2_sim_ws/scripts/activate_ros.sh
# 功能 1：启动场地 + r2_mcu + 理想定位（另开终端启动 r2_nav 与 RViz2）
ros2 launch ~/r2_sim_ws/launch/field.launch.py mcu:=true lio:=false ideal_odom:=true
# 另开终端启动裁剪版全向 Nav2（含 STVL 与点云过滤）：
ros2 launch r2_nav nav2.launch.py map:="$HOME/r2_sim_ws/maps/l1_map.yaml" use_stvl:=true
```
详细四项功能入口、RViz 指点导航、一键自动验收与手动扫图步骤见 [`r2_sim_ws/README.md`](r2_sim_ws/README.md) 与 [`r2_ws/src/r2_nav/README.md`](r2_ws/src/r2_nav/README.md)。

### 3.4 YOLO Vulkan GPU FP16 检测（`yolo_ws`）
```bash
bash ~/yolo_ws/scripts/build_ros.sh
source ~/yolo_ws/scripts/activate_ros.sh
ros2 launch yolo_ws yolo.launch.py
```
GPU 虚拟环境初始化与模型导出见 [`yolo_ws/README.md`](yolo_ws/README.md) 及 [`yolo_ws/docs/technical_guide.md`](yolo_ws/docs/technical_guide.md)。

---

## 4. 文档导航

- [上位机目录与软件架构方案](docs/architecture.md)
- [视觉组五大板块工作目标](docs/goal.md)
- [R2 阶段状态机与台上行为树框架](docs/r2_task.md)
- [R2 仿真环境搭建完整指南](docs/simulation_guide.md)
- [现场数据与资产目录规范](robot_data/README.md)
