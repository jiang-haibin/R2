# R2 业务工作空间使用手册（`r2_ws`）

运行环境：**上位机3**（Ubuntu 22.04 + ROS 2 Humble），部署路径 `/home/rc/r2_ws`，仓库源码位于 [`r2_ws/`](.)。

> **与 `r2_sim_ws` 的分工**：
> - 要在 **Gazebo 仿真（域 `87`）** 里跑 Nav2、遥控小车或扫图 → 直接看 `~/r2_sim_ws/README.md`，每个终端统一 `source ~/r2_sim_ws/scripts/activate_ros.sh`。
> - 要**单独构建业务包、单独测试模拟 MCU 通信、或独立启动网页监控看板（实机域 `81`）** → 按本手册操作，每个终端统一 `source ~/r2_ws/scripts/activate_ros.sh`。

---

## 一、四个业务包各自做什么

| 包名 | 一句话职责 | 是否已实测 | 详细入口 |
| --- | --- | --- | --- |
| `r2_msgs` | 纯接口定义：`McuState`、`McuAction`、`SetMode`（无运行节点） | 已构建并验证 | 下文接口表 |
| `r2_mcu` | 速度模式仲裁（`STOP/NAV/ALIGN/MANUAL`）、限幅、0.25 s 超时停车与机构 Action 模拟（串口未接入） | `mock` 与 `sim` 均通过 | 见场景 2 |
| `r2_start` | 最小通信启动入口（`comm.launch.py`）、静态 TF 发布与零依赖网页监控看板（`monitor`） | 通信与监控均已上机验证 | [`src/r2_start/README.md`](src/r2_start/README.md) |
| `r2_nav` | 舵轮全向裁剪版 Nav2 配置、极简行为树（删 `BackUp/Spin`）、无 AMCL 启动入口与点云过滤（`cloud_filter`） | 域 87 仿真已通过 | [`src/r2_nav/README.md`](src/r2_nav/README.md) |

---

## 二、常见操作场景（按需直达）

### 场景 1｜修改代码后重新构建 `r2_ws`
**什么时候用**：改动了任意消息定义、`setup.py`、`launch` 或新增包后执行（普通 Python/YAML 改动因 `--symlink-install` 会即时生效）。
```bash
bash ~/r2_ws/scripts/build_ros.sh
```
> 特点：自动隔离外部 Conda/venv 污染，仅用系统 Python 构建 `r2_msgs`、`r2_mcu`、`r2_start`（存在 `src/r2_nav` 时自动一并构建）；需要额外 underlay 时用 `R2_UNDERLAYS=/路径/install` 指定。

### 场景 2｜脱离 Gazebo 单独测试模拟 MCU 通信与接口（域 `81`）
**什么时候用**：只验证 `r2_mcu` 的模式切换、超时停车和模拟机构 Action，不启动 Gazebo 或 Nav2。

- **终端 1：启动最小通信与静态 TF**
  ```bash
  source ~/r2_ws/scripts/activate_ros.sh
  ros2 launch r2_start comm.launch.py
  ```
  > 默认 `transport:=mock`（不碰串口）、根命名空间 `/`、`static_tf.yaml` 默认为空列表（不发布猜测外参）。

- **终端 2：测试模式切换与状态查看**
  ```bash
  source ~/r2_ws/scripts/activate_ros.sh
  # 切入 NAV 模式（0=STOP, 1=NAV, 2=ALIGN, 3=MANUAL）
  ros2 service call /set_mode r2_msgs/srv/SetMode '{mode: 1}'
  # 查看 MCU 状态与已受理速度
  ros2 topic echo /mcu_state --once
  ```

- **离线/隔离自动回归检查**
  ```bash
  source ~/r2_ws/scripts/activate_ros.sh
  /usr/bin/python3 ~/r2_ws/src/r2_mcu/test/test_transport.py
  /usr/bin/python3 ~/r2_ws/src/r2_nav/test/test_nav_core.py
  /usr/bin/python3 ~/r2_ws/tests/ros_integration.py \
    --report ~/robot_data/deployment/r2-initial-20261101/ros-check.json
  ```

### 场景 3｜启动只读网页监控看板（`r2_monitor`）
**什么时候用**：在浏览器实时查看发车自检、速度拦截告警、V3 场地车位与任意 ROS 2 话题实时打印（默认 `http://127.0.0.1:8080`，详细说明见 [`src/r2_start/README.md`](src/r2_start/README.md)）。

- **Windows 本机无 ROS 离线演示**（在仓库根目录运行）
  ```powershell
  python r2_ws\src\r2_start\scripts\r2_monitor.py --demo --port 8080
  ```
- **上位机实机域 `81` 随通信一并启动**
  ```bash
  source ~/r2_ws/scripts/activate_ros.sh
  ros2 launch r2_start comm.launch.py monitor:=true monitor_port:=8080
  ```
- **上位机仿真域 `87` 独立旁路挂载**（随开随关，不影响主仿真进程）
  ```bash
  source ~/r2_sim_ws/scripts/activate_ros.sh
  ros2 run r2_start monitor --ros-args -p port:=8080
  ```

### 场景 4｜在 Gazebo 仿真中运行 `r2_nav` 全向导航
直接按 `~/r2_sim_ws/README.md` 的 **「功能 1｜Nav2 鼠标指点导航」** 或 **「功能 2｜Nav2 一键自动验收」** 启动；`r2_nav` 的参数、动态切图、清残影和抱石自裁说明见 [`src/r2_nav/README.md`](src/r2_nav/README.md)。

### 场景 5｜实车 / 仿真 10 秒点云活动包络盒标定（`tool/`）
**什么时候用**：真车装好 MID-360 后，或夹爪/机械臂改版后，需要精确标定 `base_link` 下的车体与活动机构 3D 包络盒（供 `r2_nav` `/cloud_filter` 与已合入 `FAST-LIO2` 预处理入口的 `envelope.*` 参数去除自家机构点云）。
- 车停平地静止并启动雷达驱动（实机域 `81` 发 `/livox/lidar`），任意新终端无需先手动 `source`，直接一条命令运行：
  ```bash
  # 最推荐：前 3 秒静底建背景，后 10 秒单测某一个会动的机构（抗实验室杂物干扰）
  bash ~/r2_ws/tool/run_measure_envelope.sh --mode diff --name claw   # 只动右侧夹爪（升降+开合+抱石）
  bash ~/r2_ws/tool/run_measure_envelope.sh --mode diff --name arm    # 只动左侧机械臂（全行程摆动）

  # 一次 10 秒录全车（同时活动夹爪与机械臂，自动拆出 body_box / claw_block_box / arm_box）
  bash ~/r2_ws/tool/run_measure_envelope.sh

  # 仿真域 87 联调 / 离线演示自测
  bash ~/r2_ws/tool/run_measure_envelope.sh --sim
  bash ~/r2_ws/tool/run_measure_envelope.sh --demo
  ```
- 默认采用居中 `44 cm / 10°` 外参（支持 `--lidar-mount front` 或 `--lidar-x/--lidar-height/--lidar-pitch-deg` 覆盖），自动兼容 `CustomMsg` / `PointCloud2`，经 26-邻域体素去噪与地板保护（`z_min ≥ 0.03 m`）后打印推荐包络盒、`ros2 param set` 命令、`FAST-LIO2` 参数片段，并自动保存 JSON 报告到 `~/robot_data/calibration/`。离线单测：`python3 -m unittest ~/r2_ws/tests/test_measure_envelope.py -v`。

---

## 三、核心 ROS 2 接口约定（默认根命名空间 `/`）

| 接口 | 类型 | 说明与安全约束 |
| --- | --- | --- |
| `/cmd_vel_nav` / `/cmd_vel_align` / `/cmd_vel_manual` | `geometry_msgs/msg/Twist` | 分路速度输入，仅接受当前模式对应通道；当前 `mcu.yaml` 仿真/模拟联调限幅为平面合速度 `1.3 m/s`、角速度 `2.4 rad/s`（实车安全上限待电控标定后下调确认），`0.25 s` 无新帧自动清零（单调时钟看门狗，不受 `/clock` 暂停影响） |
| `/set_mode` | `r2_msgs/srv/SetMode` | `0=STOP`、`1=NAV`、`2=ALIGN`、`3=MANUAL`；默认 `STOP`，每次切换清空旧速度，不沿用残留命令 |
| `/mcu_state` | `r2_msgs/msg/McuState` | 发布下位机状态、当前模式、`commanded_velocity`（已受理命令，非真实轮速）及 `block_detected_valid`（当前恒为 `false`） |
| `/mcu_action` | `r2_msgs/action/McuAction` | `GRAB/RELEASE/LIFT/FLIP` 模拟动作（默认 `0.2 s` 完成、`3.0 s` 超时）；受理即锁 `STOP`，执行中拒绝切非 `STOP`，结束仍保持 `STOP` |

> **安全边界**：真实串口协议（帧格式、CRC、ACK、断线重连）与下位机本地急停/失联看门狗尚未接入，`transport=serial` 当前会显式报错退出。
