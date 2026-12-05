# R2 轻量网页运行监控看板使用手册（`r2_monitor`）

运行环境：**上位机3**（Ubuntu 22.04 + ROS 2 Humble，包路径 `/home/rc/r2_ws/src/r2_start`），也支持 Windows 本机 `--demo` 无 ROS 离线演示。

> **使用前记住 3 件事：**
> 1. **不要直接双击 `web/index.html`**：直接打开静态页面没有数据流，必须先在终端启动监控节点，再用浏览器访问 `http://...:8080`。
> 2. **严格只读、不发控制指令**：随开随关，不会干扰正在运行的 Gazebo、Nav2、LIO 或下位机通信。
> 3. **先 `source` 对应环境再启动**：看仿真（域 `87`）就 `source ~/r2_sim_ws/scripts/activate_ros.sh`，看实机（域 `81`）就 `source ~/r2_ws/scripts/activate_ros.sh`。

---

## 一、4 种常用启动方式

### 1. 配合 Gazebo 仿真实时监控（域 `87`，最常用）
新开一个终端旁路挂载，随时可按 `Ctrl+C` 退出：
```bash
source ~/r2_sim_ws/scripts/activate_ros.sh
ros2 run r2_start monitor --ros-args -p use_sim_time:=true -p port:=8080
```

### 2. 实机域 `81` 随 `comm.launch.py` 一并启动
```bash
source ~/r2_ws/scripts/activate_ros.sh
ros2 launch r2_start comm.launch.py monitor:=true monitor_port:=8080
```

### 3. 实机域 `81` 单独旁路启动
```bash
source ~/r2_ws/scripts/activate_ros.sh
ros2 run r2_start monitor --ros-args -p port:=8080
```

### 4. 不开 ROS / 仿真，直接看界面离线演示（`--demo`）
- **上位机3**：
  ```bash
  python3 ~/r2_ws/src/r2_start/scripts/r2_monitor.py --demo --port 8080
  ```
- **Windows 本机**：
  ```powershell
  D:\miniconda\envs\yolo11\python.exe tasks\r2_workspace\r2_ws\src\r2_start\scripts\r2_monitor.py --demo --port 8080
  ```

---

## 二、浏览器如何打开

节点默认监听 `0.0.0.0:8080`，启动后终端会打印访问地址：

- **上位机3 本机浏览器**：打开 `http://127.0.0.1:8080`
- **同局域网 / 同一热点下的笔记本、手机远程看**：打开 `http://<上位机IP>:8080`（例如 `http://192.168.43.22:8080`）

---

## 三、常用可调参数

ROS 2 模式通过 `--ros-args -p <参数名>:=<值>` 传入（全部为只读启动参数）：

| 参数名 | 默认值 | 说明 |
| --- | :---: | --- |
| `port` | `8080` | HTTP 看板端口；8080 被占用时改为 `8081` 等 |
| `host` | `0.0.0.0` | HTTP 监听地址；仅限本机访问可改为 `127.0.0.1` |
| `push_hz` | `5.0` | SSE 实时数据推送频率（Hz） |
| `use_sim_time` | `false` | 接仿真域 `87` 时建议传 `true` |
| `subscribe_imu` | `false` | 设为 `true` 后额外订阅 `/livox/imu` 统计 IMU 频率（200 Hz，默认关闭省开销） |
| `yolo_topic` | `/yolo/detections` | 订阅的 `vision_msgs/Detection2DArray` 话题名；置空 `''` 可关闭视觉订阅 |

示例（改端口为 `8081` 并打开 IMU 频率监测）：
```bash
source ~/r2_sim_ws/scripts/activate_ros.sh
ros2 run r2_start monitor --ros-args -p use_sim_time:=true -p port:=8081 -p subscribe_imu:=true
```

---

## 四、默认监控的内容与自动订阅话题

监控看板自动采集以下话题（均为只读订阅），同时以 `1 Hz` 巡检在线节点与话题列表：

| 话题 | 类型 | 看板用途 |
| --- | --- | --- |
| `mcu_state`（QoS: `TRANSIENT_LOCAL`） | `r2_msgs/McuState` | 连接/急停状态、当前模式（`STOP/NAV/ALIGN/MANUAL`）、动作状态、已受理速度 |
| `cmd_vel_nav` / `cmd_vel_align` / `cmd_vel_manual` | `geometry_msgs/Twist` | 三路速度输入与跨模式速度拦截告警 |
| `/Odometry` / `/aft_mapped_to_init` | `nav_msgs/Odometry` | FAST-LIO2 / Point-LIO 实时定位与轨迹 |
| `sim/chassis/odom` | `nav_msgs/Odometry` | Gazebo 仿真底盘真实平面位姿与实速 |
| `/sim/ground_truth/odometry` | `nav_msgs/Odometry` | 仿真真值对照（与 LIO 对齐计算实时误差） |
| `/diagnostics` / `/rosout` | `DiagnosticArray` / `Log` | 诊断状态与最新系统日志流 |
| `/yolo/detections`（可选） | `vision_msgs/Detection2DArray` | 检测目标数与最高置信度类别 |
| `/livox/imu`（默认关闭） | `sensor_msgs/Imu` | 开启 `subscribe_imu:=true` 时统计 IMU 频率 |

> **任意话题实时 Echo**：在网页里点选任意在线 ROS 话题可临时查看实时消息内容（自动匹配 `RELIABLE`/`BEST_EFFORT`/`TRANSIENT_LOCAL` QoS）；取消选择或关闭网页后，后台 `0.15 s` 内自动销毁临时订阅，保持零背景开销。

---

## 五、常见问题速查

| 现象 | 原因 | 处理方式 |
| --- | --- | --- |
| **网页打开空白或一直断开** | 直接双击了 `web/index.html` 文件，没起后端 | 按第一节先在终端启动 `monitor`，再访问 `http://127.0.0.1:8080` |
| **看板里看不到仿真节点和话题** | 启动监控的终端没加载仿真域 `87` | 确认 `echo $ROS_DOMAIN_ID` 为 `87`，执行 `source ~/r2_sim_ws/scripts/activate_ros.sh` 后重起 |
| **启动报 `Address already in use`** | `8080` 端口已被占用（或上次监控没关） | 关掉旧监控进程，或传 `-p port:=8081` 换端口 |
| **Echo 某自定义消息提示无法加载类型** | 当前终端未加载该自定义消息所在工作空间（如 `livox_ws`） | 仿真终端已自动加载 `livox_ws`；实机终端如需查看请先加载对应工作空间后再起监控 |
| **修改监控代码后如何重编与自检** | `r2_start` 为 `ament_cmake` 包 | 重编：`bash ~/r2_ws/scripts/build_ros.sh --packages-select r2_start`；自检：`/usr/bin/python3 ~/r2_ws/src/r2_start/test/test_monitor_core.py -v` |
