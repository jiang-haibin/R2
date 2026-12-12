# MID-360 上位机3使用说明

适用环境：上位机3（`pc-Default-string`，Ubuntu 22.04.5，ROS 2 Humble，实机默认域 `ROS_DOMAIN_ID=81`）。  
接线要求：MID-360 独立直流供电，网线接有线口 `enp3s0`（自动激活 `mid360` 连接，主机 `192.168.1.50/24`，雷达 `192.168.1.102`）。每次启动后让雷达先**静置 2～3 秒**完成 IMU 初始化再移动。

---

## 1. 快捷启动（1 个终端一键运行）

每个新终端先加载一次统一环境，再按场景选择组合（同一时间只允许运行一套扫描，按一次 `Ctrl+C` 或关闭 RViz 窗口即可整套退出）：

| 场景 | 算法 | 存 PCD 地图 | 启动参数 |
| --- | --- | --- | --- |
| 日常定位（默认） | FAST-LIO2 | 否 | 无附加参数 |
| 日常定位对照 | Point-LIO | 否 | `algorithm:=point` |
| 扫场建图存 PCD | FAST-LIO2 | **是** | `save_pcd:=true`（`Ctrl+C` 退出自动落盘） |
| 扫场建图存 PCD | Point-LIO | **是** | `algorithm:=point save_pcd:=true`（`Ctrl+C` 退出自动落盘） |
| 纯 SSH 无界面 | 任选其一 | 可选 | 追加 `rviz:=false` |

### 1.1 只跑实时定位（不保存 PCD，省内存）

- **启动 FAST-LIO2 + 驱动 + RViz**（里程计 `/Odometry`，TF `camera_init → body`）：

```bash
source ~/lio_ws/scripts/activate_ros.sh
ros2 launch "$HOME/lio_ws/launch/scan.launch.py"
```

- **启动 Point-LIO + 驱动 + RViz**（里程计 `/aft_mapped_to_init`，TF `camera_init → aft_mapped`）：

```bash
source ~/lio_ws/scripts/activate_ros.sh
ros2 launch "$HOME/lio_ws/launch/scan.launch.py" algorithm:=point
```

### 1.2 扫图并录制保存 PCD 地图（`save_pcd:=true`，统一 1 个终端）

> 启动即开始往内存中累积全场点云，**扫完停稳雷达后直接在当前终端按一次 `Ctrl+C`（或关闭 RViz 窗口）等待进程退出，两种算法都会自动把地图保存成 `.pcd` 文件**（不要连按强杀）。日常跑车保持默认 `false` 防止长时间运行占满内存；可选追加 `pcd_path:=/绝对路径/xxx.pcd` 自定义文件名，留空自动按时间戳命名。

- **FAST-LIO2 建图保存**（退出自动保存到 `~/robot_data/maps/fastlio/fastlio-<时间戳>.pcd`；若想不退出中途先存快照，也可调 `ros2 service call /map_save std_srvs/srv/Trigger '{}'`）：

```bash
source ~/lio_ws/scripts/activate_ros.sh
ros2 launch "$HOME/lio_ws/launch/scan.launch.py" save_pcd:=true
```

- **Point-LIO 建图保存**（退出先写 `~/lio_ws/src/Point-LIO/PCD/scans.pcd`，随后自动复制归档到 `~/robot_data/maps/pointlio/pointlio-<时间戳>.pcd`）：

```bash
source ~/lio_ws/scripts/activate_ros.sh
ros2 launch "$HOME/lio_ws/launch/scan.launch.py" algorithm:=point save_pcd:=true
```

### 1.3 RViz 显示说明与纯 SSH 启动

- 默认 RViz 配置（`~/lio_ws/config/scan.rviz`）：`Fixed Frame` 已设为 `camera_init`，默认开启近 10 秒配准点云 `/cloud_registered` 与绿色轨迹 `/path`。
  - 需要看实时坐标轴：点左侧 `Add` → `TF`。
  - FAST-LIO2 开启 `save_pcd:=true` 时还会以 1 Hz 发布全局累积点云 `/Laser_map`，可在 RViz 中 `Add` → `By topic` → `/Laser_map` 查看不消散的整图。
- **纯 SSH 无显示器启动**：在任意上述命令后追加 `rviz:=false`，例如：

```bash
source ~/lio_ws/scripts/activate_ros.sh
ros2 launch "$HOME/lio_ws/launch/scan.launch.py" algorithm:=point rviz:=false
```

---

## 2. 快捷命令与底层基本命令的关系

`scan.launch.py` 不是新造的算法，而是把原本需要手开 **3 个终端**的底层基本命令打包到同一生命周期中，外加实机域检查、UDP 端口防冲突和一键联动退出：

```text
ros2 launch ~/lio_ws/launch/scan.launch.py [algorithm:=fast|point] [save_pcd:=true|false] [rviz:=true|false]
 │
 ├── [前置防呆] 校验实机域 ROS_DOMAIN_ID=81（拦仿真域 87）、查 56101~56501 端口与旧节点占用
 │
 ├── [子进程 1：雷达驱动] ──▶ 等价基本命令：ros2 launch livox_ros_driver2 msg_MID360_launch.py
 │     读取 ~/livox_ws/install/.../MID360_config.json
 │     发布 /livox/lidar (CustomMsg, 10 Hz, 含逐点时间戳) + /livox/imu (Imu, 200 Hz)
 │
 ├── [子进程 2：定位前端] ──▶ 二选一订阅 /livox/lidar + /livox/imu，解算位姿、点云与动态 TF
 │     ├─ algorithm:=fast  ──▶ ros2 run fast_lio fastlio_mapping --ros-args --params-file .../fastlio/mid360.yaml
 │     └─ algorithm:=point ──▶ ros2 run point_lio pointlio_mapping --ros-args --params-file .../pointlio/mid360.yaml
 │
 └── [子进程 3：可视化]   ──▶ 等价基本命令：rviz2 -d ~/lio_ws/config/scan.rviz （rviz:=false 时跳过）
```

### 2.1 各模块的等价底层基本命令对照表

当你只想单独调试某一层（例如只启驱动录包、离线回放 rosbag 只跑算法、或单独看原始点云）时，才需要拆开用下面的基本命令：

| 模块 | 底层基本命令（均须先 `source ~/lio_ws/scripts/activate_ros.sh`） | 关键说明 |
| --- | --- | --- |
| **环境加载** | `source ~/lio_ws/scripts/activate_ros.sh` | 底层调用 `~/scripts/ros_env.sh --profile real`，一次性加载 Humble + `livox_ws` + `lio_ws`，默认锁实机域 `81`、`ROS_LOCALHOST_ONLY=1`（`~/livox_ws/scripts/activate_ros.sh` 只加载驱动不含定位包） |
| **CustomMsg 驱动**（给算法用） | `ros2 launch livox_ros_driver2 msg_MID360_launch.py` | `xfer_format=1`，发 `livox_ros_driver2/msg/CustomMsg`，不启 RViz；FAST / Point 必须用这种格式 |
| **PointCloud2 驱动**（单看原始点云） | `ros2 launch livox_ros_driver2 rviz_MID360_launch.py` | `xfer_format=0`，发标准 `PointCloud2`（`livox_frame`）并自带 RViz；**纯驱动不发 `/tf`**（RViz 提示 `No tf data` 属正常），且**不能与定位算法或 `scan.launch.py` 同时开** |
| **FAST-LIO2 节点** | `ros2 run fast_lio fastlio_mapping --ros-args --params-file "$HOME/lio_ws/config/fastlio/mid360.yaml"` | `save_pcd:=true` 等价于追加 `-p publish.map_en:=true -p pcd_save.pcd_save_en:=true -p map_file_path:=<路径>`；支持冻结先验图定位（见下节 2.2，默认 `prior.freeze_map:=false` 不影响扫图） |
| **Point-LIO 节点** | `ros2 run point_lio pointlio_mapping --ros-args --params-file "$HOME/lio_ws/config/pointlio/mid360.yaml"` | `save_pcd:=true` 等价于追加 `-p pcd_save.pcd_save_en:=true`（退出写到 `~/lio_ws/src/Point-LIO/PCD/scans.pcd`） |
| **RViz 界面** | `rviz2 -d "$HOME/lio_ws/config/scan.rviz"` | 兼容两套算法的 `/cloud_registered` 与 `/path`（勿用 `point_lio` 自带的 ROS 1 旧版 `loam_livox.rviz`） |

### 2.2 冻结先验图定位模式（`Prior-Map FAST-LIO2`，2026-12-12 合入）

针对赛场无外墙、雷达朝向空旷区域时增量建图 `FAST-LIO2` 易发生长期漂移的问题，2026-12-12 已将**单系统冻结先验图模式**合入源码 [`src/FAST_LIO_ROS2/src/laserMapping.cpp`](src/FAST_LIO_ROS2/src/laserMapping.cpp)（原版与补丁备份于上位机3 `/home/rc/robot_data/deployment/prior-fastlio-merge-20261212/`）。

**源码 5 处核心修改（`laserMapping.cpp`）**：
1. **新增 6 个 ROS 2 参数声明与读取**（`L124–L129`、`L849–L854`、`L891–L896`）：默认 `prior.freeze_map=false`、`prior.max_match_sq_dist=5.0`，关闭时 **100% 退化为原版 FAST-LIO2**，不影响日常扫图。
2. **首帧预加载先验 PCD 并构建静态 `ikd-Tree`**（`L1027–L1068`）：开启 `prior.freeze_map=true` 且指定 `prior.map_path` 后，节点首帧直接加载场地 `.pcd`（`PointXYZI`），按 `inv(T_map_camera_init)`（由 `prior.init_pos` / `prior.init_quat` 给出）变换到 `camera_init` 坐标系，经 `prior.voxel_size` 体素降采样后一次性调用 `ikdtree.Build(...)`。
3. **关闭滑窗删除**（`L1017`）：`if (!freeze_prior_map) lasermap_fov_segment();`，防止先验点云被局部滑动窗口裁掉。
4. **关闭增量写图实现地图冻结**（`L1135`）：`if (!freeze_prior_map) map_incremental();`，使每一帧都在 IESKF 迭代内部直接对冻结的场地静态先验地图做紧耦合点面残差更新，彻底消除增量漂移、动态地石污染地图以及外挂重定位后端的跳变与延迟。
5. **可配置平面近邻距离门限**（`L723`）：将原硬编码 `pointSearchSqDis[...] > 5` 改为 `> prior_max_match_sq_dist`；冻结先验模式下推荐收紧至 `0.64`（`0.8 m` 半径），抑制抱石/动态遮挡或空旷远点跨区误匹配。

**新增参数表**：

| 参数名 | 默认值 | 冻结先验推荐值 | 说明 |
| --- | --- | --- | --- |
| `prior.freeze_map` | `false` | `true` | 冻结先验图总开关（`false` 时完全等价原版 FAST-LIO2） |
| `prior.map_path` | `""` | `<场地.pcd绝对路径>` | 赛前先验点云路径（`PointXYZI`） |
| `prior.voxel_size` | `0.06` | `0.05` | 构建静态 `ikd-Tree` 的体素分辨率（m） |
| `prior.max_match_sq_dist` | `5.0` | `0.64` | IESKF 平面近邻最大平方距离门限（`m²`，`0.64` 即 `0.8 m`） |
| `prior.init_pos` | `[0.0, 0.0, 0.0]` | `[x, y, z]` | 初始雷达光心在 `map` 中的位置 `t_map_camera_init`（m） |
| `prior.init_quat` | `[0.0, 0.0, 0.0, 1.0]` | `[qx, qy, qz, qw]` | 初始雷达光心在 `map` 中的姿态四元数 `q_map_camera_init` |

**独立启动示例（供仿真/实机调试）**：
```bash
source ~/lio_ws/scripts/activate_ros.sh
ros2 run fast_lio fastlio_mapping --ros-args \
  --params-file "$HOME/lio_ws/config/fastlio/mid360.yaml" \
  -p prior.freeze_map:=true \
  -p prior.map_path:="$HOME/r2_sim_ws/maps/field.pcd" \
  -p prior.voxel_size:=0.05 \
  -p prior.max_match_sq_dist:=0.64 \
  -p prior.init_pos:="[-4.40, -5.00, 0.44]" \
  -p prior.init_quat:="[0.0, 0.087156, 0.0, 0.996195]"
```
> **实机启用边界**：仿真中 `r2_sim_ws/launch/field.launch.py` 会按出生位姿和雷达外参自动计算 `prior.init_pos/quat`（`localization: prior_fastlio` 为当前仿真默认）；实机赛场因人工摆车存在约 `5–10 cm / 3–5°` 初值偏差，真车启用前需补齐开机静置粗对齐并保证赛前扫图 `.pcd` 已清理动态人墙且与 `map` 精确调平。详情见 [FAST-LIO2 部署与冻结先验图改造记录](../livox_ws/docs/slam_deploy.md#9-2026-12-12-冻结先验图模式prior-map-fast-lio2合入说明)。

### 2.3 预处理动态包络盒与看图模式 `/Laser_map` 清理（2026-12-12 合入）

为避免随车体移动的车架、夹爪及抱持地石点云污染扫图或拉偏定位，同时保留车外交接区待抓地石与公共区已落石塔，已在 [`src/FAST_LIO_ROS2/src/preprocess.h`](src/FAST_LIO_ROS2/src/preprocess.h)、[`preprocess.cpp`](src/FAST_LIO_ROS2/src/preprocess.cpp) 与 [`laserMapping.cpp`](src/FAST_LIO_ROS2/src/laserMapping.cpp) 中合入动态包络盒与看图模式清理逻辑（可复现补丁见 `r2_sim_ws/tools/patch_fastlio_envelope.py`）：

- **源头过滤（`Preprocess::avia_handler` / `mid360_handler`）**：当 `envelope.enable=true` 时，按刚性外参（`envelope.lidar_pos`、`envelope.lidar_rpy_deg`）将点换算至 `base_link`，剔除常驻车体包络盒 `envelope.body_box` 与按需抱石包络盒 `envelope.block_box`（仅 `envelope.carrying_block=true` 时生效；默认 `envelope.enable=false` 兼容旧扫图）。
- **运行期热更新**：`/laser_mapping` 注册 `add_on_set_parameters_callback`，支持在 `mtx_buffer` 锁保护下实时切换 `envelope.carrying_block` 与更新 `envelope.block_box`（如仿真 `sim_manipulator.py` 在抓起/升降过渡/落放/释放时同步联动 `/laser_mapping` 与 `/cloud_filter`）。
- **看图模式停发 `/Laser_map` 累加点云**：当 `prior.freeze_map=true` 时跳过 `map_publish_callback()`，避免历史扫描拖尾叠加在冻结先验底图上；普通扫图模式不受影响。

| 参数名 | 默认值 | 说明 |
| --- | --- | --- |
| `envelope.enable` | `false` | 预处理包络盒总开关（`false` 时零开销关闭） |
| `envelope.lidar_pos` | `[0.0, 0.0, 0.0]` | 雷达光心在 `base_link` 中的平移 `[x, y, z]`（m） |
| `envelope.lidar_rpy_deg` | `[0.0, 0.0, 0.0]` | 雷达相对 `base_link` 的 Z-Y-X 欧拉角 `[roll, pitch, yaw]`（度） |
| `envelope.body_box` | `[-0.41, 0.365, -0.44, 0.32, 0.02, 0.73]` | 常驻车体包络盒 `[x_min, x_max, y_min, y_max, z_min, z_max]`（m） |
| `envelope.carrying_block` | `false` | 动态抱石开关（抓起置 `true`，释放落稳置 `false`） |
| `envelope.block_box` | `[-0.21, 0.21, -0.69, -0.27, 0.03, 0.45]` | 动态抱石包络盒（支持随升降高度运行期热调 Z 区间） |

---

## 3. 录包回放、网络检查与维护常用命令

### 3.1 录原始 rosbag 与离线回放

- **录制原始数据**（可在 `scan.launch.py` 运行时另开终端同步录，或单开 `msg_MID360_launch.py` 录）：

```bash
source ~/lio_ws/scripts/activate_ros.sh
mkdir -p ~/robot_data/bags/mid360
MID360_BAG="$HOME/robot_data/bags/mid360/$(date +%Y%m%d-%H%M%S)-custommsg"
ros2 bag record -o "$MID360_BAG" /livox/lidar /livox/imu
# 按 Ctrl+C 等待写盘完成后检查：
ros2 bag info "$MID360_BAG"
```

- **离线回放给算法**（**先停止真雷达驱动/`scan.launch.py`**，开两个终端分别跑算法与播包，开启仿真时钟 `use_sim_time:=true`）：

```bash
# 终端 1：启动算法（示例为 FAST-LIO2，Point-LIO 同理换包名与 yaml）
source ~/lio_ws/scripts/activate_ros.sh
ros2 run fast_lio fastlio_mapping --ros-args \
  --params-file "$HOME/lio_ws/config/fastlio/mid360.yaml" \
  -p use_sim_time:=true

# 终端 2：播放录包并发布 /clock
source ~/lio_ws/scripts/activate_ros.sh
ros2 bag play ~/robot_data/bags/mid360/<实际bag目录> --clock 100 --delay 3
```

### 3.2 接线连通性、频率检查与代码重建

```bash
# 1. 查有线口 enp3s0 与雷达连通性（预期主机 192.168.1.50/24，走 enp3s0 ping 通 192.168.1.102）
ip -br addr show enp3s0
sudo nmcli connection up mid360
ip route get 192.168.1.102
ping -c 4 192.168.1.102

# 2. 查话题实时频率（新终端先 source ~/lio_ws/scripts/activate_ros.sh）
timeout 10s ros2 topic hz /livox/lidar
timeout 10s ros2 topic hz /Odometry            # FAST-LIO2
timeout 10s ros2 topic hz /aft_mapped_to_init  # Point-LIO

# 3. 改雷达 IP 后重建驱动（livox_ws 安装区 JSON 非软链接，改 src/.../MID360_config.json 后须执行构建同步）
bash ~/livox_ws/scripts/build_ros.sh

# 4. 单独重编定位包
bash ~/lio_ws/scripts/build_ros.sh --packages-select fast_lio
bash ~/lio_ws/scripts/build_ros.sh --packages-select point_lio
```

---

## 4. 进阶参考文档

- [从零安装、网络配置与详细排障](../livox_ws/docs/env_setup.md)
- [FAST-LIO2 部署、退出修复记录与统一坐标设计](../livox_ws/docs/slam_deploy.md)
- [Point-LIO 参数说明与部署细节](../livox_ws/docs/point_lio_guide.md)
- [场外脏数据过滤计划](../livox_ws/docs/noise_filter.md)
