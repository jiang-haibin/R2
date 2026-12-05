# R2 仿真工作空间使用手册（`r2_sim_ws`）

运行环境：**上位机3**（Ubuntu 22.04 + ROS 2 Humble + Gazebo Fortress），目录 `/home/rc/r2_sim_ws`。

> **使用前先记住 2 条规则：**
> 1. **每个新开终端的第一条命令固定都是**：`source ~/r2_sim_ws/scripts/activate_ros.sh`（自动加载 Humble、Livox、LIO、`r2_ws`、`r2_sim_ws` 并锁死仿真域 `ROS_DOMAIN_ID=87`）。
> 2. **同一时间只运行下面 1 个功能！** 切换功能前，先在旧终端里按 `Ctrl+C` 把上一次的 Gazebo 和所有节点全关停。

---

## 一、先选你要做什么（4 个独立功能总表）

| 功能 | 一句话说明 | 需要开几个终端 | 底层组合 | 直达 |
| --- | --- | :---: | --- | --- |
| **功能 1｜Nav2 鼠标指点导航** | 在 RViz2 里点地图，车自动避障开过去停稳（**日常调试最常用**） | 3 | Gazebo + `r2_mcu` + 理想定位 + `r2_nav` + RViz2 | [前往功能 1](#功能-1nav2-鼠标指点导航最常用) |
| **功能 2｜Nav2 一键自动验收** | 不点鼠标，自动跑直行、转向、中途取消停车并出 JSON 报告 | 3 | Gazebo + `r2_mcu` + 理想定位 + `r2_nav` + 验收脚本 | [前往功能 2](#功能-2nav2-一键自动验收测试) |
| **功能 3｜MCU 模式仲裁与手动遥控** | 不开 Nav2，测 `STOP/NAV/ALIGN/MANUAL` 切模式、键盘开车、超时停车 | 2 | Gazebo + `r2_mcu` + 手动发速/键盘 | [前往功能 3](#功能-3mcu-模式仲裁与手动遥控) |
| **功能 4｜手动扫图与 FAST-LIO2 建图** | 不开 MCU/Nav2，键盘移动虚拟 MID-360，看 FAST-LIO2 误差并存 `.pcd` | 3～4 | Gazebo + FAST-LIO2 + 误差工具 + 键盘 | [前往功能 4](#功能-4手动扫图与-fast-lio2-定位误差测试) |

> **关键区别**：功能 1、2 用的是**理想定位**（`ideal_odom:=true lio:=false`，测试 Nav2 本身）；功能 4 用的是 **FAST-LIO2 雷达定位**（`lio:=true ideal_odom:=false`）。`field.launch.py` 会**强制拦截**同时开启二者，避免争抢 TF。

---

<a id="l1-全向裁剪版-nav2-仿真"></a>
<a id="功能-1nav2-鼠标指点导航最常用"></a>

## 功能 1｜Nav2 鼠标指点导航（最常用）

- **干什么**：在红方 L1 台面上，用预配好的 RViz2 俯视图看地图、代价地图、矩形足迹和过滤点云，用鼠标 `2D Goal Pose` 点哪、车往哪开并自动停稳。
- **需要 3 个桌面终端**（依次启动，前一个就绪后再开下一个）：

### 终端 1：启动仿真场地 + `r2_mcu` + 理想定位
```bash
source ~/r2_sim_ws/scripts/activate_ros.sh
ros2 launch ~/r2_sim_ws/launch/field.launch.py mcu:=true lio:=false ideal_odom:=true
```
> 看到 Gazebo 窗口加载出比赛场地，且终端无报错即可继续（SSH 无桌面时末尾加 `headless:=true`）。

### 终端 2：启动全向裁剪版 Nav2（含 STVL 动态障碍层与点云切片）
```bash
source ~/r2_sim_ws/scripts/activate_ros.sh
ros2 launch r2_nav nav2.launch.py map:="$HOME/r2_sim_ws/maps/l1_map.yaml" use_stvl:=true
```
> 等待终端打印 **`Managed nodes are active`**（约 3 秒）表示 Nav2 就绪。默认按地图自动选速（`speed_profile:=auto`：**L1 / L2 台上 `0.5 m/s`**、**台下 `entry_map` `0.8 m/s`**），也可显式传 `speed_profile:=platform|ground|fast` 覆盖；若只想测纯静态地图、不加载点云，把 `use_stvl:=true` 改成 `use_stvl:=false`。

### 终端 3：放行导航模式并打开预配好的 RViz2
```bash
source ~/r2_sim_ws/scripts/activate_ros.sh
# 必须先切入 NAV 模式（r2_mcu 默认 STOP，不切的话车不会动）
ros2 service call /set_mode r2_msgs/srv/SetMode '{mode: 1}'
# 一键打开带全部图层的俯视图（无需手动 Add）
rviz2 -d "$(ros2 pkg prefix --share r2_nav)/config/nav2.rviz" --ros-args -p use_sim_time:=true
```

### 怎么操作与看结果
1. RViz2 打开后直接能看到：**黑白 L1 静态地图**（台沿与坡道口已涂黑封死）、**彩色局部代价地图**、**青色矩形车体足迹**、**橙色过滤点云**。
2. 点击顶部工具栏 **`2D Goal Pose`**，在**白色 L1 区域内**按住左键往目标车头方向拖一下松手：
   - RViz2 会画出**绿色全局路径**，青色车体框会沿路径平移/转向开往目标并停稳，同时 Gazebo 窗口里的 `0.65 × 0.65 m` 简化车体与顶部 MID-360 同步移动（车体为纯视觉结构，不参与碰撞也不挡雷达射线；如需退回裸 MID-360 方块，终端 1 追加 `chassis:=false`）。
3. **随时急停**：在任意加载了仿真环境的终端执行 `ros2 service call /set_mode r2_msgs/srv/SetMode '{mode: 0}'`，车会立刻清零速度停下。
4. **退出**：依次在终端 3、2、1 按 `Ctrl+C`。

---

<a id="功能-2nav2-一键自动验收测试"></a>

## 功能 2｜Nav2 一键自动验收测试

- **干什么**：不人工点鼠标，用脚本自动跑红方 L1 三组固定用例（① 北行转向到点、② 转东到 L1 内侧、③ 发车 `1.5 s` 后中途取消并验证实速归零），打印完整 JSON 验收结果。
- **需要 3 个终端**（纯验证可全在 SSH 无窗口执行）：

### 终端 1：启动仿真场地 + `r2_mcu` + 理想定位
```bash
source ~/r2_sim_ws/scripts/activate_ros.sh
ros2 launch ~/r2_sim_ws/launch/field.launch.py headless:=true mcu:=true lio:=false ideal_odom:=true
```

### 终端 2：启动全向裁剪版 Nav2
```bash
source ~/r2_sim_ws/scripts/activate_ros.sh
ros2 launch r2_nav nav2.launch.py map:="$HOME/r2_sim_ws/maps/l1_map.yaml" use_stvl:=true
```
> 等待打印 **`Managed nodes are active`**。

### 终端 3：执行一键自动验收脚本
```bash
source ~/r2_sim_ws/scripts/activate_ros.sh
python3 ~/r2_sim_ws/tools/nav_ab_smoke.py --cancel-sec 1.5
```

### 怎么看结果与退出
- 约 25 秒跑完，脚本自动切 `NAV`、跑完 3 组用例后自动切回 `STOP` 并输出 JSON：
  - `case_1`、`case_2` 应为 `"action_status": 4`（`SUCCEEDED`）、`"stopped_cleanly": true`、`err_xy_m < 0.05`；
  - `case_3` 应为 `"action_status": 5`（`CANCELED`）、`"stopped_cleanly": true`；
  - 末尾 `"final_stop_verified": true`。
- 退出：在终端 2、1 按 `Ctrl+C`。

---

<a id="mcu-通信与理想底盘"></a>
<a id="功能-3mcu-模式仲裁与手动遥控"></a>

## 功能 3｜MCU 模式仲裁与手动遥控

- **干什么**：**不启动 Nav2 和 LIO**，专门验证 `r2_mcu` 的 `STOP / NAV / ALIGN / MANUAL` 模式选择、速度限幅、0.25 s 超时停车、以及键盘直接开动理想底盘。
- **需要 2 个终端**：

### 终端 1：启动仿真场地 + `r2_mcu`（不开 LIO 和理想定位）
```bash
source ~/r2_sim_ws/scripts/activate_ros.sh
ros2 launch ~/r2_sim_ws/launch/field.launch.py mcu:=true lio:=false
```

### 终端 2：二选一进行控制测试

- **选项 A：测试 `NAV` 通道定向前进 + 超时自动停车**
  ```bash
  source ~/r2_sim_ws/scripts/activate_ros.sh
  ros2 service call /set_mode r2_msgs/srv/SetMode '{mode: 1}'
  ros2 topic pub -r 10 /cmd_vel_nav geometry_msgs/msg/Twist '{linear: {x: 0.18}}'
  ```
  > 按 `Ctrl+C` 停止发指令后，超过 0.25 s `r2_mcu` 会自动发零速让底盘停稳。

- **选项 B：用键盘走 `MANUAL` 通道全向遥控小车**
  ```bash
  source ~/r2_sim_ws/scripts/activate_ros.sh
  ros2 service call /set_mode r2_msgs/srv/SetMode '{mode: 3}'
  python3 ~/r2_sim_ws/tools/teleop.py --ros-args -r /sim/mid360/cmd_vel:=/cmd_vel_manual
  ```
  > 焦点留在终端 2：W/S 前后、A/D 横移、Q/E 转向、空格停车、X 退出。

### 如何核对实速反馈
另开一个终端（先 `source ~/r2_sim_ws/scripts/activate_ros.sh`）：
```bash
# 查看 Gazebo 反馈的底盘真实平面速度（m/s、rad/s）
ros2 topic echo /sim/chassis/odom --field twist.twist
# 查看 r2_mcu 当前控制模式与已受理速度
ros2 topic echo /mcu_state --once
```
> 说明：前进（`+X`）、左移（`+Y`）单位 m/s，逆时针转向（`+Z`）单位 rad/s；机构抓放走模拟 `McuAction`，`block_detected_valid` 恒为 `false`。退出在终端 2、1 按 `Ctrl+C`。

---

<a id="功能-4手动扫图与-fast-lio2-定位误差测试"></a>

## 功能 4｜手动扫图与 FAST-LIO2 定位误差测试

- **干什么**：**不启动 `r2_mcu` 和 Nav2**，用键盘直接推动虚拟 MID-360 扫描比赛场地，运行 FAST-LIO2 实时建图、对照 Gazebo 真值看定位误差，最后保存三维 `.pcd` 点云图。
- **需要 3 个必需终端 + 1 个可选可视化终端**：

### 终端 1：启动场地、虚拟 MID-360 与 FAST-LIO2
```bash
source ~/r2_sim_ws/scripts/activate_ros.sh
ros2 launch ~/r2_sim_ws/launch/field.launch.py
```
> 默认即 `lio:=true mcu:=false ideal_odom:=false`，默认出生在红方 L1 `(-2.2, 0.5)`、雷达光心高出 L1 台面 `0.60 m`（场地绝对 `Z = 1.20 m`）。只看原始雷达不跑 FAST-LIO2 可加 `lio:=false`。

### 终端 2：实时打印 FAST-LIO2 相对真值的误差
```bash
source ~/r2_sim_ws/scripts/activate_ros.sh
python3 ~/r2_sim_ws/tools/lio_error.py
```
> 移动前先启动，第一对有效位姿用于对齐起点与航向，随后每秒打印 `XY / Z / Yaw / 3D RMSE / N`。

### 终端 3：键盘控制虚拟雷达移动
```bash
source ~/r2_sim_ws/scripts/activate_ros.sh
python3 ~/r2_sim_ws/tools/teleop.py
```
> 焦点留在终端 3：W/S 前后、A/D 左右、Q/E 转向、空格停车、X 退出（松键约 0.28 s 自动停）。

### 终端 4（可选）：在 RViz2 查看 FAST-LIO2 点云与累计地图
```bash
source ~/r2_sim_ws/scripts/activate_ros.sh
rviz2 -d "$(ros2 pkg prefix --share fast_lio)/rviz/fastlio.rviz" --ros-args -p use_sim_time:=true
```
> 若手动选显示项：`Fixed Frame` 为 `camera_init`，`/cloud_registered` 为当前帧，`/Laser_map` 为累计地图。

### 扫完保存 `.pcd` 点云并退出
1. 先按空格把雷达停稳，在任意已加载仿真环境的终端执行：
   ```bash
   ros2 service call /map_save std_srvs/srv/Trigger '{}'
   ```
2. 看到返回 `success=True` 后，按终端 1 启动时打印的路径在 `~/robot_data/sim/maps/` 确认新生成的 `.pcd` 文件。
3. 退出：终端 3 按 `X`，其余终端按 `Ctrl+C`。

---

<a id="常用操作切换层重建地图与排障"></a>

## 五、常用操作：换层起测、地图说明与排障速查

### 1. 更换出生位置与测试层（适用于功能 1～4 的终端 1）

雷达光心默认位于本次轮下水平行驶面上方 **`0.60 m`**，换层时同时传该层的平面坐标和 `surface_z`（绝对高度仍可用 `spawn_z` 覆盖）：

| 目标层 | 终端 1 追加参数 | 对应雷达光心场地 Z | 功能 1/2 终端 2 配套地图 |
| --- | --- | :---: | --- |
| **红方 L1（默认）** | 无需追加（默认 `-2.2, 0.5, surface_z:=0.60`） | `1.20 m` | `maps/l1_map.yaml` |
| **红方 L1 窄口专项测试** | 无需追加（或出生在传递区附近） | `1.20 m` | `maps/l1_transfer_test_map.yaml` |
| **红方 L2（3×3 m）** | `spawn_x:=-0.8 spawn_y:=-0.8 surface_z:=0.90` | `1.50 m` | `maps/l2_map.yaml` |
| **地面区（仅扫图/调试）** | `spawn_x:=-4.4 spawn_y:=-4.4 surface_z:=0` | `0.60 m` | `maps/entry_map.yaml`（爬坡待带重力 3D 模型） |

### 2. 四张二维地图有什么区别 & 怎么重新生成

| 地图文件 | 适用场景 | 边界处理 |
| --- | --- | --- |
| `maps/l1_map.yaml` | **L1 正式巡航（默认）** | 台沿内缩涂黑 + **坡道/传递区口彻底封死**（满足规则上台后不回地面） |
| `maps/l1_transfer_test_map.yaml` | L1 过 `1.00 m` 窄口专项测试 | 打通红/蓝方 `1.00 m` 传递区开口，用于测矩形足迹过窄口 |
| `maps/l2_map.yaml` | L2 台面巡航 | 仅 `3×3 m` 顶面空闲，四周悬崖与中央圆柱 `(0,0)` 涂黑 |
| `maps/entry_map.yaml` | 地面进场地图（预留） | 地面→坡道→传递区→L1 打通，坡道外悬崖与南侧楼梯涂黑 |

修改 `worlds/nvwa_v3.sdf` 后，运行下面一条命令即可重新生成全套 `600×600 px @ 0.02 m/px` 地图与 `maps/waypoints.yaml`（自带逐厘米连通性与封口自检）：

```bash
source ~/r2_sim_ws/scripts/activate_ros.sh
python3 ~/r2_sim_ws/tools/gen_2d_maps.py
```

### 3. 运行中常用快捷指令（功能 1 / 功能 2 运行期间）

```bash
# 切模式：0=STOP(急停)  1=NAV(导航)  2=ALIGN(精对位)  3=MANUAL(手动)
ros2 service call /set_mode r2_msgs/srv/SetMode '{mode: 1}'

# 运行中动态切换地图（例如换到 L2）并清空代价地图残影
ros2 service call /map_server/load_map nav2_msgs/srv/LoadMap "{map_url: '$HOME/r2_sim_ws/maps/l2_map.yaml'}"
ros2 service call /global_costmap/clear_entirely_global_costmap nav2_msgs/srv/ClearEntireCostmap '{}'
ros2 service call /local_costmap/clear_entirely_local_costmap nav2_msgs/srv/ClearEntireCostmap '{}'

# 开关前方 350 mm 抱石 Self-CropBox 点云自裁盒（use_stvl:=true 时有效）
ros2 param set /cloud_filter carrying_block true
```

### 4. 高频报错排障表

| 现象 | 常见原因 | 立刻怎么修 |
| --- | --- | --- |
| **RViz2 点了 `2D Goal Pose`，绿线画出来了但车不动** | 忘了把 `r2_mcu` 从默认 `STOP (0)` 切到 `NAV (1)` | 运行 `ros2 service call /set_mode r2_msgs/srv/SetMode '{mode: 1}'`，再发一次目标 |
| **RViz2 里 `Map` 报红字 `Empty topic name` 或 `No map received`** | 没用预设 `nav2.rviz`，手动新建的 `Map` 没填话题或 QoS 不匹配 | 改用 `rviz2 -d "$(ros2 pkg prefix --share r2_nav)/config/nav2.rviz" --ros-args -p use_sim_time:=true`；或手动把 `Topic` 填 `/map`、展开后 `Durability Policy` 改 `Transient Local` |
| **启动 `field.launch.py` 立刻报错“禁止同时启用 lio 与 ideal_odom”** | 把功能 1/2 和功能 4 的参数混传了 | 跑 Nav2 理想定位用 `lio:=false ideal_odom:=true`；跑 FAST-LIO2 扫图用 `lio:=true ideal_odom:=false` |
| **其他终端看不到任何话题或误差不刷新** | 新终端忘了先 `source` 仿真脚本，导致 `ROS_DOMAIN_ID` 不是 `87` | 先检查 `echo $ROS_DOMAIN_ID`，未显示 `87` 则执行 `source ~/r2_sim_ws/scripts/activate_ros.sh` |
| **需要确认仿真数据流是否活着** | 排查时钟、雷达与定位话题 | `ros2 topic list -t --no-daemon`、`ros2 topic echo /clock --once`、`ros2 topic echo /odom --once`（功能 4 查 `/Odometry` 与 `/sim/ground_truth/odometry`） |

---

# 附录：目录结构、技术原理与历史验证记录

## 附录 A：文件与构建位置

上位机运行目录为 `/home/rc/r2_sim_ws`，本机 Windows 源码副本位于 `D:\codex_workspace\rc\tasks\simulation_environment_setup\r2_sim_ws`。

| 相对路径 | 职责 |
| --- | --- |
| [`worlds/nvwa_v3.sdf`](worlds/nvwa_v3.sdf) | 女娲补天竞技赛 V3 固定几何与地面标识（原点在场地中心，X 东、Y 北、Z 上） |
| [`models/mid360.sdf`](models/mid360.sdf) | 无重力平面理想底盘刚体（默认带 `0.65 × 0.65 m` 纯视觉简化车体与车头指示，可由 `chassis:=false` 隐藏）、内置 200 Hz IMU、速度控制/里程计与 MID-360 扫描插件 |
| [`config/field_bridge.yaml`](config/field_bridge.yaml) | Gazebo ↔ ROS 2 话题桥接（`/clock`、`/livox/imu`、速度、`/sim/chassis/odom`） |
| [`config/mid360_fastlio.yaml`](config/mid360_fastlio.yaml) | 功能 4 中 FAST-LIO2 的话题、点云滤波与零外参配置 |
| [`launch/field.launch.py`](launch/field.launch.py) | 统一仿真启动入口（按参数切换功能 1/2/3/4，校验域 `87` 并拦截实机域 `81`） |
| [`scripts/activate_ros.sh`](scripts/activate_ros.sh) / [`scripts/build_ros.sh`](scripts/build_ros.sh) | 一键加载仿真运行环境 / 隔离构建 `livox_mid360_gz_sim` 插件 |
| [`tools/gen_2d_maps.py`](tools/gen_2d_maps.py) / `maps/` | 从 `nvwa_v3.sdf` 导出四张 2D 占据图与 `waypoints.yaml` |
| [`tools/sim_ideal_odom.py`](tools/sim_ideal_odom.py) / [`tools/nav_ab_smoke.py`](tools/nav_ab_smoke.py) | 阶段 1 理想定位 TF/`/odom` 适配与红方 L1 Nav2 一键验收脚本 |
| [`tools/teleop.py`](tools/teleop.py) / [`tools/lio_error.py`](tools/lio_error.py) | 终端键盘控制与 FAST-LIO2 相对真值的实时误差显示 |
| [`tools/mount_height.py`](tools/mount_height.py) | 本机离线 Open3D 射线试验脚本（评估雷达安装高度、前倾角与盖板遮挡） |

上位机 MID-360 扫描插件构建于 `~/r2_sim_ws/install/`（重编命令：`bash ~/r2_sim_ws/scripts/build_ros.sh --packages-select livox_mid360_gz_sim`）；FAST-LIO2 独立构建于 `~/lio_ws/install/`；`r2_nav` / `r2_mcu` 等业务包构建于 `~/r2_ws/install/`（重编命令：`bash ~/r2_ws/scripts/build_ros.sh`）。点云地图和验收记录统一存放在 `~/robot_data/sim/`。

本机安装高度离线试验说明见 [安装高度评估](../../../hardware.md#mid-360-安装高度与车体三维裁切2026-12-01) 与 [15°、20° 高度对照](../../../hardware.md#mid360-pitch-height)。

## 附录 B：MID-360 仿真插件与技术原理

1. **非重复扫描模拟**：使用固定版本 [`livox_mid360_gz_sim`](https://github.com/jongbob1918/livox_mid360_gz_sim_ros2/tree/f098433a5d662041392d45dee75df1a6b05c74b9)（`f098433a5d662041392d45dee75df1a6b05c74b9`），按 `mid360-real-centr.csv`（800,000 条射线图案）以 10 Hz、每帧隔点采 10,000 条射线，在扫描区间内插值位姿并与 SDF 的 box/plane 碰撞体求交（圆柱基座用六个交叉方盒近似），直接发布 `livox_ros_driver2/msg/CustomMsg`（`/livox/lidar`）、`PointCloud2`（`/livox/lidar/points`）和真值 `/sim/ground_truth/odometry`。
2. **速度与定位数据流**：
   - **功能 1 / 2（Nav2 理想定位）**：`controller_server → /cmd_vel_nav_raw → velocity_smoother → /cmd_vel_nav → r2_mcu → /sim/chassis/cmd_vel → Gazebo`；反馈由 `/sim/chassis/odom → sim_ideal_odom.py → /odom + TF (map→odom→base_link→mid360_link/base_footprint)` 闭环。
   - **功能 4（FAST-LIO2 扫图）**：`teleop.py → /sim/mid360/cmd_vel → Gazebo`；FAST-LIO2（`FAST_LIO_ROS2` 固定提交 [`2fffc570`](https://github.com/Ericsii/FAST_LIO_ROS2/tree/2fffc570a25d0df172720bac034fbdb6a13d2162)）消费 `/livox/lidar` 与 `/livox/imu` 发布 `/Odometry`，`lio_error.py` 独立对齐 `/sim/ground_truth/odometry` 计算 `XY / Z / Yaw / 3D RMSE`。
   - 单独检查虚拟雷达频率（功能 4 加 `lio:=false` 后执行）：`ros2 topic type /livox/lidar`、`ros2 topic hz /livox/lidar`。

<a id="上位机3-验证记录"></a>

## 附录 C：上位机3 历史验证记录

- **2026-12-05｜功能 1 / 2（L1 全向裁剪版 Nav2 + STVL 理想定位基线）**：上位机3 域 `87` 零升级新装 `ros-humble-navigation2 1.1.20`、`ros-humble-nav2-bringup 1.1.20`、`ros-humble-spatio-temporal-voxel-layer 2.3.4`（85 包）。`use_stvl:=true` 终验：`nav_ab_smoke.py` 三组用例全过（北行 `10.38 s / 4.74 cm / 4.46°`、转东 `8.52 s / 4.90 cm / 4.45°`、中途取消 `0.36 s` 内返回 `CANCELED` 且实速归零），零配置告警、零残留进程。详见 [2026-12-05-nav2-sim-l1.json](../../r2_workspace/qa/2026-12-05-nav2-sim-l1.json) 与 `/home/rc/robot_data/sim/records/nav2-l1-ideal-final-20261205.json`。
- **2026-12-02｜功能 3（MCU 与理想底盘速度闭环）**：前进 `0.18 m/s`、横移 `0.12 m/s`、转向 `0.40 rad/s` 均在 `/sim/chassis/odom` 复现，模式切换清零、命令超时停车、机构 Action 锁 `STOP` 及 L1/L2/地面按 `surface_z + 0.60 m` 出生通过。详见 [2026-12-02-mcu-sim.json](../../r2_workspace/qa/2026-12-02-mcu-sim.json)。
- **2026-11-24｜功能 4（国赛场地虚拟 MID-360 与 FAST-LIO2 手动扫图）**：场景与模型通过 `ign sdf -k`，桌面/无窗口及键盘控制均通过。默认水平 `spawn_z=1.2 m` 短测首帧 10,000 射线得 110 个非零回波，126 个对齐样本累计 3D RMSE `0.323 m`（单次水平误差峰 `0.613 m`）。留存点云 `/home/rc/robot_data/sim/maps/nvwa-v3-20261123-230507-062826.pcd`（1905 点）及日志 `/home/rc/robot_data/sim/records/nvwa-v3-aligned-errors-20261123-230525.log`。
