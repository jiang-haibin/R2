# r2_nav — R2 舵轮全向裁剪版 Nav2 使用说明

面向 R2 舵轮全向底盘的 L1 / L2 纯水平面粗导航包（ROS 2 Humble / Nav2 `1.1.20` + STVL `2.3.4`）。仿真与实车共用同一套配置、行为树和点云预处理节点。

> **职责边界**：仅负责台面水平巡航到目标前 `35–50 cm` 接近位（`MODE_NAV`）。不处理 L1 ↔ L2 的 `300 mm` 竖直高差跨台（走 `McuAction` 锁 `STOP` 下位机闭环），也不处理末端厘米级对位（走 `align_node` `MODE_ALIGN`）。

## 1. 与官方原装 Nav2 的 5 处关键区别

1. **无 AMCL**：`nav2.launch.py` 仅单启 `map_server` + 生命周期管理，由外部定位（仿真默认冻结先验图 `Prior-Map FAST-LIO2` / 对照 `sim_ideal_odom` / 实车 `lio_bringup`）单发布 `map → odom → base_link`。
2. **极简行为树删 `BackUp` / `Spin`**：加载 `config/bt_navigate_simple.xml`，彻底禁止遇阻向车尾雷达盲区倒车或原地自旋；遇阻直接失败上报交 `r2_task` 切 `MODE_STOP`。
3. **动态矩形 `footprint`**：禁用圆形 `robot_radius`，改用矩形多边形（当前暂按 `0.65 × 0.65 m` 外廓 + `0.02 m` padding，机械出图后按实测替换）与 `allow_unknown: false` 防越台沿。
4. **STVL 时间衰减消鬼影**：高台四周无远墙，开 `use_stvl:=true` 时局部层改用 `SpatioTemporalVoxelLayer`（`voxel_decay: 0.8 s`、`clearing: false`），配合 `cloud_filter` 在 `base_footprint` 截 `z_rel ∈ [0.08, 1.20] m` 并执行包络盒过滤剔除车体与右侧抱石点（保留车外交接区与已建石塔）。
5. **舵轮全向 DWB 分档限速 + 错开 `/cmd_vel_nav` 撞名**：启用全向横移 `vy`，支持 `speed_profile:=auto` 按地图自动分档（台上 `L1`/`L2` 默认 `±0.50 m/s, 1.10 rad/s`，台下 `ground` 自动升至 `±0.80 m/s, 1.50 rad/s`，高速测试 `fast` `±1.20 m/s, 2.20 rad/s`，上限与 `r2_mcu/config/mcu.yaml` 对齐）；重映射为 `controller_server → /cmd_vel_nav_raw → velocity_smoother → /cmd_vel_nav → r2_mcu`。

## 2. 构建与启动

构建（`build_ros.sh` 已自动检测并包含 `r2_nav`）：

```bash
bash ~/r2_ws/scripts/build_ros.sh
```

仿真域 `87` 启动（前置环境已收敛进 `activate_ros.sh`）：

```bash
source ~/r2_sim_ws/scripts/activate_ros.sh
ros2 launch r2_nav nav2.launch.py \
  map:="$HOME/r2_sim_ws/maps/L1.yaml" \
  use_sim_time:=true \
  use_stvl:=true
```

### 启动参数一览

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `map` | `~/r2_sim_ws/maps/L1.yaml` | 二维占据图 YAML 路径（找不到会直接报错退出） |
| `params_file` | `<r2_nav>/config/nav2_l1.yaml` | 裁剪版主参数文件 |
| `use_sim_time` | `true` | 仿真用 `true`，上实车改为 `false` |
| `use_stvl` | `false` | 设为 `true` 叠加 `nav2_stvl_override.yaml` 并拉起 `cloud_filter` |
| `speed_profile` | `auto` | 速度档位：`auto`（`ground.yaml` 用 `0.80 m/s`，台上用 `0.50 m/s`）/ `platform` / `ground` / `fast`（`1.20 m/s`） |
| `lidar_points_topic` | `/livox/lidar/points` | `cloud_filter` 订阅的输入 `PointCloud2` 话题 |
| `carrying_block` | `false` | 是否默认开启右侧（`-Y`）`350 mm` 抱石包络盒 |
| `autostart` | `true` | 是否由 `lifecycle_manager_navigation` 自动配置并激活全部 5 个节点 |
| `lifecycle_delay_sec` | `1.5` | 生命周期管理器延迟激活秒数（避免与前置节点启动竞态） |

## 3. 常用运行操作

```bash
# 1. 允许导航速度通过 r2_mcu（默认 STOP 会丢弃 /cmd_vel_nav）
ros2 service call /set_mode r2_msgs/srv/SetMode '{mode: 1}'

# 2. 紧急停止（立即清零发往底盘的速度）
ros2 service call /set_mode r2_msgs/srv/SetMode '{mode: 0}'

# 3. 换层或进入 L1 落稳后：动态切图并清空代价地图残影
ros2 service call /map_server/load_map nav2_msgs/srv/LoadMap "{map_url: '$HOME/r2_sim_ws/maps/L2.yaml'}"
ros2 service call /global_costmap/clear_entirely_global_costmap nav2_msgs/srv/ClearEntireCostmap '{}'
ros2 service call /local_costmap/clear_entirely_local_costmap nav2_msgs/srv/ClearEntireCostmap '{}'

# 4. 运行中动态切换空爪 / 抱石点云包络盒（use_stvl:=true 时有效；先调 block_box 再开 carrying_block）
ros2 param set /cloud_filter block_box "[-0.25, 0.25, -0.73, -0.23, 0.03, 0.88]"
ros2 param set /cloud_filter carrying_block true
ros2 param set /cloud_filter carrying_block false
```

## 4. 离线自检与常见问题排查

- **离线单测（无需启动 ROS/Gazebo）**：
  ```bash
  python3 ~/r2_ws/src/r2_nav/test/test_nav_core.py
  ```
- **发了目标点（或 RViz 点了 `2D Goal Pose`），全局路径出来了但车不动**：
  1. 先查 `ros2 topic echo /mcu_state --once`，确认 `control_mode` 是否为 `1 (NAV)`（默认 `0 = STOP` 会丢弃 `/cmd_vel_nav`）；
  2. 查 `ros2 topic hz /cmd_vel_nav` 与 `ros2 topic echo /odom --once`，确认 `/odom` 有持续更新且 `twist` 非全零。
- **规划报失败或贴边不走**：确认目标点落在地图白色安全区内（台沿内缩黑带与 L2 台面在 `L1.yaml` 中均为禁行区，且 `allow_unknown: false` 禁止穿越未知区）。
- **切入 LIO 传感器定位前**：必须关闭 `ideal_odom:=true`（`field.launch.py` 已强制拦截同开），并在 `lio_bringup` 补齐 `odom → base_link` 与非零 `/odom.twist`。

## 5. 交互式原理图解（离线浏览器直接打开）

- [`docs/interactive/dependency_dag.html`](../../../docs/interactive/dependency_dag.html)：R2 扫图 → 定位 → Nav2 → `r2_mcu` 节点与话题/TF 依赖拓扑图（点击节点高亮上下游前驱与后继）。
- [`docs/interactive/nav_sandbox.html`](../../../docs/interactive/nav_sandbox.html)：全流程多坐标系交互沙盒（四幕演示赛前扫图对齐 `map`、启动与 TF 建立、Nav2 导航发速、动态漂移与重定位拉回；支持切换 `map`/`odom`/`base_link`/`mid360` 网格与实时观察车体坐标、速度指令）。
