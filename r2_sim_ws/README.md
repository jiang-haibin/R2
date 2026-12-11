# R2 仿真工作空间使用手册（`r2_sim_ws`）

运行环境：**上位机3**（Ubuntu 22.04 + ROS 2 Humble + Gazebo Fortress），目录 `/home/rc/r2_sim_ws`。

> **使用前先记住 2 条规则：**
> 1. **每个新开终端的第一条命令固定都是**：`source ~/r2_sim_ws/scripts/activate_ros.sh`（自动加载 Humble、Livox、LIO、`r2_ws`、`r2_sim_ws` 并锁死仿真域 `ROS_DOMAIN_ID=87`；运行下面**一键全流程脚本**时脚本会自动加载，无需手动 `source`）。
> 2. **同一时间只运行下面 1 个功能！** 切换功能前，先在旧终端里按 `Ctrl+C` 把上一次的 Gazebo 和所有节点全关停。

### 一键体验（3D 四舵轮真车 + FAST-LIO2 与先验 `.pcd` 闭环重定位：启动区 → 侧爬西坡 → 红方 L1 转一圈）

打开上位机任意**1 个新桌面终端**直接粘贴运行（自动拉起 Gazebo + FAST-LIO2 + 先验 `nvwa_v3_field.pcd` 动态 `map→odom` 闭环重定位 + RViz2 点云导航视图 + Nav2，**无理想定位**、无需手动 `source`）：

```bash
# 桌面默认版（开 Gazebo + 3D 点云 RViz2，FAST-LIO2 + 先验 .pcd 闭环重定位，侧爬上坡并环巡红方 L1）
bash ~/r2_sim_ws/scripts/run_l1_full_demo.sh

# 跑完后保留 Gazebo/RViz2 3D 点云画面自由旋转查看，按回车再关闭
bash ~/r2_sim_ws/scripts/run_l1_full_demo.sh --keep-open

# 切换任意自定义/预设 YAML 任务（例如上坡抓石到公共建造区搭建、30s快速验证、两圈压测）
bash ~/r2_sim_ws/scripts/run_l1_full_demo.sh --mission ~/r2_sim_ws/config/missions/l1_pickup_to_shared_build.yaml --keep-open
bash ~/r2_sim_ws/scripts/run_l1_full_demo.sh --mission ~/r2_sim_ws/config/missions/l1_quick_patrol.yaml --keep-open
bash ~/r2_sim_ws/scripts/run_l1_full_demo.sh --mission ~/r2_sim_ws/config/missions/l1_2laps_stress.yaml --keep-open
```

> **可视化编辑仿真任务与参数（支持指定目录一键直写 + 最近导出/导入）**：在上位机终端运行 `bash ~/r2_sim_ws/scripts/open_mission_editor.sh`（自动拉起 `http://127.0.0.1:8788` 本机工作台并打开浏览器，可直接一键导出到 `~/r2_sim_ws/config/missions/` 或任意指定目录，也可直接从目录与最近记录一键导入；仅看静态离线版亦可双击桌面 `sim_mission_editor.html`）。更多开关（`--no-rviz`、`--mid-hold 2.0`、`--headless`、`--open-loop-lio`、`--ideal-odom`、`--front-climb`）见下方 [功能 5](#功能-53d-重力爬坡与红方-l1-一键全流程)。

---

## 一、先选你要做什么（5 个独立功能总表）

| 功能 | 一句话说明 | 需要开几个终端 | 底层组合 | 直达 |
| --- | --- | :---: | --- | --- |
| **功能 1｜Nav2 鼠标指点导航** | 在 RViz2 里点地图，车自动避障开过去停稳（**日常调试最常用**） | 3 | Gazebo + `r2_mcu` + 理想定位 + `r2_nav` + RViz2 | [前往功能 1](#功能-1nav2-鼠标指点导航最常用) |
| **功能 2｜Nav2 一键自动验收** | 不点鼠标，自动跑直行、转向、中途取消停车并出 JSON 报告 | 3 | Gazebo + `r2_mcu` + 理想定位 + `r2_nav` + 验收脚本 | [前往功能 2](#功能-2nav2-一键自动验收测试) |
| **功能 3｜MCU 模式仲裁与手动遥控** | 不开 Nav2，测 `STOP/NAV/ALIGN/MANUAL` 切模式、键盘开车、超时停车 | 2 | Gazebo + `r2_mcu` + 手动发速/键盘 | [前往功能 3](#功能-3mcu-模式仲裁与手动遥控) |
| **功能 4｜手动扫图与 FAST-LIO2 建图** | 不开 MCU/Nav2，键盘移动虚拟 MID-360，看 FAST-LIO2 误差并存 `.pcd` | 3～4 | Gazebo + FAST-LIO2 + 误差工具 + 键盘 | [前往功能 4](#功能-4手动扫图与-fast-lio2-定位误差测试) |
| **功能 5｜先验 `.pcd` 闭环重定位 3D 侧爬与 L1 全流程一键演示** | **1 条命令**，FAST-LIO2 + 先验 `.pcd` 动态纠偏 + 四舵轮侧爬西坡 + 红方 L1 环巡（RViz2 看 3D 点云） | **1** | `r2_real_3d`（四舵轮）+ **FAST-LIO2** + **`pcd_localizer`** + `r2_nav` + 3D 点云 RViz2 | [前往功能 5](#功能-53d-重力爬坡与红方-l1-一键全流程) |

> **关键区别**：功能 1、2 用的是**理想定位**（`ideal_odom:=true lio:=false`，独立测试 Nav2）；功能 4、5 用的是 **FAST-LIO2 雷达点云定位**（`lio:=true ideal_odom:=false`，功能 5 默认同时开启 `lio_odom_bridge:=true prior_pcd_reloc:=true` 形成“FAST-LIO2 连续里程计 + 先验 `nvwa_v3_field.pcd` 动态 `map→odom` 重定位”闭环）。`field.launch.py` 会**强制拦截**同时开启理想定位与 LIO，避免争抢 TF。
>
> **真车 STL 与 3D 四舵轮爬坡模型切换（2026-12-09 新增，12-10 升级四舵轮）**：在功能 1～4 的终端 1 命令末尾加上 `robot_model:=r2_real`（无重力平面）或 `robot_model:=r2_real_3d`（带重力 + 简化四舵轮全向驱动 + 真实轮位与弹性后万向轮碰撞），即可切换到真实 SolidWorks 分色车体（干净无机构边为 `+X`、右夹爪 `-Y`、左机械臂 `+Y`、后万向轮 `-X`，默认雷达在干净边横梁 `x=+0.275 m`、高度 `lidar_height:=0.40`、外倾 `lidar_pitch_deg:=15.0`，大臂折叠 `arm_folded:=true`）：
> - 切换 **40 cm / 15°** 方案：`robot_model:=r2_real lidar_height:=0.40 lidar_pitch_deg:=15.0`
> - 切换 **45 cm / 15°** 方案：`robot_model:=r2_real lidar_height:=0.45 lidar_pitch_deg:=15.0`
> - 附加工况开关：`arm_folded:=false`（大臂斜伸作业态）、`with_block:=true`（右侧夹爪显示 `350 mm` 抱持地石）、`caster_collision:=true|false`（仅 `r2_real_3d` 有效，开关车尾万向轮碰撞）。
> - 要直接演示 3D 重力爬坡与红方 L1 全流程，请直接使用 [功能 5](#功能-53d-重力爬坡与红方-l1-一键全流程)。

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
# 若要对比向车头前倾建图，追加 lidar_pitch_deg:=10|15|20（默认 0.0 为平摆）
ros2 launch ~/r2_sim_ws/launch/field.launch.py lidar_pitch_deg:=20.0
```
> 默认即 `lio:=true mcu:=false ideal_odom:=false lidar_pitch_deg:=0.0`，默认出生在红方 L1 `(-2.2, 0.5)`、雷达光心高出 L1 台面 `0.60 m`（场地绝对 `Z = 1.20 m`）。只看原始雷达不跑 FAST-LIO2 可加 `lio:=false`；需要固定 `.pcd` 保存路径可加 `map_save_path:=...`。

### 终端 2：实时打印 FAST-LIO2 相对真值的误差
```bash
source ~/r2_sim_ws/scripts/activate_ros.sh
# 平摆用无参数；测试前倾角时传入相同 --pitch-deg，以做 SE(3) 对齐并旋回世界水平系分解误差
python3 ~/r2_sim_ws/tools/lio_error.py --pitch-deg 0
```
> 移动前先启动，第一对有效位姿用于对齐起点与航向，随后每秒打印 `XY / Z / Yaw / Rot3D / 3D RMSE / N`。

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

### 扫完保存 `.pcd` 点云、退出与一键回看
1. 先按空格把雷达停稳，在任意已加载仿真环境的终端执行：
   ```bash
   ros2 service call /map_save std_srvs/srv/Trigger '{}'
   ```
2. 看到返回 `success=True` 后，按终端 1 启动时打印的路径在 `~/robot_data/sim/maps/` 确认新生成的 `.pcd` 文件。
3. 退出：终端 3 按 `X`，其余终端按 `Ctrl+C`。
4. **一键用 RViz2 回看已保存的 `.pcd`（自动选最新文件并按倾角摆平到 `map` 水平系）**：
   ```bash
   source ~/r2_sim_ws/scripts/activate_ros.sh
   python3 ~/r2_sim_ws/tools/view_pcd.py
   # 如需指定文件或手动指定倾角：
   python3 ~/r2_sim_ws/tools/view_pcd.py ~/robot_data/sim/maps/<文件名>.pcd --pitch-deg 20
   # 查看由 nvwa_v3.sdf 直出的标准场地先验点云图（已在 map 系，原点与倾角传 0）：
   python3 ~/r2_sim_ws/tools/view_pcd.py ~/r2_sim_ws/maps/nvwa_v3_field.pcd --pitch-deg 0 --spawn-x 0 --spawn-y 0 --lidar-z 0
   ```
   > 关闭 RViz2 窗口即自动清理后台节点。若扫图出生点不在默认的红方 L1 `(-2.2, 0.5, 1.20)`，可追加 `--spawn-x ... --spawn-y ... --lidar-z ...`。

---

<a id="功能-53d-重力爬坡与红方-l1-一键全流程"></a>

## 功能 5｜3D 重力爬坡与红方 L1 一键全流程

- **干什么**：使用带重力与简化四舵轮全向驱动的真车 3D 模型 `r2_real_3d`，**彻底关闭理想定位，全程由 FAST-LIO2 连续里程计（`odom→base_link`）+ 先验 `nvwa_v3_field.pcd` 在线退化感知 Point-to-Plane ICP 重定位（动态 `map→odom` 纠偏，`/localization/odom`）闭环驱动**，并在 RViz2 中同屏呈现浅青灰先验场地骨架（`/prior_pcd_map`）、3D 高度彩虹地图（`/Laser_map`）与亮橙色实时雷达扫描（`/cloud_registered`）：
  **红方启动区 `(-4.35, -5.15)` 直线离框 → 地面 `entry_map` Nav2 绕行西走廊至西坡底并转向 `yaw=0°`（雷达 `+X` 朝东盯赛场中心 L1/L2） → `MODE_ALIGN` 锁 `yaw=0°` 四舵轮侧爬 `9.73°` 西坡至传递区 → 传递区直接正向直开过 `1.00 m` 开口入 L1 观察位 → 自动切封口 `l1_map` + 清代价地图 + 限速降至 `0.50 m/s` → 红方 L1 全域 9 点环巡回观察位（不上 L2）**。

### 方式 A：单终端一键运行全流程（推荐）

打开上位机任意 **1 个新终端**直接执行（脚本内部会自动 `source ~/r2_sim_ws/scripts/activate_ros.sh`，并自带 FastDDS 生命周期丢包自动重试保护与主流程日志留存，无需手工先 `source`）：

```bash
# 1. 桌面默认模式：打开 Gazebo + 3D 点云 RViz2（sim_lio_nav.rviz），FAST-LIO2 + 先验 .pcd 闭环重定位跑完全程
bash ~/r2_sim_ws/scripts/run_l1_full_demo.sh

# 2. 跑完不自动关窗（推荐观察先验 .pcd 与实时点云贴合及最终车体位姿）：结束后按回车再关闭
bash ~/r2_sim_ws/scripts/run_l1_full_demo.sh --keep-open

# 3. 仅开 Gazebo 窗口，不开 RViz2（更省显存/CPU）
bash ~/r2_sim_ws/scripts/run_l1_full_demo.sh --no-rviz --keep-open

# 4. 在 9.73° 斜坡中段切 STOP 驻停 2 秒，演示重力下不溜坡后再继续侧爬
bash ~/r2_sim_ws/scripts/run_l1_full_demo.sh --mid-hold 2.0 --keep-open

# 5. SSH 无桌面自动验收：无窗口跑完全程并打印完整 JSON 报告（含逐点真值误差审计与先验重定位统计）
bash ~/r2_sim_ws/scripts/run_l1_full_demo.sh --headless

# 6. 可选对照开关：关闭先验 .pcd 匹配改跑开环 FAST-LIO2 / 切回理想定位 / 改用干净边正爬 (yaw=-90°)
bash ~/r2_sim_ws/scripts/run_l1_full_demo.sh --open-loop-lio --keep-open
bash ~/r2_sim_ws/scripts/run_l1_full_demo.sh --ideal-odom --keep-open
bash ~/r2_sim_ws/scripts/run_l1_full_demo.sh --front-climb --keep-open
```

### 怎么看过程与结果
1. 启动后等待 FAST-LIO2 完成 IMU 初始化、先验 `nvwa_v3_field.pcd` 索引就绪（约 5 秒）及 Nav2 激活，随后打开 3D 视角的 `sim_lio_nav.rviz`：可实时看到**浅青灰半透明先验点云地图 `/prior_pcd_map`**、**亮橙色 `/cloud_registered` 实时扫描**严丝合缝贴合其上，以及 `/Laser_map`、蓝线 `/path`、二维 `/map`、代价地图、绿色全局路径与青色车体足迹（按住鼠标左键可自由旋转 3D 视角）。
2. 车体先从红方启动区直线北移离框，经 `entry_map` Nav2 绕西走廊到达西坡底 `(-3.50, 3.30)` 后转向 **`yaw=0°`（雷达朝东直视 L1/L2）**；随后四舵轮全转向南侧爬上 `9.73°` 西坡（横偏 `1.8 cm`、抵传递区真值误差 `4.56 cm / 0.35°`），停稳后正向直开入红方 L1 观察位（真值误差 `2.19 cm / Z +0.18 cm / 0.17°`）。
3. 进 L1 后，RViz2 里的二维地图**自动由 `entry_map` 刷新为封死坡道口的 `l1_map`**，限速降回 `0.50 m/s`，沿西/北/南三条走廊正中线（`x=-2.25`、`y=±2.25`）并采用斜望赛场核心的主动感知航向依次走完红方 L1 9 个航点并回到观察位停稳。
4. 闭环全流程总耗时约 **112 秒**，全程 3 Hz 先验 `.pcd` 重定位平均单帧仅 **`4.86 ms`**、点到面 RMSE **`1.83 cm`**，L1 逐点真值误差始终锁在 **`1.54–6.74 cm`**（终点 `6.23 cm / 0.65°`），完整日志与 JSON 报告留存于 `/tmp/r2_l1_full_demo/`（含 `smoke.log` 与 `smoke_progress.log`）。
5. **随时中断**：在当前终端按 `Ctrl+C`，脚本会自动回收 Gazebo、FAST-LIO2、重定位、Nav2 和 RViz2 全部进程组，不留残留。

### 方式 B：分终端专项单测侧爬与传递区直入 L1（不走地面段）

如果只想直接从西坡底起跑、单独调试四舵轮侧爬或 FAST-LIO2 爬坡参数，可开 **2 个终端**手动跑：

```bash
# 终端 1：在西坡底 (-3.50, 3.30) 生成 3D 四舵轮真车（yaw=0° 雷达朝东，纯 FAST-LIO2 闭环）
source ~/r2_sim_ws/scripts/activate_ros.sh
ros2 launch ~/r2_sim_ws/launch/field.launch.py \
  robot_model:=r2_real_3d mcu:=true lio:=true lio_odom_bridge:=true ideal_odom:=false \
  caster_collision:=true spawn_x:=-3.50 spawn_y:=3.30 surface_z:=0.0 spawn_yaw:=0.0
```

```bash
# 终端 2：执行侧爬（含坡中驻停 2 秒测溜坡）+ 传递区正向直入 L1（消费纯 FAST-LIO2 /odom）
source ~/r2_sim_ws/scripts/activate_ros.sh
python3 ~/r2_sim_ws/tools/ramp_entry_smoke.py --stage ramp --odom-topic /odom --ramp-yaw 0.0 --mid-ramp-hold-sec 2.0
```

> 退出：在终端 2、1 按 `Ctrl+C`。如需在 RViz2 实时看点云，另开终端运行 `rviz2 -d ~/r2_sim_ws/config/sim_lio_nav.rviz --ros-args -p use_sim_time:=true`。

---

<a id="常用操作切换层重建地图与排障"></a>

## 六、常用操作：换层起测、地图说明与排障速查

### 1. 更换出生位置与测试层（适用于功能 1～4 及功能 5 方式 B 的终端 1）

雷达光心默认位于本次轮下水平行驶面上方 **`0.60 m`**（`r2_real` / `r2_real_3d` 默认 `0.40 m`），换层时同时传该层的平面坐标和 `surface_z`（绝对高度仍可用 `spawn_z` 覆盖）：

| 目标层 | 终端 1 追加参数 | 对应雷达光心场地 Z（`mid360` 默认） | 功能 1/2 终端 2 配套地图 |
| --- | --- | :---: | --- |
| **红方 L1（默认）** | 无需追加（默认 `-2.2, 0.5, surface_z:=0.60`） | `1.20 m` | `maps/l1_map.yaml` |
| **红方 L1 窄口专项测试** | 无需追加（或出生在传递区附近） | `1.20 m` | `maps/l1_transfer_test_map.yaml` |
| **红方 L2（3×3 m）** | `spawn_x:=-0.8 spawn_y:=-0.8 surface_z:=0.90` | `1.50 m` | `maps/l2_map.yaml` |
| **地面区（进场/扫图/3D 爬坡）** | `spawn_x:=-4.35 spawn_y:=-5.15 surface_z:=0.0` | `0.60 m` | `maps/entry_map.yaml`（3D 爬坡请用功能 5 或加 `robot_model:=r2_real_3d`） |

### 2. 二维导航图与三维场地先验点云图（`.pcd`）说明与重生成

| 地图文件 | 适用场景 | 边界处理 |
| --- | --- | --- |
| `maps/l1_map.yaml` | **L1 正式巡航（默认）** | 台沿内缩涂黑 + **坡道/传递区口彻底封死**（满足规则上台后不回地面） |
| `maps/l1_transfer_test_map.yaml` | L1 过 `1.00 m` 窄口专项测试 | 打通红/蓝方 `1.00 m` 传递区开口，用于测矩形足迹过窄口 |
| `maps/l2_map.yaml` | L2 台面巡航 | 仅 `3×3 m` 顶面空闲，四周悬崖与中央圆柱 `(0,0)` 涂黑 |
| `maps/entry_map.yaml` | 地面进场地图（功能 5 初始加载） | 地面→坡道→传递区→L1 打通，坡道外悬崖与南侧楼梯涂黑 |
| `maps/nvwa_v3_field.pcd` | **三维场地先验点云图**（`~/robot_data/sim/maps/` 同有副本） | 原点位于场地最中心 `(0,0,0)`、`z=0` 为地面顶面、`yaw=0°`；默认 `0.02 m` 分辨率、光滑圆柱（`r=0.135 m`）与实心斜坡 `<polyline>` 三棱柱、外法向剔除地下与贴合内表面；PCL v0.7 `DATA binary` `xyzi`（`379,796` 点 / `5.80 MB`；竖直面 `intensity=100`，水平/斜面 `50`） |

> 提示：`maps/nvwa_v3_field.pcd` 仅用于仿真定位基准（免手工标定 `T_map_pcd`）与二维/三维图件对齐核对；真实比赛因场地搭建公差及场外墙体/观众席远景，仍须赛前用真实 MID-360 实地扫图。

修改 `worlds/nvwa_v3.sdf` 后，可分别重新生成二维栅格图与三维场地 `.pcd` 点云图：

```bash
source ~/r2_sim_ws/scripts/activate_ros.sh
# 重新生成全套 600×600 px @ 0.02 m/px 二维占据图与 waypoints.yaml（自带逐厘米自检）
python3 ~/r2_sim_ws/tools/gen_2d_maps.py
# 重新生成标准三维场地先验点云图（支持 --resolution / --yaw-deg / --pedestal-mode / --fields / --format）
python3 ~/r2_sim_ws/tools/gen_field_pcd.py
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
| [`models/mid360.sdf`](models/mid360.sdf) | 无重力平面理想底盘根 link `chassis_link`（默认带 `0.65 × 0.65 m` 纯视觉简化车体与车头指示，可由 `chassis:=false` 隐藏）＋刚性前倾子 link `mid360_link`（内置 200 Hz IMU 与 MID-360 扫描插件，支持 `lidar_pitch_deg`） |
| [`models/r2_real/r2_real.sdf`](models/r2_real/r2_real.sdf) / [`r2_real_3d.sdf`](models/r2_real/r2_real_3d.sdf) / `meshes/*.stl` | 由真实 SW 1,263 零件清洗导出的分色轻量化真车模型（7 组二进制 `.stl`，`63,445` 面 / `3.03 MB`；`chassis_link` 原点在轮底行驶面中心、干净边=`+X`），支持 `lidar_height`、`lidar_pitch_deg`、`arm_folded` 与 `with_block` 参数化切换；`r2_real_3d.sdf` 在此基础上启用重力、按实测四舵轮位 `(±0.1865, ±0.178) m` 建 4 舵向 + 4 纯橡胶驱动轮（`mu=mu2=1.5`）简化四舵轮底盘、弹性后万向轮 `6.1 mm` 碰撞与 3D 里程计 |
| [`config/field_bridge.yaml`](config/field_bridge.yaml) | Gazebo ↔ ROS 2 话题桥接（`/clock`、`/livox/imu`、速度、`/sim/chassis/odom` 及四舵轮 8 个关节命令） |
| [`config/mid360_fastlio.yaml`](config/mid360_fastlio.yaml) | 功能 4 / 5 中 FAST-LIO2 的话题、点云滤波与零外参配置 |
| [`config/sim_lio_nav.rviz`](config/sim_lio_nav.rviz) / [`config/pcd_viewer.rviz`](config/pcd_viewer.rviz) | 功能 5 先验 `.pcd` + 实时点云导航 3D 综合视图（`/prior_pcd_map` + `/Laser_map` + `/cloud_registered` + `/map` + 足迹） / `view_pcd.py` 配套回看视图 |
| [`launch/field.launch.py`](launch/field.launch.py) | 统一仿真启动入口（按参数切换功能 1～5、支持 `lio_odom_bridge:=true`、`prior_pcd_reloc:=true`、四舵轮 `sim_swerve_drive.py`、`lidar_pitch_deg` 与 `map_save_path`，校验域 `87` 并拦截实机域 `81`） |
| [`scripts/activate_ros.sh`](scripts/activate_ros.sh) / [`scripts/build_ros.sh`](scripts/build_ros.sh) / [`scripts/run_l1_full_demo.sh`](scripts/run_l1_full_demo.sh) | 一键加载仿真运行环境 / 隔离构建插件 / 单命令演示“FAST-LIO2 + 先验 `.pcd` 闭环重定位 + 四舵轮侧爬西坡 → L1 → 红方 L1 全域环巡” |
| [`tools/gen_2d_maps.py`](tools/gen_2d_maps.py) / [`tools/gen_field_pcd.py`](tools/gen_field_pcd.py) / `maps/` | 从 `nvwa_v3.sdf` 导出四张 2D 占据图、`waypoints.yaml` 与三维标准场地先验点云 `maps/nvwa_v3_field.pcd` |
| [`tools/sim_ideal_odom.py`](tools/sim_ideal_odom.py) / [`tools/lio_odom_bridge.py`](tools/lio_odom_bridge.py) / [`tools/pcd_localizer.py`](tools/pcd_localizer.py) / [`tools/sim_swerve_drive.py`](tools/sim_swerve_drive.py) | 理想定位 2D/3D 适配 / FAST-LIO2 `/Odometry` 6-DoF 连续里程计与 `odom→camera_init` 对齐 / 先验 `.pcd` 退化感知 4-DoF 重定位（动态 `map→odom` 纠偏） / 简化四舵轮逆运动学解算 |
| [`tools/nav_ab_smoke.py`](tools/nav_ab_smoke.py) / [`tools/ramp_entry_smoke.py`](tools/ramp_entry_smoke.py) / [`tools/mission_runner.py`](tools/mission_runner.py) | 红方 L1 Nav2 一键验收 / 历史三段进场验收 / 统一 YAML 任务解析与通用执行器（配合 `config/missions/*.yaml`） |
| [`tools/sim_mission_editor.html`](tools/sim_mission_editor.html) / `config/missions/*.yaml` | 单页离线可视化场地任务与参数编辑器网页（桌面同有入口） / 预设与自定义仿真任务 YAML（`l1_full_demo`、`l1_quick_patrol`、`l1_2laps_stress`） |
| [`tools/teleop.py`](tools/teleop.py) / [`tools/lio_error.py`](tools/lio_error.py) / [`tools/lio_pitch_bench.py`](tools/lio_pitch_bench.py) / [`tools/view_pcd.py`](tools/view_pcd.py) | 终端键盘控制、SE(3) 实时误差显示、前倾建图对比、PCD 几何评估与一键看图工具 |
| [`tools/mount_height.py`](tools/mount_height.py) | 本机离线 Open3D 射线试验脚本（评估雷达安装高度、前倾角与盖板遮挡） |

上位机 MID-360 扫描插件构建于 `~/r2_sim_ws/install/`（重编命令：`bash ~/r2_sim_ws/scripts/build_ros.sh --packages-select livox_mid360_gz_sim`）；FAST-LIO2 独立构建于 `~/lio_ws/install/`；`r2_nav` / `r2_mcu` 等业务包构建于 `~/r2_ws/install/`（重编命令：`bash ~/r2_ws/scripts/build_ros.sh`）。点云地图和验收记录统一存放在 `~/robot_data/sim/`。

本机安装高度离线试验说明见 [安装高度评估](../../../hardware.md#mid-360-安装高度与车体三维裁切2026-12-01) 与 [15°、20° 高度对照](../../../hardware.md#mid360-pitch-height)。

## 附录 B：MID-360 仿真插件与技术原理

1. **非重复扫描模拟**：使用固定版本 [`livox_mid360_gz_sim`](https://github.com/jongbob1918/livox_mid360_gz_sim_ros2/tree/f098433a5d662041392d45dee75df1a6b05c74b9)（`f098433a5d662041392d45dee75df1a6b05c74b9`），按 `mid360-real-centr.csv`（800,000 条射线图案）以 10 Hz、每帧隔点采 10,000 条射线，在扫描区间内插值位姿并与 SDF 的 box/plane 碰撞体求交（圆柱基座用六个交叉方盒近似），直接发布 `livox_ros_driver2/msg/CustomMsg`（`/livox/lidar`）、`PointCloud2`（`/livox/lidar/points`）和真值 `/sim/ground_truth/odometry`。
2. **速度与定位数据流**：
   - **功能 1 / 2（Nav2 理想定位）**：`controller_server → /cmd_vel_nav_raw → velocity_smoother → /cmd_vel_nav → r2_mcu → /sim/chassis/cmd_vel → Gazebo`；反馈由 `/sim/chassis/odom → sim_ideal_odom.py → /odom + TF (map→odom→base_link→mid360_link/base_footprint)` 闭环。
   - **功能 5（FAST-LIO2 + 先验 `.pcd` 闭环重定位 + 四舵轮侧爬与红方 L1 全流程）**：`r2_real_3d` 经 `r2_mcu → /sim/chassis/cmd_vel → sim_swerve_drive.py → /sim/swerve/{fl,fr,rl,rr}/{steer,wheel}_cmd → Gazebo` 驱动四舵轮；定位完全不消费 Gazebo 真值，由 `FAST-LIO2 (/Odometry) → lio_odom_bridge.py → /odom + TF (odom→base_link→base_footprint/mid360_link 与 odom→camera_init)` 提供高频连续里程计，再由 `pcd_localizer.py` 将去畸变 `/cloud_registered_body` 与先验 `maps/nvwa_v3_field.pcd` 做 3 Hz 退化感知 4-DoF Point-to-Plane ICP，唯一发布动态 `map→odom` 纠偏 TF、`/localization/odom` 与 `/prior_pcd_map`，RViz2 经 `sim_lio_nav.rviz` 在 `map` 系下同步显示先验骨架、`/Laser_map`、`/cloud_registered` 与 `/map`。
   - **功能 4（FAST-LIO2 扫图）**：`teleop.py → /sim/mid360/cmd_vel → Gazebo`；FAST-LIO2（`FAST_LIO_ROS2` 固定提交 [`2fffc570`](https://github.com/Ericsii/FAST_LIO_ROS2/tree/2fffc570a25d0df172720bac034fbdb6a13d2162)）消费 `/livox/lidar` 与 `/livox/imu` 发布 `/Odometry`，`lio_error.py` 独立对齐 `/sim/ground_truth/odometry` 计算 `XY / Z / Yaw / 3D RMSE`。
   - 单独检查虚拟雷达频率（功能 4 加 `lio:=false` 后执行）：`ros2 topic type /livox/lidar`、`ros2 topic hz /livox/lidar`。

<a id="上位机3-验证记录"></a>

## 附录 C：上位机3 历史验证记录

- **2026-12-11｜上线统一 YAML 任务引擎与单页可视化场地任务编辑器，实测跑通“上坡 → 交接区外抓石 → L1 南侧公共建造区搭建”并记录交接区 `-90°` 局部 Y 漂移项**：① 新建 `tools/mission_runner.py`（支持 8 种动作 `leave_box / nav_to / climb_ramp / shift_to / switch_map / set_speed / wait / loop` 与 `--dump-launch-env` 零硬编码导出）及 4 份预设 YAML（`config/missions/l1_pickup_to_shared_build.yaml`、`l1_full_demo.yaml`、`l1_quick_patrol.yaml`、`l1_2laps_stress.yaml`），升级 `scripts/run_l1_full_demo.sh` 支持 `--mission <yaml>` 并增加 `[0/4]` 启动前自动清理上次残留僵尸 Nav2 节点与 `HUP`/防重入清理；② 新建离线单页可视化编辑器 `tools/sim_mission_editor.html`（桌面同有入口，绘出红蓝启动区、西坡、传递区、L1 南/北公共建造区与 6 处绿框建塔点、中线隔条，支持拖拽航点、旋转车头 `+X` 雷达视场与亮紫色 `-Y` 右侧夹爪边、实时矩形足迹安全余量预警及双向 YAML 导入/保存）；③ 上位机3 域 `87` 实测 `l1_quick_patrol.yaml`（6/6 步 `45.37 s`，逐点误差 `1.22–4.22 cm`，零残留）与 `l1_pickup_to_shared_build.yaml`（11/11 步 `65.68 s`，`NAV2_CLEAN` 零 WARN/ERROR，先验 `.pcd` 配准 187/187 100% 通过、均值 `4.70 ms`、RMSE `1.79 cm`：爬坡后 `0.65 cm / 0.22°` → 笔直过窄口入 L1 `1.80 cm / 0.19°` → 交接区外抓取位 `(-2.35,-1.30,-90°)` 短暂 `12.25 cm / 2.52°` → 西南角转向 `+45°` 立刻拉回 `1.01 cm` → L1 南侧公共建造区停稳 **`2.02 cm / Z -0.56 cm / 0.32°`**，零残留）；④ **已记录待优化项**：无场馆外墙裸场地中交接区外正南 `yaw=-90°` 时，车头前倾雷达面对南侧虚空与 `5 cm` 矮木边，垂直于 Y 轴的立墙特征不足触发退化保护冻结 Y 轴校正，导致该步存在约 `11.8 cm` 局部 Y 漂移（X 仅 `3.0 cm`，转向看见 L2 即自愈至 `1.01 cm`），留待后续调优（放缓原地转 `90°` 角速 / 实场外墙复测 / 结合末端测距对位）。详见 [2026-12-11-pickup-to-shared-build.json](../qa/2026-12-11-pickup-to-shared-build.json)。
- **2026-12-11｜上线先验 `nvwa_v3_field.pcd` 闭环重定位（动态 `map→odom` 纠偏），消除开环漂移并将全程终末真值误差压至 `6.23 cm`**：① 新建 `tools/pcd_localizer.py`，启动时一次性加载标准场地先验 `maps/nvwa_v3_field.pcd`（`379,796` 点 → `50,873` 平面法向索引，耗时 `184 ms`），订阅去畸变 `/cloud_registered_body` 与 `/odom` 精确时间戳插值拼接 3 帧局部子图，在锁外执行 3 Hz 4-DoF `(x, y, z, yaw)` 退化感知 Point-to-Plane ICP（保持 IMU 重力水平、冻结退化轴、强化竖直壁面权重），经内点率/RMSE/跳变门控后唯一发布平滑动态 `map→odom` TF、`/localization/odom` 与 `/prior_pcd_map`；② `lio_odom_bridge.py` 改为挂接 `odom→camera_init` 并支持关闭静态 `map→odom`，`sim_lio_nav.rviz` 叠加显示浅青灰先验骨架 `/prior_pcd_map`，`run_l1_full_demo.sh` 默认开启先验 `.pcd` 闭环重定位（保留 `--open-loop-lio` 与 `--ideal-odom` 对照）并同步落盘 `smoke.log`/`smoke_progress.log`；③ 同步修正原南廊航点偏北擦边与 `nav2_l1.yaml` `failure_tolerance: 0.3 → 1.5`，清理 `sim_swerve_drive.py`/`lio_odom_bridge.py` 退出 `RCLError`；④ 本机 `test_nav_core.py` 扩充至 **16/16 全绿**（`1.154 s`）；上位机3 域 `87` 无窗口实测 `run_l1_full_demo.sh --headless`（备份于 `/home/rc/robot_data/deployment/r2-prior-pcd-reloc-20261210/`）：`DEMO_EXIT_CODE=0`，全流程提速至 **`111.51 s`**，297 次重定位配准通过率 **`100%`**、平均耗时 **`4.86 ms`**、平均点到面 RMSE **`1.83 cm`**（累计吸收开环 `-5.42°` 航向与平移漂移），爬坡后 `4.56 cm / 0.35°`、进 L1 观察位 **`2.19 cm / Z +0.18 cm / 0.17°`**、红方 L1 9 点环巡逐点真值误差均锁在 **`1.54–6.74 cm`**（L1 全程零 Nav2 告警，终点 **`6.23 cm / 0.65°`**，零残留）。详见 [2026-12-11-prior-pcd-reloc-l1-demo.json](../qa/2026-12-11-prior-pcd-reloc-l1-demo.json)。
- **2026-12-10｜查明 FAST-LIO2 爬坡漂移根因，升级简化四舵轮并跑通纯 FAST-LIO2 点云定位侧爬全流程（无理想定位、无场馆外墙、RViz2 实时 3D 点云）**：① 内部状态 `pos_log.txt` 与法向信息矩阵分解查明 12-09 正爬 `4.23 m` 漂移主因为虚空裸场地西坡中段仅 10/552（`1.8%`）有效平面点约束沿坡方向（特征值 `12.7` 仅为侧/竖向的 1/25），叠加折角刚体冲击（`50.65 / 21.75 m/s²`）致 `ba_x` 漂至 `-0.09 m/s²`；临时加模拟室内体育馆四面外墙后同配置误差直降至 `0.7 mm`（3D RMSE `2.4–2.8 mm`）；② 无外墙裸场地全朝向实测对比确认**侧爬（`yaw=0°`，雷达 `+X` 朝东直视 L1/L2）**将最小有效点数从 `279` 提至 `1,155`、裸场地爬坡误差压至 `5.2 cm`；③ 为根治麦轮侧爬跨坡顶凸折角 `32 cm` 横滑，将 `r2_real_3d.sdf` 升级为**简化四舵轮**（4 舵向 + 4 纯橡胶滚轮 `mu=mu2=1.5` + 弹性后万向轮 + `tools/sim_swerve_drive.py`），新建纯雷达定位闭环节点 `tools/lio_odom_bridge.py`（发 `map→camera_init` 水平对齐与 `/odom` 局部差分速度，彻底关闭 `ideal_odom`）与 3D 点云导航视图 `config/sim_lio_nav.rviz`，升级 `run_l1_full_demo.sh`（默认纯雷达侧爬并补 FastDDS 生命周期丢包自动重试）；④ 上位机3 域 `87` 纯无外墙裸场地实测 `run_l1_full_demo.sh --headless`（备份于 `/home/rc/robot_data/deployment/r2-lio-side-climb-20261210/`）：`ign sdf -k` 开关万向轮均 `Valid.`；启动区离框 `2.13 s` → `entry_map` Nav2 到坡底 `16.82 s` → 四舵轮侧爬 `9.73°` 西坡 `15.69 s`（横偏 `1.11 cm`、`yaw 0.50°`，相对真值审计仅 `2.32 cm / 0.23°`）→ 传递区正向入 L1 `6.23 s`（真值审计 `5.35 cm / 0.24°`）→ 切封口 `l1_map` 降速 `0.50 m/s` → 主动感知航向红方 L1 全域 **9/9 航点全部 `SUCCEEDED`**（总耗时 `138.73 s`，前 120 s 监控均值误差 `8.5 cm`、第 7 点仅 `1.9 cm`，最后第 9 点拉锯后终点审计 `0.77 m / Z +2.9 cm / Yaw 0.81°`，退出零残留；下一步接入先验 `.pcd` 重定位以消长期累积误差）。详见 [2026-12-10-fastlio-swerve-side-climb.json](../qa/2026-12-10-fastlio-swerve-side-climb.json)。
- **2026-12-09｜补齐带重力简化四轮关节 3D 爬坡模型 `r2_real_3d`，跑通红方启动区到 L1 全流程三段进场与切图降速验收**：新建 `models/r2_real/r2_real_3d.sdf`（按 `pillars.stl` 实测四舵轮触地中心 `(±0.1865, ±0.178) m`、`R=0.050 m` 建 4 只简化 `MecanumDrive` 球轮关节，补齐底盘/夹爪碰撞与可开关的车尾 `6.1 mm` 万向轮低摩擦碰撞，开启 `<gravity>true</gravity>` 与 3D `<dimensions>3</dimensions>` 里程计，保持 `r2_real`/`mid360` 平面默认零破坏），升级 `field.launch.py`（新增 `robot_model:=r2_real_3d`、`spawn_yaw`、`caster_collision`）与 `sim_ideal_odom.py`（SE(3) 3D 位姿与动态水平 `base_footprint` 调平），新增 `tools/ramp_entry_smoke.py`。上位机3 域 `87` 无窗口实测（备份于 `/home/rc/robot_data/deployment/r2-real-3d-ramp-20261209/`）：① `ign sdf -k` 对开关后万向轮碰撞均返回 `Valid.`，落地稳在 `z=0.0000 m`，虚拟雷达保持 `10,000` 点/帧零遮挡；② **干净边 `+X` 朝坡顶爬 `9.73°` 西坡消融对照**（含/不含后万向轮低摩擦碰撞 `mu=0.02`）：爬坡耗时 `16.53 s / 16.54 s`、`z: 0.000 → 0.600 m`、俯仰 `-9.73° → 0.0°`、坡中 `y=0.981 m` 切 `MODE_STOP` 停 2 秒溜坡 **`0.0 mm`**、传递区纯左移入 L1 `5.99 s / 6.01 s`；③ **修复 Nav2 Humble 1.1.20 `StaticLayer` 截断缺陷**（排查出 `local_costmap.global_frame: odom` 在 `rolling_window` 行驶 `> 6 m` 且 `map→odom` 旋转 90° 时前方整片变 `-1` 未知墙，改为 `global_frame: map` 并回归通过 L1 `use_stvl:=true` 三用例），跑通**红方启动区 `(-4.35, -5.15)` 一镜到底**：离框 `2.10 s` → `entry_map` Nav2 到坡底 `15.28 s`（误差 `3.37 cm / 0.42°`）→ 爬坡含驻停 `16.64 s`（最大偏中线 `3.28 cm`）→ 传递区横移入 L1 `6.09 s` → 切封口 `l1_map` + 清代价地图 + 限速读回核验降回 **`0.50 m/s`** → L1 自主导航到 `(-2.20, 0.50)` `6.24 s`（误差 `2.75 cm / 1.98°`），全程退出零残留；④ 同步试测 `r2_real_3d`（`40 cm / 15°`）开 `lio:=true` 爬坡，暴露 FAST-LIO2 在 `9.73°` 爬坡段出现 `XY=4.23 m / Z=-0.21 m` 漂移（静止与进 L1 横移段稳定，存盘 `/home/rc/robot_data/sim/maps/r2_real_3d_ramp_40cm_15deg.pcd`），已列为后续定位专项排查项；⑤ 后续压测中抓到刚性无悬架四轮在跨 `y=-0.80` 坡顶凸折角时因对角失载叠加 `mu2=0.0` 引发 `vx±vy≡0.35` 侧滑翻车，为 4 轮补加聚氨酯轮胎接触柔度（`kp=15000, kd=400, soft_cfm=0.001, soft_erp=0.2`）与 `mu2=0.04` 后彻底根治（过坡顶横向漂移 `0.0 mm`），并新增单命令脚本 `scripts/run_l1_full_demo.sh` 在上位机3 跑通“红方启动区 → 西坡 → 传递区入 L1 → 切图降速 → 红方 L1 全域 7 点环巡回观察位（不上 L2）”全流程（总耗时 `83.91 s`，7 个 L1 航点全部 `SUCCEEDED`，最大误差 `4.01 cm / 1.46°`，零残留）。详见 [2026-12-09-r2-real-3d-ramp.json](../qa/2026-12-09-r2-real-3d-ramp.json)。
- **2026-12-09｜导入真实 SW 装配体真车仿真模型 `r2_real` 并完成 `40 cm / 45 cm` 双高度 FAST-LIO2 与 TF 验收**：从 1,263 个真实 SolidWorks `.STL` 零件（剔除车外多余散件 `下层固定滑车` 48 件与 `< 10 mm` 碎螺丝 544 件）导出 7 组轻量化分色二进制 `.stl`（`63,445` 面、`3.03 MB`；干净边=`+X`，主框 `542.0 × 598.7 mm`，顶面 `257.4 mm`，四柱 `360 × 360 mm` 顶高 `693.4 mm`，折臂态总外廓 `678.7 × 690.0 × 693.4 mm < 700 mm`），新建参数化 `models/r2_real/r2_real.sdf` 并扩展 `field.launch.py` 与 `lio_pitch_bench.py`（原文件备份于 `/home/rc/robot_data/deployment/r2-real-model-20261209/`，双端 SHA-256 一致）。在上位机3 域 `87` 无窗口完成验收：① `ign sdf -k` 校验 `40 cm` 折叠态与 `45 cm` 展开+抱石态均返回 `Valid.`；② `r2_real` 干净边外置 `x=+0.275 m`、外倾 `15.0°`（四组 IMU 初值均精确命中 `[-2.539, 0.0, 9.4757] m/s²`、底盘 Z 漂移 `0.0 m`）：**L1 巡航 `40 cm / 15°`** 得 `1,112.9` 点/帧、3D RMSE `0.070 m`（XY `5.00 cm`、最大航向 `2.43°`）、PCD 表面 RMSE `2.11 cm`（中位 `7.7 mm`、重影 `0.52%`）；**L1 巡航 `45 cm / 15°`** 得 `1,030.9` 点/帧、3D RMSE `0.086 m`（XY `5.77 cm`、最大航向 `2.06°`）、PCD RMSE `2.26 cm`（中位 `4.5 mm`、重影 `0.57%`）；**L2 绕柱 `40 cm / 15°`** 得 `680.5` 点/帧、3D RMSE `0.066 m`（XY `5.16 cm`、最大航向 `3.61°`）、PCD RMSE `1.99 cm`（中位 `11.1 mm`、重影 `0.08%`）；**L2 绕柱 `45 cm / 15°`（臂展+抱石）** 得 `634.8` 点/帧、3D RMSE `0.052 m`（XY `3.18 cm`、最大航向 `1.98°`）、PCD RMSE `4.10 cm`（中位 `15.8 mm`）；③ `ideal_odom:=true mcu:=true` 冒烟确认 TF `base_link → mid360_link` 精确发布 `(0.275, 0.000, 0.400)` 与 `15.0°` 四元数，退出无仿真残留进程。注：当前 `livox_mid360_gz_sim` 插件通过 `IsModelDescendant` 会跳过同模型自身 `<collision>`，真实 285 万面自车遮挡率（`40/45 cm @ 15°` 分别为 `6.2% / 5.0%`、全场配准 `99.7% / 98.9%`）已在本机 Open3D 独立测得；带重力/碰撞的 3D 爬坡模型待后续阶段补齐。

- **2026-12-08｜修复 `nvwa_v3.sdf` 东西斜坡为实心体并同步重建三维点云与二维地图**：将 `ramp_east`、`ramp_west` 由 `0.04 m` 悬空薄板改为“加厚沉底倾斜 `<box>` 碰撞体（`0.61 m` 厚，底缘沉入地面与实心传递区内部，兼容仅支持 `box`/`plane` 的 MID-360 插件）+ 精确直角三棱柱 `<polyline>` 视觉体”；同步适配 `gen_2d_maps.py`（复合位姿与顶面投影还原）与 `gen_field_pcd.py`（新增 `SdfPolyline` 采样与遮挡剔除），重新生成 `nvwa_v3_field.pcd`（`379,796` 点、`5.80 MB`）与全套 2D 占据图。本机 Open3D、`mount_height.py` 射线命中外侧壁（`t=0.500 m`）、坡下地面/空腔/接缝 `0` 残点及全量碰撞面距离中位 `0.000000 m`（最大 `0.004600 m`）均通过；备份于 `/home/rc/robot_data/deployment/solid-ramp-fix-20261208/` 并同步至上位机3，`ign sdf -k` 返回 `Valid.`、双端 SHA-256（`69f35960...3da98` / `343e96ab...b5a9f`）一致、远端系统 `python3` 加载 `379,796` 点通过。
- **2026-12-08｜功能 4（140 s 来回折返 FAST-LIO2 参数寻优、默认参数切换与一键看图工具）**：在 `field.launch.py` 新增可选 `fastlio_config`、在 `lio_pitch_bench.py` 新增 `l1_patrol_2min`（`140.01 s` 多轮折返闭环 + `--smooth-ramp` 平滑加减速），固定 `lidar_pitch_deg:=20.0` 在上位机3 域 `87` 对比 5 组 FAST-LIO2 参数：
  - `G0_baseline`（`pfn=3, 0.12/0.15, 40m`）：轨迹 3D RMSE `0.205 m`、XY 均值 `0.140 m`、PCD 表面 RMSE `4.07 cm`、`>10 cm` 离群 `1.91%`、CPU `17.0%`；
  - `G1_pfn1`（`pfn=1, 0.12/0.15, 40m`）：3D RMSE `0.165 m`、XY 均值 `0.121 m`、PCD RMSE `3.61 cm`、离群 `1.58%`、台柱集中度 `82.9%`、CPU `18.2%`；
  - **`G2_fine_balanced`（`pfn=1, 0.06/0.10, 20m`，已设为 `mid360_fastlio.yaml` 默认值）**：**3D RMSE `0.147 m`、XY 均值 `0.098 m`、Z 均值 `0.37 cm`、航向均值 `0.62°`、PCD 点数 `108,452`、表面中位误差 `0.60 cm`、RMSE `2.89 cm`、离群 `1.33%`、CPU `19.4%`（RTF `0.965`）**；
  - `G3_ultra_fine`（`pfn=1, 0.04/0.06, iter=6`）与 `G4_fine_tight_imu`（`cov=0.02`）分别因体素过细难以拟合局部平面与 IMU 协方差过紧导致误差反弹至 `0.471 m` 与 `1.002 m`。
  - 同日上线 `view_pcd.py` + `config/pcd_viewer.rviz` 一键回看工具并验证 `--no-rviz` 链路与进程组零残留退出（详见 [2026-12-08-fastlio-param-tune.json](../qa/2026-12-08-fastlio-param-tune.json) 与 [对比图](../qa/2026-12-08-fastlio-param-tune.png)）。
- **2026-12-07｜三维场地先验点云图生成与同步（`nvwa_v3.sdf → nvwa_v3_field.pcd`）**：新增 `tools/gen_field_pcd.py`，以场地最中心 `(0, 0, 0)` 为原点（`z=0` 地面顶面、`yaw=0°`），按 `0.02 m` 采样静态实体外表面（两座圆柱按光滑圆柱采样，自动剔除地下与贴合内表面），写出 PCL v0.7 `DATA binary` `xyzi` 点云 `maps/nvwa_v3_field.pcd`（`415,298` 点、`6.34 MB`）。本机校验：Open3D 与 `lio_pitch_bench.load_pcd_xyz` 读回一致、无 NaN/Inf，包围盒 `[-5.550, 5.550] × [-5.550, 5.550] × [0.000, 1.700] m`，地下/L1 接缝/L2 内部/L1 下方地面残点均为 `0`，全量点到 SDF 碰撞面距离中位 `0.000000 m`、最大 `0.004600 m`（`>1 cm` 离群 `0`）。已同步至上位机3 `/home/rc/r2_sim_ws/` 与 `/home/rc/robot_data/sim/maps/`（SHA-256 `06fd5f60...67428c`），远端 `--help` 与 `load_pcd_xyz` 只读加载 `415,298` 点通过。
- **2026-12-06｜功能 4（MID-360 前倾角 `10°/15°/20°` 与平摆 `0°` FAST-LIO2 动态建图对照）**：在 `mid360.sdf` 新增水平底盘根 link + 前倾子 link `mid360_link` 并升级 `lio_error.py` 为 SE(3) 世界系对齐，在上位机3 域 `87` 对红方 L1 巡航（`l1_patrol`，`Z=1.20 m`）与 L2 绕柱（`l2_orbit`，`Z=1.50 m`）以 `lio_pitch_bench.py` 走完全相同轨迹（无实体抱石/外墙，含 `8 cm` 矮边框）：
  - **L1 巡航（`0° / 10° / 15° / 20°`）**：每帧有效回波 `129.1 / 570.8 / 845.9 / 1115.2`；轨迹 3D RMSE `1.045 / 0.215 / 0.197 / 0.169 m`、世界航向最大误差 `40.64° / 8.80° / 4.12° / 4.05°`；`.pcd` 5 cm 体素数 `1229 / 5151 / 6808 / 7897`，点到真实 SDF 表面 RMSE `0.070 / 0.043 / 0.053 / 0.041 m`（`>10 cm` 离群重影 `7.59% / 2.00% / 5.38% / 1.79%`）。
  - **L2 绕柱（`0° / 10° / 15° / 20°`）**：每帧有效回波 `139.8 / 287.5 / 600.0 / 868.5`；轨迹 3D RMSE `0.463 / 0.093 / 0.059 / 0.050 m`、Z 绝对均值 `0.125 / 0.066 / 0.020 / 0.007 m`、航向最大误差 `30.58° / 1.57° / 1.80° / 2.72°`；`.pcd` 5 cm 体素数 `270 / 1863 / 4894 / 6807`，点到真实 SDF 表面 RMSE `0.075 / 0.033 / 0.031 / 0.021 m`（`>10 cm` 离群重影 `13.89% / 0.85% / 0.28% / 0.22%`）。详见 [2026-12-06-lio-pitch-compare.json](../qa/2026-12-06-lio-pitch-compare.json) 与 [对比图](../qa/2026-12-06-lio-pitch-compare.png)（上位机留档 `/home/rc/robot_data/sim/records/2026-12-06-lio-pitch-compare.json`）。
- **2026-12-05｜功能 1 / 2（L1 全向裁剪版 Nav2 + STVL 理想定位基线）**：上位机3 域 `87` 零升级新装 `ros-humble-navigation2 1.1.20`、`ros-humble-nav2-bringup 1.1.20`、`ros-humble-spatio-temporal-voxel-layer 2.3.4`（85 包）。`use_stvl:=true` 终验：`nav_ab_smoke.py` 三组用例全过（北行 `10.38 s / 4.74 cm / 4.46°`、转东 `8.52 s / 4.90 cm / 4.45°`、中途取消 `0.36 s` 内返回 `CANCELED` 且实速归零），零配置告警、零残留进程。详见 [2026-12-05-nav2-sim-l1.json](../../r2_workspace/qa/2026-12-05-nav2-sim-l1.json) 与 `/home/rc/robot_data/sim/records/nav2-l1-ideal-final-20261205.json`。
- **2026-12-02｜功能 3（MCU 与理想底盘速度闭环）**：前进 `0.18 m/s`、横移 `0.12 m/s`、转向 `0.40 rad/s` 均在 `/sim/chassis/odom` 复现，模式切换清零、命令超时停车、机构 Action 锁 `STOP` 及 L1/L2/地面按 `surface_z + 0.60 m` 出生通过。详见 [2026-12-02-mcu-sim.json](../../r2_workspace/qa/2026-12-02-mcu-sim.json)。
- **2026-11-24｜功能 4（国赛场地虚拟 MID-360 与 FAST-LIO2 手动扫图）**：场景与模型通过 `ign sdf -k`，桌面/无窗口及键盘控制均通过。默认水平 `spawn_z=1.2 m` 短测首帧 10,000 射线得 110 个非零回波，126 个对齐样本累计 3D RMSE `0.323 m`（单次水平误差峰 `0.613 m`）。留存点云 `/home/rc/robot_data/sim/maps/nvwa-v3-20261123-230507-062826.pcd`（1905 点）及日志 `/home/rc/robot_data/sim/records/nvwa-v3-aligned-errors-20261123-230525.log`。
