# R2 仿真工作空间使用手册（`r2_sim_ws`）

运行环境：**上位机3**（Ubuntu 22.04 + ROS 2 Humble + Gazebo Fortress），目录 `/home/rc/r2_sim_ws`。

> **使用前先记住 2 条规则：**
> 1. **每个新开终端的第一条命令固定都是**：`source ~/r2_sim_ws/scripts/activate_ros.sh`（自动加载 Humble、Livox、LIO、`r2_ws`、`r2_sim_ws` 并锁死仿真域 `ROS_DOMAIN_ID=87`；运行下面**一键全流程脚本**时脚本会自动加载，无需手动 `source`）。
> 2. **同一时间只运行下面 1 个功能！** 切换功能前，先在旧终端里按 `Ctrl+C` 把上一次的 Gazebo 和所有节点全关停。

### 一键体验（3D 四舵轮真车 + 居中 `44 cm / 10°` 雷达 + 冻结先验图 `Prior-Map FAST-LIO2`）

打开上位机任意**1 个新桌面终端**直接粘贴运行（自动拉起 Gazebo + 冻结先验图 `Prior-Map FAST-LIO2` + 预处理动态包络盒 + RViz2 点云导航视图 + Nav2，**无理想定位**、无需手动 `source`）：

```bash
# 桌面默认版（demo.yaml：启动区 -> 侧爬西坡 -> 红方 L1 全域 9 点环巡）
bash ~/r2_sim_ws/scripts/run_mission.sh

# 跑完后保留 Gazebo/RViz2 3D 点云画面自由旋转查看，按回车再关闭
bash ~/r2_sim_ws/scripts/run_mission.sh --keep-open

# 切换其他预设任务（打开对应 YAML 顶部注释可查看详细路线说明）
bash ~/r2_sim_ws/scripts/run_mission.sh --mission ~/r2_sim_ws/config/missions/l1_reach_l2_dual.yaml --keep-open   # L1 零登台直搭红方 L2 西南+西北两座双块地基（32 步，共 4 块红地石）
bash ~/r2_sim_ws/scripts/run_mission.sh --mission ~/r2_sim_ws/config/missions/climb_l2.yaml --keep-open           # 四柱物理双向跨上 L2 落石得分再镜像下回 L1（27 步）
bash ~/r2_sim_ws/scripts/run_mission.sh --mission ~/r2_sim_ws/config/missions/dual_shared_place.yaml --keep-open  # 3D 物理全流程：南/北双公共区红方无越线精准落石得分（37 步）
bash ~/r2_sim_ws/scripts/run_mission.sh --mission ~/r2_sim_ws/config/missions/build_tower.yaml --keep-open        # 3D 物理抓石 + 双层红石塔建造
bash ~/r2_sim_ws/scripts/run_mission.sh --mission ~/r2_sim_ws/config/missions/build.yaml --keep-open
bash ~/r2_sim_ws/scripts/run_mission.sh --mission ~/r2_sim_ws/config/missions/quick.yaml --keep-open
bash ~/r2_sim_ws/scripts/run_mission.sh --mission ~/r2_sim_ws/config/missions/stress.yaml --keep-open
```

> **可视化编辑仿真任务与参数**：运行 `bash ~/r2_sim_ws/scripts/edit_mission.sh` 自动启动 `http://127.0.0.1:8788` 本机工作台并打开浏览器（支持一键导出到 `~/r2_sim_ws/config/missions/` 或任意指定目录、原生弹窗导入与历史记录；亦可直接双击打开 `tools/mission_editor.html` 查看离线版）。更多开关（`--no-rviz`、`--mid-hold 2.0`、`--headless`、`--front-lidar`、`--lidar-mount`、`--prior-fastlio`、`--legacy-reloc`、`--open-loop-lio`、`--ideal-odom`、`--front-climb`）见下方 [功能 5](#功能-53d-重力爬坡与红方-l1-一键全流程)。

---

## 一、先选你要做什么（5 个独立功能总表）

| 功能 | 一句话说明 | 需要开几个终端 | 底层组合 | 直达 |
| --- | --- | :---: | --- | --- |
| **功能 1｜Nav2 鼠标指点导航** | 在 RViz2 里点地图，车自动避障开过去停稳（**日常调试最常用**） | 3 | Gazebo + `r2_mcu` + 理想定位 + `r2_nav` + RViz2 | [前往功能 1](#功能-1nav2-鼠标指点导航最常用) |
| **功能 2｜Nav2 一键自动验收** | 不点鼠标，自动跑直行、转向、中途取消停车并出 JSON 报告 | 3 | Gazebo + `r2_mcu` + 理想定位 + `r2_nav` + 验收脚本 | [前往功能 2](#功能-2nav2-一键自动验收测试) |
| **功能 3｜MCU 模式仲裁与手动遥控** | 不开 Nav2，测 `STOP/NAV/ALIGN/MANUAL` 切模式、键盘开车、超时停车 | 2 | Gazebo + `r2_mcu` + 手动发速/键盘 | [前往功能 3](#功能-3mcu-模式仲裁与手动遥控) |
| **功能 4｜手动扫图与 FAST-LIO2 建图** | 不开 MCU/Nav2，键盘移动虚拟 MID-360，看 FAST-LIO2 误差并存 `.pcd` | 3～4 | Gazebo + FAST-LIO2 + 误差工具 + 键盘 | [前往功能 4](#功能-4手动扫图与-fast-lio2-定位误差测试) |
| **功能 5｜冻结先验图 3D 侧爬与全流程一键演示** | **1 条命令**，冻结先验图 `Prior-Map FAST-LIO2` + 预处理包络盒 + 四舵轮侧爬西坡 + L1 环巡/抓放（RViz2 看 3D 点云） | **1** | `r2_real_3d`（四舵轮，路线 A 中前 `+16 cm / 50 cm / 10°` + `F2` 夹爪朝上平躺臂）+ **`Prior-Map FAST-LIO2`** + `r2_nav` + 3D 点云 RViz2（`--legacy-reloc` 切旧双层 `pcd_localizer`） | [前往功能 5](#功能-53d-重力爬坡与红方-l1-一键全流程) |

> **关键区别**：功能 1、2 用的是**理想定位**（`ideal_odom:=true lio:=false`，独立测试 Nav2）；功能 4、5 用的是 **FAST-LIO2 雷达点云定位**（`lio:=true ideal_odom:=false`）。自 2026-12-12 起，功能 5（`run_mission.sh` 及全部官方预设任务 YAML）默认启用**单系统冻结先验图 `Prior-Map FAST-LIO2`**（`prior_fastlio:=true`，前端启动载入冻结 `maps/field.pcd` 到 `ikd-Tree`，`sq_dist=0.64`，零外挂后端）；同时完整保留 `--legacy-reloc`（旧双层 `FAST-LIO2 + pcd_localizer`）、`--open-loop-lio`（开环对照）与 `--ideal-odom`（理想定位对照）一键切换。`field.launch.py` 会**强制拦截**互斥定位开关，避免争抢 TF。
>
> **真车 STL 与 3D 四舵轮爬坡模型切换（2026-12-09 新增，12-10 升级四舵轮，12-14 默认切至路线 A 中前 `+16 cm / 50 cm / 10°` + `F2` 夹爪朝上平躺臂）**：在功能 1～4 的终端 1 命令末尾加上 `robot_model:=r2_real`（无重力平面）或 `robot_model:=r2_real_3d`（带重力 + 四柱物理跨台 + 四舵轮全向驱动），即可切换到真实 SolidWorks 分色车体（干净无机构边为 `+X`、右夹爪 `-Y`、左机械臂 `+Y`、后万向轮 `-X`，默认雷达**路线 A 中前正装 `x=+0.16 m, y=0.0 m`、光心高 `lidar_height:=0.50`、前倾 `lidar_pitch_deg:=10.0`**，配双关节 `F2 (180°/-45°)` 大臂水平躺平、夹爪朝上 `arm_folded:=true`，全行程物理零干涉且腾空下层电控区）：
> - 默认 **路线 A 中前 `+16 cm / 50 cm / 10°`（`G01`）**：`robot_model:=r2_real_3d`（等价 `lidar_mount:=mid_front`；宽隙对照 `G04` 用 `lidar_mount:=mid_front_53`）
> - 一键切回历史 **居中 `44 cm / 10°`（`M5`）**：`robot_model:=r2_real_3d lidar_mount:=center`（或在 `run_mission.sh` 后加 `--center-lidar`）
> - 一键切回旧 **前装 `40 cm / 15°`（`M1` 兜底）**：`robot_model:=r2_real_3d lidar_mount:=front`（或在 `run_mission.sh` 后加 `--front-lidar`，前装时跨接横担自动隐藏）
> - 一键切换 **前装 `45 cm / 15°`**：`robot_model:=r2_real_3d lidar_mount:=front_45`（任意显式传入的 `lidar_x`/`lidar_y`/`lidar_height`/`lidar_pitch_deg` 始终优先覆盖预设）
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
ros2 launch r2_nav nav2.launch.py map:="$HOME/r2_sim_ws/maps/L1.yaml" use_stvl:=true
```
> 等待终端打印 **`Managed nodes are active`**（约 3 秒）表示 Nav2 就绪。默认按地图自动选速（`speed_profile:=auto`：**L1 / L2 台上 `0.5 m/s`**、**台下 `ground.yaml` `0.8 m/s`**），也可显式传 `speed_profile:=platform|ground|fast` 覆盖；若只想测纯静态地图、不加载点云，把 `use_stvl:=true` 改成 `use_stvl:=false`。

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
ros2 launch r2_nav nav2.launch.py map:="$HOME/r2_sim_ws/maps/L1.yaml" use_stvl:=true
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
   python3 ~/r2_sim_ws/tools/view_pcd.py ~/r2_sim_ws/maps/field.pcd --pitch-deg 0 --spawn-x 0 --spawn-y 0 --lidar-z 0
   ```
   > 关闭 RViz2 窗口即自动清理后台节点。若扫图出生点不在默认的红方 L1 `(-2.2, 0.5, 1.20)`，可追加 `--spawn-x ... --spawn-y ... --lidar-z ...`。

---

<a id="功能-53d-重力爬坡与红方-l1-一键全流程"></a>

## 功能 5｜3D 重力爬坡与红方 L1 一键全流程

- **干什么**：使用带重力与简化四舵轮全向驱动的真车 3D 模型 `r2_real_3d`（默认正装居中 `44 cm / 10°` 雷达 + 右侧 3 关节可动夹爪），**彻底关闭理想定位，默认全程由单系统冻结先验图 `Prior-Map FAST-LIO2`（前端载入冻结 `maps/field.pcd` 到静态 `ikd-Tree`、`sq_dist=0.64`，并启用 `preprocess.cpp` 车体/抱石动态包络盒过滤，零外挂重定位后端）闭环驱动**，在 RViz2 中同屏呈现浅青灰先验场地骨架（`/prior_pcd_map`）与亮橙色实时雷达扫描（`/cloud_registered`；看图模式已停发 `/Laser_map` 累加拖尾）：
  - **默认全流程（`demo.yaml`）**：红方启动区 `(-4.35, -5.15)` 直线离框 → 地面 `ground.yaml` Nav2 绕行西走廊至西坡底并转向 `yaw=0°` → `MODE_ALIGN` 锁 `yaw=0°` 四舵轮侧爬 `9.73°` 西坡至传递区 → 传递区正向直开过 `1.00 m` 开口入 L1 观察位 → 自动切封口 `L1.yaml` + 清代价地图 + 限速降至 `0.50 m/s` → 红方 L1 全域 9 点环巡回观察位（不上 L2）。
  - **3D 物理双公共区落石得分（`dual_shared_place.yaml`）**：在上述上坡基础上，完成两次交接区朝南 `-90°` 抓石并先后在南/北公共建造区红方无越线精准落石得分（37 步），全程由 `sim_manipulator.py` 同步热更新 `/laser_mapping` 与 `/cloud_filter` 动态包络盒。
  - **L1 ↔ L2 四柱真实物理双向跨台（`climb_l2_quick.yaml` / `climb_l2.yaml`）**：`r2_real_3d` 拆分出 4 根独立齿条立柱（Z 轴 `prismatic` 关节 + 力控 PI 与 `240 N·s/m` 隐式粘性阻尼）并采用偏 `-X` 配重（空载/单石/双石质心稳落于后舵轮 `-0.1865 m` 与辅助万向轮 `-0.343 m` 之间），全程保持 `-X` 辅助小轮朝向 L2 内侧、由 `sim_climber.py` 严格消费估计定位 `/localization/odom` 与 `McuAction.LIFT` 互锁完成 300 mm 台阶双向物理顶升跨台与 L2 绿框落石得分。

### 方式 A：单终端一键运行全流程（推荐）

打开上位机任意 **1 个新终端**直接执行（脚本内部会自动 `source ~/r2_sim_ws/scripts/activate_ros.sh`，并自带 FastDDS 生命周期丢包自动重试保护与主流程日志留存，无需手工先 `source`）：

```bash
# 1. 桌面默认模式：打开 Gazebo + 3D 点云 RViz2（sim_lio_nav.rviz），运行 demo.yaml
bash ~/r2_sim_ws/scripts/run_mission.sh

# 2. 跑完不自动关窗（推荐观察先验 field.pcd 与实时点云贴合及最终车体位姿）：结束后按回车再关闭
bash ~/r2_sim_ws/scripts/run_mission.sh --keep-open

# 3. 3D 物理全流程：南/北双公共区落石得分与 500 mm 绿框四顶角审计
bash ~/r2_sim_ws/scripts/run_mission.sh --mission ~/r2_sim_ws/config/missions/dual_shared_place.yaml --keep-open

# 3b. L1 <-> L2 四柱物理双向跨台快速验收（8 步）与完整抱石上 L2 绿框得分再下回 L1（27 步）
bash ~/r2_sim_ws/scripts/run_mission.sh --mission ~/r2_sim_ws/config/missions/climb_l2_quick.yaml --keep-open
bash ~/r2_sim_ws/scripts/run_mission.sh --mission ~/r2_sim_ws/config/missions/climb_l2.yaml --keep-open

# 4. 仅开 Gazebo 窗口，不开 RViz2（更省显存/CPU）
bash ~/r2_sim_ws/scripts/run_mission.sh --no-rviz --keep-open

# 5. 在 9.73° 斜坡中段切 STOP 驻停 2 秒，演示重力下不溜坡后再继续侧爬
bash ~/r2_sim_ws/scripts/run_mission.sh --mid-hold 2.0 --keep-open

# 6. SSH 无桌面自动验收：无窗口跑完全程并打印完整 JSON 报告（含逐点真值误差审计）
bash ~/r2_sim_ws/scripts/run_mission.sh --headless

# 7. 可选对照开关：切回旧双层 pcd_localizer / 切回前装 40 cm 15° 雷达 / 开环 FAST-LIO2 / 理想定位 / 正爬
bash ~/r2_sim_ws/scripts/run_mission.sh --legacy-reloc --keep-open
bash ~/r2_sim_ws/scripts/run_mission.sh --front-lidar --keep-open
bash ~/r2_sim_ws/scripts/run_mission.sh --open-loop-lio --keep-open
bash ~/r2_sim_ws/scripts/run_mission.sh --ideal-odom --keep-open
bash ~/r2_sim_ws/scripts/run_mission.sh --front-climb --keep-open
```

### 怎么看过程与结果
1. 启动后等待 FAST-LIO2 完成 IMU 初始化、先验 `maps/field.pcd` 静态 `ikd-Tree` 构建（约 5 秒）及 Nav2 激活，随后打开 3D 视角的 `sim_lio_nav.rviz`：可实时看到**浅青灰半透明先验点云地图 `/prior_pcd_map`**、**亮橙色 `/cloud_registered` 实时扫描**严丝合缝贴合其上，以及蓝线 `/path`、二维 `/map`、代价地图、绿色全局路径与青色车体足迹（按住鼠标左键可自由旋转 3D 视角；看图模式停发 `/Laser_map` 避免拖尾遮挡）。
2. 车体先从红方启动区直线北移离框，经 `ground.yaml` Nav2 绕西走廊到达西坡底 `(-3.50, 3.30)` 后转向 **`yaw=0°`**；随后四舵轮全转向南侧爬上 `9.73°` 西坡，停稳后正向直开入红方 L1 观察位。
3. 进 L1 后，RViz2 里的二维地图**自动由 `ground.yaml` 刷新为封死坡道口的 `L1.yaml`**，限速降回 `0.50 m/s`，按所选 YAML 执行 L1 环巡或抓石叠塔任务。
4. **最新实测基线（2026-12-13）**：居中 `44 cm / 10°` + `Prior-Map FAST-LIO2` + 动态包络盒 + 四柱力控 PI 跨台在上位机3 域 `87` 无头验收全部通过：① `climb_l2_quick.yaml` 8/8 步通关（`58.66 s`，上 L2 `z=0.898 m` 误差 `0.39 cm`，下 L1 `z=0.599 m` 误差 `0.34 cm`，终值误差 `0.14 cm / 0.07°`）；② `climb_l2.yaml` 27/27 步通关（`137.40 s`，抱 `1.2 kg` 地石物理上 L2 `z=0.898 m` / 最大倾角 `10.45°` / 误差 `0.28 cm`，L2 西北绿框 `(-1.25, +1.25)` 对位 `0.08 cm`、落石 **`[绿框内得分 余量 +2.82 cm / 顶高 1.250 m]`**，镜像下回 L1 `z=0.600 m` / 最大倾角 `9.09°`）；③ 既有 37 步 `dual_shared_place.yaml` 防退化回归通关（`141.78 s`，南/北绿框得分余量 `+0.85 / +4.04 cm`，终值误差 `1.00 cm`）。旧双层 `--legacy-reloc` 历史对照基线与 `quick.yaml`（`44.90 s`）完整保留。日志与 JSON 报告留存于 `/tmp/r2_sim_mission/`（含 `smoke.log` 与 `smoke_progress.log`）。
5. **随时中断**：在当前终端按 `Ctrl+C`，脚本会自动回收 Gazebo、FAST-LIO2、Nav2 和 RViz2 全部进程组，不留残留。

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

雷达光心默认位于本次轮下水平行驶面上方 **`0.60 m`**（`r2_real` / `r2_real_3d` 默认居中 **`0.44 m / 10°`**，`lidar_mount:=front` 为前装 `0.40 m / 15°`），换层时同时传该层的平面坐标和 `surface_z`（绝对高度仍可用 `spawn_z` 覆盖）：

| 目标层 | 终端 1 追加参数 | 对应雷达光心场地 Z（`mid360` 默认） | 功能 1/2 终端 2 配套地图 |
| --- | --- | :---: | --- |
| **红方 L1（默认）** | 无需追加（默认 `-2.2, 0.5, surface_z:=0.60`） | `1.20 m` | `maps/L1.yaml` |
| **红方 L1 窄口专项测试** | 无需追加（或出生在传递区附近） | `1.20 m` | `maps/L1_open.yaml` |
| **红方 L2（3×3 m）** | `spawn_x:=-0.8 spawn_y:=-0.8 surface_z:=0.90` | `1.50 m` | `maps/L2.yaml` |
| **地面区（进场/扫图/3D 爬坡）** | `spawn_x:=-4.35 spawn_y:=-5.15 surface_z:=0.0` | `0.60 m` | `maps/ground.yaml`（3D 爬坡请用功能 5 或加 `robot_model:=r2_real_3d`） |

### 2. 二维导航图与三维场地先验点云图（`.pcd`）说明与重生成

| 地图文件 | 适用场景 | 边界处理 |
| --- | --- | --- |
| `maps/L1.yaml` | **L1 正式巡航（默认）** | 台沿内缩涂黑 + **坡道/传递区口彻底封死**（满足规则上台后不回地面） |
| `maps/L1_open.yaml` | L1 过 `1.00 m` 窄口专项测试 | 打通红/蓝方 `1.00 m` 传递区开口，用于测矩形足迹过窄口 |
| `maps/L2.yaml` | L2 台面巡航 | 仅 `3×3 m` 顶面空闲，四周悬崖与中央圆柱 `(0,0)` 涂黑 |
| `maps/ground.yaml` | 地面进场地图（功能 5 初始加载） | 地面→坡道→传递区→L1 打通，坡道外悬崖与南侧楼梯涂黑 |
| `maps/field.pcd` | **三维场地先验点云图** | 原点位于场地最中心 `(0,0,0)`、`z=0` 为地面顶面、`yaw=0°`；默认 `0.02 m` 分辨率、光滑圆柱（`r=0.135 m`）与实心斜坡 `<polyline>` 三棱柱、外法向剔除地下与贴合内表面；PCL v0.7 `DATA binary` `xyzi`（`379,796` 点 / `5.80 MB`；竖直面 `intensity=100`，水平/斜面 `50`） |

> 提示：`maps/field.pcd` 仅用于仿真定位基准（免手工标定 `T_map_pcd`）与二维/三维图件对齐核对；真实比赛因场地搭建公差及场外墙体/观众席远景，仍须赛前用真实 MID-360 实地扫图。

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
ros2 service call /map_server/load_map nav2_msgs/srv/LoadMap "{map_url: '$HOME/r2_sim_ws/maps/L2.yaml'}"
ros2 service call /global_costmap/clear_entirely_global_costmap nav2_msgs/srv/ClearEntireCostmap '{}'
ros2 service call /local_costmap/clear_entirely_local_costmap nav2_msgs/srv/ClearEntireCostmap '{}'

# 开关右侧（-Y）350 mm 抱石包络盒（FAST-LIO2 与 Nav2 STVL 均支持热调；3D 物理任务由 sim_manipulator 自动联动）
ros2 param set /laser_mapping envelope.block_box "[-0.25, 0.25, -0.73, -0.23, 0.03, 0.88]"
ros2 param set /laser_mapping envelope.carrying_block true
ros2 param set /cloud_filter block_box "[-0.25, 0.25, -0.73, -0.23, 0.03, 0.88]"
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

# 附录：目录结构与技术原理

## 附录 A：文件与构建位置

上位机运行目录为 `/home/rc/r2_sim_ws`：

| 相对路径 | 职责 |
| --- | --- |
| [`worlds/nvwa_v3.sdf`](worlds/nvwa_v3.sdf) | 女娲补天竞技赛 V3 固定几何与地面标识（原点在场地中心，X 东、Y 北、Z 上） |
| [`models/`](models/README.md) | 简化模型 `mid360.sdf`、标准 350 mm 物理刚体地石 `earth_block.sdf` 与真车 SW 分色模型 `r2_real/{r2_real.sdf, r2_real_3d.sdf, meshes/*.stl}`（2026-12-13 已按最新 `stl2` 更新 17 组网格，含 4 柱独立升降立柱、底盘腹下被动辅助爬升小轮 `aux_leg`（无第 5 电机不挡雷达）、50 件新版天石夹爪机械臂与 3 关节可动地石夹爪） |
| [`config/field_bridge.yaml`](config/field_bridge.yaml) | Gazebo ↔ ROS 2 基础话题桥接（含地石时由 `field.launch.py` 自动追加夹爪 3 关节与各块地石 `odom/state/attach/detach` 桥接） |
| [`config/mid360_fastlio.yaml`](config/mid360_fastlio.yaml) | 功能 4 / 5 中 FAST-LIO2 的话题、点云滤波与零外参配置 |
| [`config/sim_lio_nav.rviz`](config/sim_lio_nav.rviz) / [`config/pcd_viewer.rviz`](config/pcd_viewer.rviz) | 3D 点云导航综合视图（`/prior_pcd_map` + `/Laser_map` + `/cloud_registered` + `/map`） / `view_pcd.py` 回看视图 |
| [`launch/field.launch.py`](launch/field.launch.py) | 统一仿真启动入口（按参数切换功能 1～5、支持 `lidar_mount:=center\|front\|front_45`、`envelope_crop:=auto\|true\|false`、`lio_odom_bridge:=true`、`prior_fastlio:=true`、`prior_pcd_reloc:=true`、四舵轮驱动与域隔离） |
| [`scripts/activate_ros.sh`](scripts/activate_ros.sh) / [`scripts/build_ros.sh`](scripts/build_ros.sh) / [`scripts/run_mission.sh`](scripts/run_mission.sh) / [`scripts/edit_mission.sh`](scripts/edit_mission.sh) | 环境加载 / 插件隔离构建 / 统一 YAML 任务一键运行（支持 `--front-lidar` / `--legacy-reloc` 对照切换） / 可视化任务工作台启动 |
| [`tools/gen_2d_maps.py`](tools/gen_2d_maps.py) / [`tools/gen_field_pcd.py`](tools/gen_field_pcd.py) / `maps/` | 从 `nvwa_v3.sdf` 导出 `ground`/`L1`/`L2`/`L1_open` 二维占据图、`waypoints.yaml` 与标准先验点云 `maps/field.pcd` |
| [`tools/sim_ideal_odom.py`](tools/sim_ideal_odom.py) / [`tools/lio_odom_bridge.py`](tools/lio_odom_bridge.py) / [`tools/pcd_localizer.py`](tools/pcd_localizer.py) / [`tools/sim_swerve_drive.py`](tools/sim_swerve_drive.py) / [`tools/sim_manipulator.py`](tools/sim_manipulator.py) / [`tools/patch_fastlio_envelope.py`](tools/patch_fastlio_envelope.py) | 理想定位适配 / FAST-LIO2 6-DoF 里程计桥接（含 `/localization/odom` 与 `/prior_pcd_map` 可视化） / 旧双层先验 `field.pcd` 4-DoF 重定位 / 简化四舵轮逆运动学 / 右侧夹爪与 3D 地石抓放（同步热更新 `/laser_mapping` 与 `/cloud_filter` 包络盒）、500 mm 绿框得分与叠塔审计 / `FAST_LIO_ROS2` 包络盒补丁脚本 |
| [`tools/mission_runner.py`](tools/mission_runner.py) / [`tools/mission_editor_server.py`](tools/mission_editor_server.py) / [`tools/mission_editor.html`](tools/mission_editor.html) | 统一 YAML 任务执行器（支持 `grab_block`/`place_block`/`lift_claw`/`deliver_block` 与精对位 `tol_xy_m`/`tol_yaw_deg`）、本机回环工作台服务与单页可视化场地任务编辑器 |
| `config/missions/{demo,quick,build,build_tower,dual_shared_place,stress}.yaml` | 预设仿真任务配置文件（默认居中 `44 cm / 10°` + 冻结先验图 `prior_fastlio`；顶部注释详述目标、路线与参数） |
| [`tools/nav_ab_smoke.py`](tools/nav_ab_smoke.py) / [`tools/ramp_entry_smoke.py`](tools/ramp_entry_smoke.py) / [`tools/teleop.py`](tools/teleop.py) / [`tools/lio_error.py`](tools/lio_error.py) / [`tools/view_pcd.py`](tools/view_pcd.py) | 自动验收脚本、键盘控制、SE(3) 实时误差统计与 PCD 回看工具 |

上位机 MID-360 扫描插件构建于 `~/r2_sim_ws/install/`（重编命令：`bash ~/r2_sim_ws/scripts/build_ros.sh --packages-select livox_mid360_gz_sim`）；FAST-LIO2 独立构建于 `~/lio_ws/install/`；`r2_nav` / `r2_mcu` 等业务包构建于 `~/r2_ws/install/`。

## 附录 B：MID-360 仿真插件与数据流

1. **非重复扫描模拟**：使用固定版本 [`livox_mid360_gz_sim`](https://github.com/jongbob1918/livox_mid360_gz_sim_ros2/tree/f098433a5d662041392d45dee75df1a6b05c74b9)，按 `mid360-real-centr.csv`（800,000 条射线图案）以 10 Hz、每帧采 10,000 条射线与 SDF 碰撞体求交，直接发布 `livox_ros_driver2/msg/CustomMsg`（`/livox/lidar`）、`PointCloud2`（`/livox/lidar/points`）和真值 `/sim/ground_truth/odometry`。
2. **速度与定位数据流**：
   - **功能 1 / 2（Nav2 理想定位）**：`controller_server → /cmd_vel_nav_raw → velocity_smoother → /cmd_vel_nav → r2_mcu → /sim/chassis/cmd_vel → Gazebo`；反馈由 `/sim/chassis/odom → sim_ideal_odom.py → /odom + TF` 闭环。
   - **功能 5（默认：单系统冻结先验图 `Prior-Map FAST-LIO2` + 预处理动态包络盒 + 居中 `44 cm / 10°` 雷达 + 四舵轮侧爬）**：`r2_real_3d` 经 `r2_mcu → /sim/chassis/cmd_vel → sim_swerve_drive.py → /sim/swerve/{fl,fr,rl,rr}/{steer,wheel}_cmd → Gazebo` 驱动四舵轮；定位完全不消费真值，`fastlio_mapping` 启动一次将 `maps/field.pcd` 变换至 `camera_init` 构建并冻结 `ikd-Tree`（`prior.freeze_map:=true`、`prior.voxel_size:=0.05`、`prior.max_match_sq_dist:=0.64`、停发 `/Laser_map` 累加拖尾，零外挂后端），并在 `preprocess.cpp` 入口通过车体/抱石包络盒（`envelope_crop:=auto`）过滤跟车移动的车架与抱持地石（`sim_manipulator` 在抓起/升降过渡/落放/释放时热更新 `/laser_mapping` 与 `/cloud_filter`，保留车外交接区与已建石塔点云）；`lio_odom_bridge.py` 转换发布静态 `map→odom`、动态 `odom→base_link`、`/odom`、`/localization/odom` 及一次性 `/prior_pcd_map` 可视化；追加 `--legacy-reloc` 可一键切回旧双层 `FAST-LIO2 + pcd_localizer` 对照。
   - **功能 4（FAST-LIO2 扫图）**：`teleop.py → /sim/mid360/cmd_vel → Gazebo`；`prior.freeze_map` 默认 `false` 保持标准建图与 `/Laser_map` 输出，FAST-LIO2 消费 `/livox/lidar` 与 `/livox/imu` 发布 `/Odometry`，`lio_error.py` 独立对齐真值统计误差。
3. **当前已验证基线与已知边界**：
   - **已验证（2026-12-12 居中 `44 cm / 10°` + 冻结先验图 `Prior-Map FAST-LIO2` + 预处理动态包络盒）**：`dual_shared_place.yaml`（37 步 `139.56 s` 全通关）：出生点 → 侧爬西坡 → 两次交接区朝南 `-90°` 正交抓石定位真值误差 **`0.62 / 0.36 cm`**，**南公共区**落放 `(-0.0094, -2.681)`（**`[绿框内得分 余量 +1.06 cm]`**），**北公共区**落放 `(-0.0132, +2.6911)`（**`[绿框内得分 余量 +4.35 cm]`**）；定点双工况点云实测确认抱石巡航（`163.1` 点/帧）与高举二层（`1166.2` 点/帧）在 `FAST-LIO2` 输出中均严格滤至 **`0.0` 点/帧**，抓前与释放后车外地石保留 **`16.8 / 17.2` 点/帧**，看图模式 `/Laser_map = 0`（扫图模式正常发 `13` 帧），零残留；旧方案并存回归 `quick.yaml --legacy-reloc`（`44.90 s`、终点 `1.46 cm`）与 `--front-lidar`（`44.69 s`）均通过。历史基线另含 `demo.yaml`、`build.yaml` 及 `build_tower.yaml`（28 步双层红石塔顶高 `0.950 / 1.300 m`、倾角 `0.00°`）。
   - **待推进项**：实机落地冻结先验图前须补齐开机静置粗对齐（消除人工摆车 `5–10 cm / 3–5°` 初值偏置）与赛前扫图去人墙/动态物/调平流程；另当前 115° 估算折臂 `arm_folded.stl` 穿过车体中心 `z ∈ [0.382, 0.482] m` 与居中雷达视觉重叠（`arm_open.stl` 完全净空），待与机械组核对实车折臂空间；STVL 绕塔避障、`r2_task` 动作超时重试与真实舵轮转舵动力学待后续补齐。
