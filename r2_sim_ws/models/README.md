# R2 仿真车型模型说明（`r2_sim_ws/models/`）

本目录存放 Gazebo Fortress 仿真使用的全部 R2 车型 SDF 与轻量化三维网格，启动时通过 `field.launch.py` 的 `robot_model` 参数切换：

| 文件 / 目录 | `robot_model` 参数 | 说明 |
| --- | --- | --- |
| [`mid360.sdf`](mid360.sdf) | `mid360` | 简化平面无重力底盘 + 虚拟 MID-360 与 200 Hz IMU，用于快速基础测试 |
| [`r2_real/r2_real.sdf`](r2_real/r2_real.sdf) | `r2_real` | 基于机械组真实 SolidWorks 装配体导出的无重力平面分色模型，默认 **MID-360 正装居中 `44 cm / 10°`**（附跨接左右主框纵梁的支架横担），支持 `lidar_mount:=center\|front\|front_45`、`lidar_x/y/height/pitch_deg`、`arm_folded`、`with_block` 参数化切换 |
| [`r2_real/r2_real_3d.sdf`](r2_real/r2_real_3d.sdf) | `r2_real_3d` | **默认完整仿真车型**：基于最新 `stl2` 真实装配体网格启用重力、**居中重心（`x_cg ≈ +0.002 m`，彻底取消旧版偏后配重）**、**4 根独立齿条升降主立柱**（`{fl,fr,rl,rr}_leg_joint` 行程 `[-0.392, +0.020] m`，力控 PI `p=3000 / i=2000 / d=0` + DART 隐式阻尼 `240 N·s/m`）、**底盘腹下偏前固连被动 85 全向辅助爬升小轮**（2026-12-13 按用户确认取消齿轮升降立柱与 3508 电机，改由 `chassis_link` 下离地 `+3.0 mm` 的低摩擦碰撞球 `aux_support_wheel_collision` 平地零抢载、跨台微倾 `0.6°` 自然稳托居中重心且完全不挡激光）、实测四舵轮全向驱动关节、与四轮共面 `Z=0` 的低摩擦后万向轮、**MID-360 正装居中 `44 cm / 10°` 默认支架**（支持 `lidar_mount:=front` 一键切回前装）、**右侧固连底盘的平行对开地块夹爪**（`claw_lift_joint` 为 `fixed`，竖直高度完全由四柱抬升底盘驱动）、按需动态注入的 `DetachableJoint` 吸附插件与 3D 里程计 |
| [`earth_block.sdf`](earth_block.sdf) | — | **标准 350 mm 物理刚体地石模板**：`0.35 × 0.35 × 0.35 m`、`1.2 kg`、单一 `<box>` 高摩擦高阻尼碰撞体（实时进入 MID-360 射线扫描）与 15 Hz `OdometryPublisher`，支持开局不生成、由任务引擎按需动态 `create` 出现 |
| `r2_real/meshes/*.stl` | — | 清洗导出的 17 组二进制 `.stl`（2026-12-13 已按最新 `stl2` 装配体更新，共 `121,145` 面 / `5.78 MB`：基础 7 组 `chassis`、`pillars`、`arm_base`、`arm_folded`、`arm_open`（含 50 件新版天石旋转夹爪机械臂）、`claw`、`casters`，底盘腹下被动 85 全向辅助爬升小轮 `aux_leg`（已剔除原中置第 5 腿 109 个齿轮/电机/滑车/长立柱件，轮底自动收平至 `+6.0 mm`、顶高仅 `91 mm` 藏于大玻纤板下不挡雷达），供 `r2_real_3d` 可动夹爪使用的 4 组拆分件 `claw_frame`、`claw_base`、`claw_finger_neg_x`、`claw_finger_pos_x`，以及供四柱物理跨台使用的 5 组拆分件 `pillars_fixed`、`leg_fl`、`leg_fr`、`leg_rl`、`leg_rr`；已自动剔除机械原图自带的旧前装雷达/支架件与 `SKY-1` 参考天石） |

> **关于原始 CAD 文件**：原始机械组 SolidWorks 装配体（`.STEP` 及千余个散件 `.STL`）体积过大不纳入 Git；如需在机械结构改版后重新生成轻量化分色网格，使用 [`../tools/export_r2_real_meshes.py`](../tools/export_r2_real_meshes.py)（同时兼容旧版 `R2半成品` 与新版 `stl2` 命名，自动标定四舵轮原点并剔除旧雷达/支架件与 `SKY-1`）导出更新 `r2_real/meshes/` 即可。
