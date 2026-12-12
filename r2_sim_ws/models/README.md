# R2 仿真车型模型说明（`r2_sim_ws/models/`）

本目录存放 Gazebo Fortress 仿真使用的全部 R2 车型 SDF 与轻量化三维网格，启动时通过 `field.launch.py` 的 `robot_model` 参数切换：

| 文件 / 目录 | `robot_model` 参数 | 说明 |
| --- | --- | --- |
| [`mid360.sdf`](mid360.sdf) | `mid360` | 简化平面无重力底盘 + 虚拟 MID-360 与 200 Hz IMU，用于快速基础测试 |
| [`r2_real/r2_real.sdf`](r2_real/r2_real.sdf) | `r2_real` | 基于机械组真实 SolidWorks 装配体导出的无重力平面分色模型，默认 **MID-360 正装居中 `44 cm / 10°`**（附跨接左右主框纵梁的支架横担），支持 `lidar_mount:=center\|front\|front_45`、`lidar_x/y/height/pitch_deg`、`arm_folded`、`with_block` 参数化切换 |
| [`r2_real/r2_real_3d.sdf`](r2_real/r2_real_3d.sdf) | `r2_real_3d` | **默认完整仿真车型**：在真实装配体网格基础上启用重力、实测四舵轮位置 `(±0.1865, ±0.178) m` 的 4 舵向 + 4 驱动轮全向驱动关节、弹性后万向轮碰撞、**MID-360 正装居中 `44 cm / 10°` 默认支架**（支持 `lidar_mount:=front` 一键切回前装 `40 cm / 15°`）、**右侧 3 关节可升降/对开地块夹爪**（`claw_lift_joint` + 双夹指 `prismatic` 关节）、按需动态注入的 `DetachableJoint` 吸附插件与 3D 里程计 |
| [`earth_block.sdf`](earth_block.sdf) | — | **标准 350 mm 物理刚体地石模板**：`0.35 × 0.35 × 0.35 m`、`1.2 kg`、单一 `<box>` 高摩擦高阻尼碰撞体（实时进入 MID-360 射线扫描）与 15 Hz `OdometryPublisher`，支持开局不生成、由任务引擎按需动态 `create` 出现 |
| `r2_real/meshes/*.stl` | — | 清洗导出的 11 组二进制 `.stl`（总计 `68,745` 面 / `3.28 MB`：基础 7 组 `chassis`、`pillars`、`arm_base`、`arm_folded`、`arm_open`、`claw`、`casters`，以及供 `r2_real_3d` 可动夹爪使用的 4 组拆分件 `claw_frame`、`claw_base`、`claw_finger_neg_x`、`claw_finger_pos_x`） |

> **关于原始 CAD 文件**：原始机械组 SolidWorks 装配体（`.STEP` 及 1,263 个散件 `.STL`，约 `294 MB`）体积过大不纳入 Git；如需在机械结构改版后重新生成轻量化分色网格，使用 [`../tools/export_r2_real_meshes.py`](../tools/export_r2_real_meshes.py) 导出更新 `r2_real/meshes/` 即可。
