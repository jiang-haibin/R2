# R2 仿真动作积木库（`config/missions/action/`）

本目录将 `demo2.yaml` 拆分为 7 个可独立校验、可单独调试、也可自由拼装的动作积木 YAML。

## 积木清单与衔接位姿

| 积木文件 | 步数 | 入口位姿 / 前置条件 | 出口位姿 / 状态 |
| :--- | ---: | :--- | :--- |
| `01_start_to_l1.yaml` | 6 | 地面红方起点 `(-4.35, -5.15, z=0.0, yaw=90°)` | L1 西廊 `(-2.25, -1.30, z=0.60, yaw=0°)`，已切 `L1.yaml` |
| `02_deliver_dual_west.yaml` | 1 | 车已在 L1（不占西传递区） | 西交接区 `(-3.20, -1.30)` 紧叠生成 `earth_block_1/2` |
| `03_l1_grab_dual_west.yaml` | 6 | L1 西廊 `(-2.25, -1.30, z=0.60)`，交接区已有双石 | 西廊中线 `(-2.25, -1.25, yaw=-90°)`，**零位不抬底盘**抱双石 |
| `04_l1_place_dual_l2_sw.yaml` | 8 | 西廊中线 `(-2.25, -1.25)`，右爪已抱双石 | 西廊中线 `(-2.25, -1.25, yaw=+90°)`，L2 西南绿框建成 2 层塔，四柱归零 |
| `05_l1_climb_l2_west.yaml` | 5 | L1 西廊空车、四柱归零 | L2 西沿内侧 `(-0.92, 0.00, z=0.90, yaw=180°)`，已切 `L2.yaml` |
| `06_l2_patrol_avoid_sw.yaml` | 12 | L2 西沿内侧 `(-0.92, 0.00, z=0.90)` | L2 西中段正视中央柱 `(-0.98, 0.00, z=0.90, yaw=0°)`（全程避西南塔） |
| `07_l2_descend_l1_west.yaml` | 5 | L2 西中段 `(-0.98, 0.00, z=0.90, yaw=0°)` | L1 西廊 `(-2.13, 0.00, z=0.60, yaw=180°)`，已切回 `L1.yaml` |

## 两种搭积木用法

### 方式 A：YAML 内用 `type: include` 直接拼装（推荐命令行/复用）

参考上级目录的 `demo2_blocks.yaml`，在任意任务 YAML 的 `steps` 中写：

```yaml
steps:
  - type: include
    file: action/01_start_to_l1.yaml
  - type: include
    file: action/02_deliver_dual_west.yaml
  - type: include
    file: action/03_l1_grab_dual_west.yaml
  # 可选 prefix 字段给展开后的步骤统一加前缀：
  # - type: include
  #   file: action/06_l2_patrol_avoid_sw.yaml
  #   prefix: 第1圈
```

`mission_runner.py` 会在加载时按顺序递归展开各积木的 `steps` 并自动合并所引用的 `sim.blocks`（自动忽略子文件中的开局 `spawn_on_start`，防止堵坡）。

### 方式 B：网页任务工作台（`mission_editor.html`）点击「+追加」可视化拼接

1. 在工作台面板 3 将目标目录切换到 `~/r2_sim_ws/config/missions/action`；
2. 对第一块积木点 **「导入」**（设好起点与初始地图），对后续要拼的积木依次点 **「+追加」**；
3. 拼完后把目标目录切回 `~/r2_sim_ws/config/missions`，填入新文件名点击一键导出即可。
