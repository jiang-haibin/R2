# 交互式可视化工具与演示页

本目录集中存放项目中的纯前端交互页（浏览器直接双击打开即可使用，零外部依赖）；另附两项工作空间内置的 Web 工作台入口。

## 静态交互页（`docs/interactive/`）

| 文件 | 用途说明 |
| --- | --- |
| [`progress.html`](progress.html) | 视觉组五大板块进度看板，记录各任务状态、依赖关系与当前卡点 |
| [`serial_explorer.html`](serial_explorer.html) | R2 双向串口协议实验室：逐字节拆包 15B 速度帧 / 19B 状态帧、实时重算 CRC 与机构动作演示 |
| [`mid360_fov.html`](mid360_fov.html) | R2 最新机械改图交接单（2026-12-14 路线 A 定型版：中前 500mm/10° 雷达支架、不动臂 F2 平躺、腹下被动 85 小轮与原图 stl2 待拆对照） |
| [`nav_sandbox.html`](nav_sandbox.html) | 全流程多坐标系交互沙盘（`map`/`odom`/`base_link`/`mid360` 坐标链与重定位拉回演示） |
| [`dependency_dag.html`](dependency_dag.html) | R2 扫图 → 定位 → Nav2 → `r2_mcu` 节点与话题/TF 依赖拓扑图 |
| [`vision_mindmap.html`](vision_mindmap.html) | 视觉识别与末段精对位方案思维导图 |

## 工作空间内置交互工具（需配后端服务）

| 文件 | 启动脚本 | 用途说明 |
| --- | --- | --- |
| [`r2_sim_ws/tools/mission_editor.html`](../../r2_sim_ws/tools/mission_editor.html) | `bash ~/r2_sim_ws/scripts/edit_mission.sh` | 仿真场地任务可视化编辑器：拖拽航点、查看雷达视野与右爪边、安全余量预警与双向 YAML 导入/导出 |
| [`r2_ws/src/r2_start/web/index.html`](../../r2_ws/src/r2_start/web/index.html) | `ros2 launch r2_start comm.launch.py monitor:=true` | 上位机轻量运行监控网页：实时查看 `r2_mcu` 状态、模式与速度指令 |
