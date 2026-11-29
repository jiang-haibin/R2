# yolo_ws/models — 模型权重与 NCNN 导出说明

按仓库轻量管理规范，PyTorch `.pt` 原始权重与导出的 NCNN `.bin` 二进制文件不纳入 Git 跟踪（正式比赛模型建议统一按版本归档于 `~/robot_data/models/` 并在配置中指定路径）。

## 快速生成测试模型（链路自检）

在已完成 `setup_environment.sh` 初始化的上位机上，可将测试或比赛 `.pt` 权重导出为 Radeon 780M Vulkan GPU FP16 所需的 NCNN 模型目录（含 `model.ncnn.param`、`model.ncnn.bin`、`metadata.yaml`）：

```bash
source ~/yolo_ws/scripts/activate_ncnn.sh
python ~/yolo_ws/scripts/export_model.py --weights ~/robot_data/models/yolov8n.pt --output ~/yolo_ws/models/
```

详细参数说明见 [`../docs/technical_guide.md`](../docs/technical_guide.md)。
