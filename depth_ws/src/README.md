# depth_ws/src — Orbbec 深度相机驱动放置说明

`OrbbecSDK_ROS2` 包含多平台预编译动态库（`libOrbbecSDK.so*`）与全系列相机三维网格模型（约 101 MB），不直接混入本轻量代码仓库。

## 版本基线与部署步骤

- **已验证驱动版本**：`OrbbecSDK_ROS2 v1.5.15`（内置 `OrbbecSDK 1.10.35`）
- **目标放置路径**：`~/depth_ws/src/OrbbecSDK_ROS2`（包含 `orbbec_camera`、`orbbec_camera_msgs`、`orbbec_description` 三个子包）

将对应版本的 `OrbbecSDK_ROS2` 放置到本目录后，安装 udev 规则（USB ID `2bc5:060e` / `2bc5:050e` 赋予 `plugdev` 组 `0660` 权限），随后执行隔离编译：

```bash
bash ~/depth_ws/scripts/build_ros.sh
```

日常取流与验证方法详见 [`../README.md`](../README.md) 与 [`../USAGE.md`](../USAGE.md)。
