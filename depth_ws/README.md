# DaBai 深度相机功能包：上位机3部署记录

日常启动、深度读取、点云显示与关闭方法见 [使用说明](USAGE.md)。

2026-10-01，已在上位机3（Ubuntu 22.04 x86_64 / ROS 2 Humble）完成构建和普通用户取流验收。工作空间为 `/home/rc/depth_ws`。

> **环境加载约定（2026-11-25 更新）**：上位机 `~/.bashrc` 保持干净不自动叠加工作空间，新终端统一通过 `source ~/depth_ws/scripts/activate_ros.sh`（或直接运行已封装环境的 `start_camera.sh`）加载相机包。

## 启动与读取

在上位机终端1执行：

```bash
bash ~/depth_ws/scripts/start_camera.sh
```

在上位机终端2执行：

```bash
source ~/depth_ws/scripts/activate_ros.sh
/usr/bin/python3 ~/depth_ws/scripts/depth_read.py
```

使用系统 Python，避免推理虚拟环境或 Conda 覆盖 ROS 的 Python 依赖。相机以前台方式运行，按 Ctrl+C 结束。本次验收完成后，相机已停止，设备已释放。

默认固定本机相机序列号 `AU1472200CR`，输出彩色和原始深度，关闭 IR 与点云。需要点云时：

```bash
bash ~/depth_ws/scripts/start_camera.sh enable_point_cloud:=true
```

更换相机后，可用 `DEPTH_CAMERA_SERIAL=新序列号 bash ~/depth_ws/scripts/start_camera.sh` 指定新设备。脚本已与实机链路对齐默认 `ROS_DOMAIN_ID=81`、`ROS_LOCALHOST_ONLY=1`（支持外部环境变量覆盖）。历史独立验收曾使用隔离的 `ROS_DOMAIN_ID=91`。

## 交接来源与构建

源码基于队内交接的 `OrbbecSDK_ROS2`（`v1.5.15` / `OrbbecSDK 1.10.35`），保留 `getSafeCameraParam()` 等适配修改（源码放置说明见 [`src/README.md`](src/README.md)）。活动源码中 235 个文件的 SHA256 与交接清单匹配，未用上游代码替换。

| 项目 | 已核验结果 |
| --- | --- |
| 相机 | 交接称 DaBai DC1；实机SDK返回 DaBai |
| 序列号 / 固件 | AU1472200CR / RD2434，与交接一致 |
| USB | 2bc5:060e 深度、2bc5:050e 彩色；USB 2.0 |
| 驱动 / SDK | OrbbecSDK_ROS2 1.5.15 / OrbbecSDK 1.10.35 |
| ROS功能包 | orbbec_camera_msgs、orbbec_description、orbbec_camera，全部构建成功 |
| 构建耗时 | 46.3秒，Release，系统ROS/Python环境 |
| 依赖检查 | 驱动与SDK无缺失动态库；dpkg审计和apt依赖检查通过 |

新增 13 个缺少的系统依赖，未升级或移除已有包（完整清单留存于上位机原始验收归档 `package_changes.json`）。用户批准后安装 `/etc/udev/rules.d/99-cup-dabai.rules`，仅匹配上述两个 USB 接口，0660、`plugdev` 组读写；`rc` 已属于该组。验收使用 `rc` 普通账户。

需要重新编译时：

```bash
bash ~/depth_ws/scripts/build_ros.sh
```

启动、构建脚本使用干净的系统 ROS 环境。2026-10-01 验收时曾临时在 `.bashrc` 末尾追加自动加载块；**2026-11-25 实施 `.bashrc` 零污染规范后该加载块已清理**，现统一通过 `source ~/depth_ws/scripts/activate_ros.sh`（或 `start_camera.sh`）加载。相机未设置开机自启。

## 输出与实测

| 话题 | 内容 | 默认基础取流：20秒订阅结果 |
| --- | --- | --- |
| /camera/depth/image_raw | sensor_msgs/Image，16UC1，640×400，毫米 | 580帧，28.99 Hz |
| /camera/color/image_raw | sensor_msgs/Image，rgb8，640×480 | 596帧，29.85 Hz |
| /camera/depth/camera_info | 深度内参 | 已收到，fx=fy≈475.1815，cx≈313.5862，cy≈198.4767 |
| /camera/color/camera_info | 彩色内参 | 已收到，fx=fy≈451.5605，cx≈321.2451，cy≈240.8133 |
| /camera/depth/points | sensor_msgs/PointCloud2，可选；坐标为米 | 另一次启用点云测试在20秒收到576帧非空点云 |

深度单位由交接说明及驱动的 `getValueScale()` 换算核实；0为无效深度。毫米是数据单位，不代表毫米级测距精度。两次测试都没有时间戳倒退、回退内参警告或运行中段错误；启用点云时深度28.93 Hz、彩色29.98 Hz。交接的 `depth_read.py` 也已实测持续输出中心深度和ROI统计。

当前固定场景中，中心21×21区域各帧中位数为1674 mm，全幅非零深度平均占比约93.42%。场景目标没有尺量基准；这不是最大量程、绝对误差或篮筐柱测量的验收。交接文档中的2589–2681 mm属于示例输出，也不能用来确定最大量程。

## 接入视觉任务前的边界

当前深度是相机自身视角的原始深度，未与640×480彩色图对齐。彩色检测框不能直接索引640×400原始深度。驱动提供 `depth_registration` 参数，但本次未验收配准、同步误差或机构外参；接入篮筐柱识别时需另验证这些条件。

已实现相机驱动、深度读取、彩色采集和可选点云。篮筐柱检测、有效柱面深度筛选、柱面到柱轴/篮筐中心的转换，以及相机到投篮机构中心的毫米坐标转换尚未实现。本次也没有构建篮球/排球识别模型。

## 本次发现的驱动行为

1. 启动日志中属性2035设置返回错误，但两次短时验收均持续出图。随附SDK的 `Property.h` 明确2035是 `OB_PROP_IR_LONG_EXPOSURE_BOOL`（红外长曝光），交接文档将其描述成激光/LDP相关不准确。该参数设置未成功，未据此修改驱动或屏蔽日志。
2. SDK使用彩色端时会脱离Linux uvcvideo驱动，本次两次退出后未自动恢复，`/dev/video2`、`/dev/video3`因此消失。本次已仅对该相机的控制接口重新绑定uvcvideo，两节点已恢复。以后若退出SDK后需要转用V4L2采集而节点消失，可重新插拔该相机；这不代表USB深度设备掉线。独立icSpring的 `/dev/video0` 未受影响。
3. 结束时component_container记录exit code -2（SIGINT），launch返回0，未残留验收进程；不把主动中断记成运行中崩溃。交接方记录的偶发段错误未在本次两次测试复现，长时间稳定性尚未验收。

交接原有 `run_depth_demo.sh` 会按名称强制杀掉所有component_container。本次使用独立启动脚本；限时验收仅停止自己启动的进程组。

## 验收文件

上位机原始验收记录保存在 `/home/rc/robot_data/deployment/depth-camera-20261001-172023`（下列离线验收清单不随轻量化代码仓库入 Git）：

- `build.log`、`build_status.json`：三包构建结果。
- `software_verification.json`、`package_changes.json`：软件检查与新增依赖。
- `raw_stream_test/streams.json`、`raw_stream_test/status.json`：基础取流结果。
- `pointcloud_test/streams.json`、`pointcloud_test/status.json`、`pointcloud_test/depth_reader.log`：点云和交接读取脚本结果。
- `usb_permissions_after.json`、`rgb_kernel_restore.json`、`final_verification.json`：权限、RGB 接口恢复、源码与既有配置核验、设备释放结果。
- `bashrc_setup_result.json`：2026-10-01 历史配置备份记录（对应 `.bashrc` 追加段已于 2026-11-25 清理并收敛至 `scripts/activate_ros.sh`）。

原始验收归档已与上位机 SHA-256 核对一致；凭据未写入交付脚本、配置或日志文件。
