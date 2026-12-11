# MID-360 + Point-LIO 部署指南：统一 lio_ws 方案

现有上位机3切换算法时，按 [MID-360 使用说明](README.md#11-只跑实时定位不保存-pcd省内存) 操作。Point-LIO 于 2026-11-26 在 `~/lio_ws` 构建，11 月 30 日用真 MID-360 验证了 `/aft_mapped_to_init` 的 10 Hz 输出。[实机记录](slam_deploy.md#2026-11-30-真雷达短测)

以下为 2026-10-22 在 Ubuntu 22.04 / ROS 2 Humble 下的工程设计与历史操作。

本页专注 Point-LIO 的里程计、建图保存、回放和重定位。共同工程的可行性证据、依赖、两算法共工作空间构建及统一接口约定，集中在 [FAST-LIO2 与共用工程指南](slam_deploy.md)，避免维护两套相互分叉的公共搭建流程。

建图、回放和旧图重定位仍按下文的原生接口验证。统一启动包与车体接口适配器仍属后续设计。

用户所称“Point-LIO2”在本次未核到作者同名正式算法版本，本文采用 [Point-LIO](https://github.com/hku-mars/Point-LIO) 的 ROS 2 移植；ROS 2 不表示算法第二代。

## 1. 结构可行性与工程安排

源码核查结论：Point 包名 point_lio、可执行 pointlio_mapping、配置安装在 share/point_lio；与 FAST 的 fast_lio、fastlio_mapping 不冲突。它们可以由 colcon 在同一个 lio_ws 内分别构建，并共用 livox_ws underlay。仍须在上位机验证实际依赖、Livox 消息 ABI、编译和链接，不能把结构检查当作构建成功。

本页沿用第三方 LihanChen2004/Point-LIO 的 grid_map_ros2 分支，固定提交：

~~~text
155f46da0b1eb3fc7c7facf43b00cb124631c807
~~~

这是带内部 ivox 改动的 ROS 2 移植，不当作作者 ROS 1 原版的逐行等价实现。[固定 CMake](https://github.com/LihanChen2004/Point-LIO/blob/155f46da0b1eb3fc7c7facf43b00cb124631c807/CMakeLists.txt)

建议上位机使用的路径：

| 内容 | 路径 |
| --- | --- |
| 唯一 MID-360 驱动 | /home/rc/livox_ws |
| Point 独立源码包 | /home/rc/lio_ws/src/Point-LIO |
| FAST 独立源码包 | /home/rc/lio_ws/src/FAST_LIO_ROS2 |
| Point 完整实验参数 | /home/rc/lio_ws/config/pointlio/mid360.yaml |
| Point 原生阶段定位参数 | /home/rc/lio_ws/config/pointlio/localization.yaml |
| 公共定位模块及依赖 | 同一 lio_ws/src，按需加入 |
| Point 地图与生成记录 | /home/rc/robot_data/maps/pointlio/<地图版本>/ |
| 两算法共用原始数据 | /home/rc/robot_data/bags/mid360/ |

旧 fastlio_ws、pointlio_ws、localization_ws 不是本次新方案默认路径。迁移前保存旧源码 diff、参数和地图，不复制旧 build/install，不清理现有工程。两算法的滤波状态、启动原点和地图生成坐标不能直接继承。

## 2. 共用环境、依赖与编译

先按 [共用工程指南第 3 节](slam_deploy.md) 核查上位机、CUP 后台、雷达网络和现有 Livox 环境，再建立同一个 lio_ws。不因 CUP 结束就默认后台已停用。

首次建立 Point 源码的核心命令如下；共同指南已做过则跳过，已有目录先核版本与改动：

~~~bash
mkdir -p ~/lio_ws/src
git clone --branch grid_map_ros2 \
  https://github.com/LihanChen2004/Point-LIO.git ~/lio_ws/src/Point-LIO
git -C ~/lio_ws/src/Point-LIO checkout --detach \
  155f46da0b1eb3fc7c7facf43b00cb124631c807
~~~

依赖除了系统 PCL、Eigen、Python 开发库和 ROS 消息，还须注意内部头文件的 libgoogle-glog-dev，不能只看 package.xml。使用共同指南的依赖模拟清单，审核后安装确切缺项；不在 YOLO venv 或 Conda 内编译。

需要重建 Point-LIO 时，用 `--packages-select point_lio` 选择工作空间内的 Point 包。

~~~bash
bash ~/lio_ws/scripts/build_ros.sh --packages-select point_lio
~~~

在新终端检查包和可执行程序。

~~~bash
source ~/lio_ws/scripts/activate_ros.sh
ros2 pkg prefix point_lio
ros2 pkg executables point_lio
~~~

先单包排错，再按共同指南联合构建 fast_lio 和 point_lio；联合构建不代表同时运行。源码含编译时 ROOT_DIR，迁移源码路径后必须重建，且保留运行用户可写的源码 Log、PCD 目录。

## 3. 驱动与 Point 参数

### 3.1 只使用一份原始数据入口

统一扫描入口用同一份 MID-360 驱动为 Point-LIO 与 FAST-LIO2 提供 `CustomMsg` 和 `Imu`。核查方法见 [启动与验证](env_setup.md#9-启动与验证)。保留每点 `offset_time` 和原始时戳，核对时间单调及同一时域。

静止检查加速度模长与驱动单位；acc_norm 必须匹配 g 或 m/s²，不能只凭消息名推断单位。时间、单位和内部外参错误不能靠调低匹配门槛解决。

### 3.2 保留完整模板，分别管理配置

首次在上位机准备参数时：

~~~bash
mkdir -p ~/lio_ws/config/pointlio
cp -i ~/lio_ws/src/Point-LIO/config/mid360.yaml ~/lio_ws/config/pointlio/mid360.yaml
mkdir -p ~/lio_ws/src/Point-LIO/PCD
~~~

不覆盖未核对的旧配置，保留完整层级及其它必要字段，只修改同名键：

| 参数 | 首轮处理 |
| --- | --- |
| common.lid_topic / imu_topic | /livox/lidar、/livox/imu，绝对话题 |
| preprocess.lidar_type / scan_line | 1、4，对应此提交的 Livox CustomMsg |
| preprocess.timestamp_unit | 保留 3，不删除点级时间 |
| use_imu_as_input / mapping.imu_en | false / true；前者不是关闭 IMU |
| mapping.acc_norm | 输入以 g 为单位时 1.0，以 m/s² 为单位约 9.81 |
| mapping.imu_time_inte / lidar_time_inte | 实测 200 Hz / 10 Hz 时为 0.005 s / 0.1 s |
| mapping.satu_acc / satu_gyro | 与输入单位和真实量程匹配；上游 3.0/35.0 不作为设备规格 |
| common.time_diff_lidar_to_imu | 保持 0.0；此提交的参数读取与回调变量不一致，不作为已验证非零补偿入口 |
| common.con_frame / cut_frame | 首轮 false / false |
| mapping.extrinsic_R/T | LiDAR→IMU 内部外参，不填车体安装外参 |
| mapping.extrinsic_est_en | 内部外参可靠时 false |
| odometry.publish_odometry_without_downsample | 首轮 false |
| publish.scan_publish_en / tf_send_en | 原生建图、定位验证时 true / true |
| publish.scan_bodyframe_pub_en | 可保留 false，原生定位使用 world 云 |
| pcd_save.pcd_save_en / interval | 里程计阶段 false / -1，建图命令再覆盖 |

上游内部平移初值 [-0.011,-0.02329,0.04412] m、旋转单位阵，须核设备；0.5 m 体素等只作为排通链路的起点。饱和判定比较原始输入，不能照 YAML 注释理解成阈值与单位无关。[完整模板](https://github.com/LihanChen2004/Point-LIO/blob/155f46da0b1eb3fc7c7facf43b00cb124631c807/config/mid360.yaml)、[饱和实现](https://github.com/LihanChen2004/Point-LIO/blob/155f46da0b1eb3fc7c7facf43b00cb124631c807/src/Estimator.cpp)

业务参数读入内部变量后不保证随 ros2 param set 更新；修改后停止、重启并核查实际配置。

## 4. Point 里程计验证

按 [MID-360 使用说明](README.md#11-只跑实时定位不保存-pcd省内存) 启动，先静置完成初始化，再缓慢运动。在另一个终端观察里程计、点云和 TF。

~~~bash
source ~/lio_ws/scripts/activate_ros.sh
ros2 topic echo /aft_mapped_to_init --once
timeout 10s ros2 topic hz /aft_mapped_to_init
ros2 topic echo /cloud_registered --once --field header
ros2 run tf2_ros tf2_echo camera_init aft_mapped
~~~

原生接口必须如实理解：

| 接口 | 固定提交行为 |
| --- | --- |
| /aft_mapped_to_init | Odometry pose 是 camera_init 中的 IMU 位姿，child 名为 body |
| /cloud_registered | 逐点状态变换后的 camera_init 点云 |
| /cloud_registered_body | 原生仅做固定 LiDAR→IMU 变换，不视为严格统一时刻扫描 |
| 原生 TF | camera_init→aft_mapped，与原生 Odometry 的 child 命名不同 |
| twist / covariance | 默认零不能当作有效车速或零误差 |

**本方案不再要求改 Point 的 TF 子名称或替换 body 点云函数。** 原生验证阶段直接使用真实 aft_mapped TF；未来统一入口隔离原生 TF，由适配器使用 Odometry.pose 做真实车体变换。适配器尚未实现，当前不能把原生输出当作规范车体接口。

只需位姿时可在同一节点命令追加 -p publish.path_en:=false -p publish.scan_publish_en:=false -p publish.scan_bodyframe_pub_en:=false，减少输出。内部 ivox 匹配地图仍存在；建图和旧地图定位必须重新开启世界云发布。

runtime_pos_log_enable=false 不等于完全不落盘。上游启动仍以写模式打开源码 Log 内调试文件，可能覆盖旧记录；cwd 不改变编译时 ROOT_DIR。需要的旧日志先保存。

图形显示按 [RViz 显示说明](README.md#13-rviz-显示说明与纯-ssh-启动) 打开。固定提交的内置 launch 存在配置文件扩展名拆分问题，现场直接用节点命令或 `~/lio_ws/launch/scan.launch.py` 指定完整 YAML。[上游 launch](https://github.com/LihanChen2004/Point-LIO/blob/155f46da0b1eb3fc7c7facf43b00cb124631c807/launch/point_lio.launch.py)

## 5. 建图与保存

上位机3日常直接使用单终端快捷入口 `ros2 launch "$HOME/lio_ws/launch/scan.launch.py" algorithm:=point save_pcd:=true`，按一次 `Ctrl+C` 退出后自动把 `PCD/scans.pcd` 复制归档至 `~/robot_data/maps/pointlio/`，详见 [使用说明第 1.2 节](README.md#12-扫图并录制保存-pcd-地图save_pcdtrue统一-1-个终端)。单独调试底层节点时，在完整配置上明确覆盖建图参数：

~~~bash
ros2 run point_lio pointlio_mapping --ros-args \
  --params-file "$HOME/lio_ws/config/pointlio/mid360.yaml" \
  -p pcd_save.pcd_save_en:=true -p pcd_save.interval:=-1 \
  -p publish.scan_publish_en:=true
~~~

静置后慢速覆盖稳定结构，记录遮挡、地图重影、外部实测尺度和返回起点误差。Point 前端不提供完整回环后端，不能把走回起点当作地图已优化。

**正常 Ctrl+C 后等待写盘。** 此提交没有 FAST 的 /map_save 服务；总图写到编译时源码 PCD/scans.pcd：

~~~bash
ls -lh ~/lio_ws/src/Point-LIO/PCD/scans.pcd
stat ~/lio_ws/src/Point-LIO/PCD/scans.pcd
mkdir -p ~/robot_data/maps/pointlio/site_20261022
cp -i ~/lio_ws/src/Point-LIO/PCD/scans.pcd \
  ~/robot_data/maps/pointlio/site_20261022/map.pcd
cp -i ~/lio_ws/config/pointlio/mid360.yaml \
  ~/robot_data/maps/pointlio/site_20261022/mapping.yaml
~~~

日期按真实采集修改。核对本轮修改时间、PCD 可读且非空、区域完整、尺度和墙面质量，防止复制上次残图。记录命令行覆盖，不能只复制原 YAML。

interval>0 会分片为 scans_N.pcd，退出后的 scans.pcd 可能只是最后余量；interval=-1 在内存累计，长时存在内存成本。不要 kill -9 或断电结束正常建图。[保存实现](https://github.com/LihanChen2004/Point-LIO/blob/155f46da0b1eb3fc7c7facf43b00cb124631c807/src/laserMapping.cpp)

地图与 commit、源码 diff、参数、原始 bag、生成坐标和外参一起保存。native camera_init 与场地或规范 map 的关系必须记录，不能只改文件名就当作另一算法或另一场地地图。

## 6. 原始数据回放

按 [录包与回放](env_setup.md#10-录包与回放) 录制及核对格式。两算法对比使用同一 bag，分别运行。

停止真实驱动和旧前端后，算法终端运行：

~~~bash
source ~/lio_ws/scripts/activate_ros.sh
ros2 run point_lio pointlio_mapping --ros-args \
  --params-file "$HOME/lio_ws/config/pointlio/mid360.yaml" \
  -p use_sim_time:=true -p pcd_save.pcd_save_en:=false
~~~

另开一个终端回放，将示例中的 `实际bag目录` 替换为已有录包目录。

~~~bash
source ~/lio_ws/scripts/activate_ros.sh
ros2 bag play "$HOME/robot_data/bags/mid360/实际bag目录" --clock 100 --delay 3
~~~

RViz 也使用 sim time。原生 launch 没有暴露 use_sim_time，故这里直接运行节点。专门从 bag 建图时再开启保存并核查新输出；默认关闭，避免覆盖旧图。每次独立实验重新启动前端，不循环倒退滤波时间；半速回放不作为实时通过证据。

## 7. Point 的旧地图重定位

### 7.1 公共定位模块与原生验证方式

按 [共同指南第 6 节](slam_deploy.md) 将固定 localizer 和 NDT 依赖加入**同一个 lio_ws**，完成依赖检查与构建。不再建立新的 localization_ws，也不另装第二份驱动。

当前先验证原生链，不依赖尚未实现的统一接口：

~~~text
map → camera_init → aft_mapped
      公共定位器      Point 原生 TF
~~~

定位器订阅 /cloud_registered，保留它真实的 camera_init frame，按点云时刻查 aft_mapped←camera_init，转换到 IMU 参考后与旧图匹配。原生 Odometry 的 child 虽叫 body，此链不消费它的 twist/odom 预测，因此不需要补一条虚构的 body TF。

首次把共同指南中的定位参数模板复制到 Point 专属位置：

~~~bash
cp -i ~/lio_ws/config/localization.yaml ~/lio_ws/config/pointlio/localization.yaml
~~~

修改 Point 配置中的 map_path 为实际 Point PCD，并设 odom_frame_id=camera_init、base_frame_id=aft_mapped。其余保留共同指南的关闭额外 IMU/deskew、开启外部 TF 预测、匹配拒绝等起始设置；配准数值仍待实测。

Point 前端先以定位用途启动：

~~~bash
ros2 run point_lio pointlio_mapping --ros-args \
  --params-file "$HOME/lio_ws/config/pointlio/mid360.yaml" \
  -p pcd_save.pcd_save_en:=false \
  -p publish.scan_publish_en:=true -p publish.tf_send_en:=true \
  -p odometry.publish_odometry_without_downsample:=false
~~~

另一个加载 Humble→lio_ws 的终端运行：

~~~bash
ros2 launch lidar_localization_ros2 lidar_localization.launch.py \
  localization_param_dir:="$HOME/lio_ws/config/pointlio/localization.yaml" \
  base_frame_id:=aft_mapped odom_frame_id:=camera_init \
  cloud_topic:=/cloud_registered publish_lidar_tf:=false publish_imu_tf:=false
~~~

所用定位器支持按真实输入 frame 转换到 base_frame；不需要手写 world→body 点云循环，也不能把输入 header 直接伪改成 aft_mapped。[固定转帧实现](https://github.com/rsasaki0109/lidar_localization_ros2/blob/fe2b7d9a53131058a26cfdb79febde8984fccb68/src/component_scan_preparation.cpp#L228)

### 7.2 初值、状态与时间边界

原生验证阶段 /initialpose 表达 **IMU 参考点 aft_mapped 在旧 PCD 中的位姿**，frame=map。俯倾安装、地图调平、非零高度须给正确姿态和 z，不能总用平面工具的零值。未来统一到 base_link 后，初值改为底盘位姿，两阶段不可混用。

先静止、给合理粗初值，检查连续接受匹配和外部实测位置：

~~~bash
ros2 run tf2_ros tf2_echo map camera_init
ros2 topic echo /alignment_status --once
ros2 topic echo /pcl_pose --once
ros2 topic echo /reinitialization_requested --once --qos-durability transient_local
~~~

tf2_echo 持续运行，另开终端或 Ctrl+C 后继续。RViz Fixed Frame=map，/initial_map 显示匹配 Transient Local。给初值立即出现 pose 不代表配准已接受；恢复请求 true 也不等于恢复成功。

先静止验证，再逐级提高到实际车速。world 云来自逐点状态变换，但滤波状态的 time_current 与同步组计算的 lidar_end_time 可能不同；后者取自预处理观测，不直接等同原包末点。转帧代数正确不证明严格同步或动态精度。

失效先停车，重新给当前粗初值；重启、切换或局部原点重置后同时重启定位器、重新初始化。基础定位 launch 不启动任意位置全局搜索，不能用放宽 NDT 分数代替全局恢复方案。

## 8. 统一入口的后续实现与验收

按共同指南约定，未来仅由薄入口选择 algorithm 和 mode，并隔离所选前端的原生 TF；适配器根据实测 IMU→车体外参和确认的起始姿态统一车体位姿。无需合并 Point/FAST 核心，也无需沿用此前 Point 源码补丁。

有效性要区分局部运行健康和全局地图定位，不沿用原生默认零 twist/covariance；匹配拒绝、时戳异常、超时、新初值、跳变、切换要让旧状态失效。统一节点尚未实现，因此这些只是待实现约定，不能在文档中补作已完成能力。

上位机后续验收依次为：同工程单包与联合构建、原始 bag、静止与运动里程计、地图读写与尺度、多初值重定位和错误初值拒绝、统一 TF/接口、停车切换，最后才做 YOLO 与整车并行负载。

两算法放在同工程只方便管理和对比，不支持行驶中无缝切换；比赛前应锁定一套整车验收通过的默认方案。当前本机仅保留这份指南及相关 Markdown，没有新增运行或临时测试脚本。
