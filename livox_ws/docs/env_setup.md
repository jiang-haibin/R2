# MID-360 安装、配置与排查

上位机3日常启停使用 [MID-360 使用说明](README.md)。本页用于从零装机、换雷达、排查数据，以及录包回放。2026-09-27 的接入和 2026-11-30 的驱动修复均有独立记录。[首次接入](env_setup.md) · [正式部署与复验](slam_deploy.md#正式部署与复验)

## 1. 当前前提与版本

上位机3为 Ubuntu 22.04.5 / amd64，账户 `rc`，家目录 `/home/rc`。2026-11-30 实测雷达专用有线口为 `enp3s0`。日常使用的 `~/lio_ws/scripts/activate_ros.sh` 会一起加载 Humble、Livox 和定位包。从零搭建时，在定位包安装好之前，可用 `~/livox_ws/scripts/activate_ros.sh` 单独确认驱动安装。[硬件记录](../../hardware.md) · [软件记录](../../software_status.md)

上位机3使用以下版本。

| 组件 | 固定版本 | 目标位置 |
| --- | --- | --- |
| ROS 2 | Humble，使用已安装环境 | `/opt/ros/humble` |
| Livox SDK2 | `v1.3.1` | 源码 `/home/rc/third_party/Livox-SDK2`，PIC 静态库构建在 `~/livox_ws/build/livox_sdk` |
| Livox ROS Driver 2 | `1.2.6`，没有前缀 v | `/home/rc/livox_ws` |
| 数据与部署记录 | 本项目约定 | `/home/rc/robot_data` |

以下命令在**上位机3 Ubuntu 的 Bash 终端**执行。逐节核对结果。编译和运行 ROS 节点使用普通账户。

从零配置涉及开发依赖、Livox 工作空间和专用网卡。已有上位机3重建驱动时直接使用第 5 节的构建脚本。

## 2. 先检查现状

退出当前 Conda 环境后，在新终端执行：

```bash
hostname
cat /etc/os-release
uname -m
ip -br addr
ip route
nmcli device status
nmcli connection show
df -h / "$HOME"

test -r /opt/ros/humble/setup.bash
command -v colcon
if [ -r "$HOME/livox_ws/install/local_setup.bash" ] && [ -r "$HOME/livox_ws/scripts/activate_ros.sh" ]; then
  source ~/livox_ws/scripts/activate_ros.sh
  printenv ROS_DISTRO ROS_VERSION
  ros2 pkg prefix livox_ros_driver2
fi

ls -ld ~/third_party/Livox-SDK2 ~/livox_ws 2>/dev/null
ls -l /usr/local/lib/liblivox_lidar_sdk* /usr/local/include/livox_lidar* 2>/dev/null
```

有安装区时预期 ROS 为 `humble` / `2`。发现已有源码、配置或 SDK 库时，先核对版本和现场改动。第 4、5 节的克隆命令用于全新 Livox 环境。

如 `/opt/ros/humble/setup.bash` 不存在，先按 [上位机3首次部署手册](../upper_computer_3_initial_deployment/README.md) 的 ROS 安装章节完成基础环境；已安装 Humble 时跳过安装 ROS，不运行 FishROS，也不另装 ROS 1。

## 3. 准备工具与目录

```bash
sudo apt update
sudo apt install --no-upgrade git build-essential cmake pkg-config nano jq patch \
  ethtool tcpdump python3-colcon-common-extensions python3-rosdep \
  ros-humble-rviz2 ros-humble-rosbag2

mkdir -p ~/third_party ~/livox_ws/src
mkdir -p ~/robot_data/bags/mid360 ~/robot_data/deployment/mid360

# 仅在 rosdep 从未初始化时执行初始化
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
  sudo rosdep init
fi
rosdep update --rosdistro humble
```

阅读 APT 安装计划；若要求移除桌面、ROS 或网络关键组件，先停止排查。`apt update` 更新软件包索引，本流程不执行 `apt upgrade`。代理访问异常时，先核对当前终端和本地代理是否可用；不要因此重装环境。项目记录的代理状态不代表今天已启动。

## 4. 准备 Livox SDK2 源码

从零配置时将固定版本源码放到 `~/third_party/Livox-SDK2`。

```bash
git clone --branch v1.3.1 --single-branch \
  https://github.com/Livox-SDK/Livox-SDK2.git ~/third_party/Livox-SDK2

cd ~/third_party/Livox-SDK2
git rev-parse HEAD
git describe --tags --exact-match
```

第 5 节的脚本会在 Livox 工作空间内构建组件专用 SDK。9 月安装到 `/usr/local` 的 SDK 历史配置见[接入记录](env_setup.md)。[SDK2 v1.3.1](https://github.com/Livox-SDK/Livox-SDK2/tree/v1.3.1)

## 5. 构建 ROS 2 驱动

**上位机3已有修补后的源码和构建脚本。** 在 Ubuntu Bash 中执行以下命令即可重建。脚本用干净的 Humble 环境编译 PIC 版 SDK 静态库，并构建和安装 Livox ROS 2 驱动。

```bash
bash ~/livox_ws/scripts/build_ros.sh
```

从零配置时，先克隆驱动并应用补丁。把 [livox_shutdown_fix.patch](livox_shutdown_fix.patch) 复制到 Ubuntu 的家目录。补丁同时提供驱动修改和构建脚本。

```bash
git clone --branch 1.2.6 --single-branch \
  https://github.com/Livox-SDK/livox_ros_driver2.git \
  ~/livox_ws/src/livox_ros_driver2

cd ~/livox_ws/src/livox_ros_driver2
git rev-parse HEAD
git describe --tags --exact-match
# 必须先选择 ROS 2 的依赖清单，再让 rosdep/colcon 扫描
cp package_ROS2.xml package.xml

cd ~/livox_ws
patch --binary -p1 < ~/livox_shutdown_fix.patch
rosdep install --from-paths src --ignore-src --rosdistro humble
bash scripts/build_ros.sh
```

运行检查使用项目的 `~/livox_ws/scripts/activate_ros.sh`，该入口调用公共加载器 `~/scripts/ros_env.sh`。在新终端执行。

```bash
source ~/livox_ws/scripts/activate_ros.sh
ros2 pkg prefix livox_ros_driver2
ros2 pkg executables livox_ros_driver2
```

包应解析到 `/home/rc/livox_ws/install/livox_ros_driver2`，并列出 `livox_ros_driver2_node`。驱动构建会安装 `launch_ROS2` 和 `config`。[上游 CMake 文件](https://github.com/Livox-SDK/livox_ros_driver2/blob/1.2.6/CMakeLists.txt)

## 6. 接线与静态 IP

### 6.1 接线

断电接线：MID-360 航插接配套线；电源分支接符合手册要求的直流电源，RJ45 数据分支接上位机的专用有线口。电压范围 **9–27 V DC**；按原厂资料检查线序、极性、启动供电余量及散热。RJ45 **不可连接 PoE 设备**。

依据：[官方快速入门](https://dl.djicdn.com/downloads/Livox/Mid-360/QSG/Livox_Mid-360_Quick_Start_Guide_multi.pdf)、[官方接线提醒](https://livox-wiki-cn.readthedocs.io/zh-cn/latest/tutorials/new_product/mid360/mid360.html)。

### 6.2 确认地址

未改过地址的设备，出厂 IP 为 `192.168.1.1XX`，XX 是 SN 最后两位数字；例如末两位 23 对应 `192.168.1.123`。已改过地址时，以实际配置或 Viewer 2 显示为准。

本文采用的网络方案：

| 对象 | 地址与用途 |
| --- | --- |
| Wi-Fi | 保留当前地址，用于互联网与 SSH |
| 雷达专用有线口 | `192.168.1.50/24`，须确认未占用 |
| MID-360 | 上位机3的 2026-11-30 记录为 `192.168.1.102`。换设备时填实测地址 |
| 雷达网口网关 / DNS | 不设置 |

本方案适用于雷达实际位于 `192.168.1.0/24`。如果 Wi-Fi、另一张网卡或 VPN 已使用同一网段，应先处理路由重叠；`never-default` 不会解决两个接口同网段的问题。不要通过即将改地址的网口远程操作，使用本地桌面或独立 Wi-Fi SSH。

```bash
nmcli device status
nmcli connection show
ip -br addr
ip route

# 例如 eno1 或 enp3s0，以实际接线为准；这两个变量留在当前终端
read -r -p '实际雷达网卡名：' MID360_IF
ip link show dev "$MID360_IF"
read -r -p '实际雷达 IPv4 地址：' MID360_IP
```

不知道雷达地址时，可以在该专用口观察数据或使用 [Livox Viewer 2](https://www.livoxtech.com/cn/mid-360/downloads) 查看；不能把示例地址当实测值：

```bash
sudo timeout 15s tcpdump -ni "$MID360_IF" -c 30 'arp or udp'
```

### 6.3 新建专用网络配置

仅在目标口由 NetworkManager 管理、没有同名 `mid360` 配置时执行。已有该配置则先查看，不重复添加；若显示 unmanaged，先查清 Netplan 配置。

```bash
sudo nmcli connection add type ethernet con-name mid360 ifname "$MID360_IF" \
  ipv4.method manual ipv4.addresses 192.168.1.50/24 \
  ipv4.never-default yes ipv6.method disabled \
  connection.autoconnect yes connection.autoconnect-priority 100
sudo nmcli connection up mid360

ip -br addr show dev "$MID360_IF"
sudo ethtool "$MID360_IF"
ip route get "$MID360_IP"
ping -c 4 "$MID360_IP"
```

激活会切换该网卡原来的连接。继续条件：链路正常，专用口为 `192.168.1.50/24`，到雷达的路由走该口并使用此源地址。ping 成功仅说明 IP 连通，不能代替 UDP 取流验收。配置会持久保存。[NetworkManager 官方示例](https://networkmanager.dev/docs/api/latest/nmcli-examples.html)

## 7. 配置驱动中的主机和雷达地址

```bash
cp -a ~/livox_ws/src/livox_ros_driver2/config/MID360_config.json \
  ~/robot_data/deployment/mid360/MID360-original-$(date +%Y%m%d-%H%M%S).json
nano ~/livox_ws/src/livox_ros_driver2/config/MID360_config.json
```

只改下列字段，保留其余内容：

| JSON 字段 | 本方案的值 |
| --- | --- |
| `MID360.host_net_info.cmd_data_ip` | `192.168.1.50` |
| `MID360.host_net_info.push_msg_ip` | `192.168.1.50` |
| `MID360.host_net_info.point_data_ip` | `192.168.1.50` |
| `MID360.host_net_info.imu_data_ip` | `192.168.1.50` |
| `MID360.host_net_info.log_data_ip` | 保留空字符串 |
| `lidar_configs[0].ip` | 上位机3实测为 `192.168.1.102`，换设备时填实际雷达地址 |

`host_net_info` 填的是电脑的**雷达有线口地址**，不是 Wi-Fi 地址。这个 JSON 配置不等于给 Linux 网卡设 IP，第 6 节和本节都要正确。

固定版本中雷达端口为 56100～56500（间隔 100）；主机对应接收端口为 56101～56501（间隔 100），保留模板值。保留默认零外参用于首次取流，不把机器人安装俯角填入这里当作整车标定。JSON 不允许注释或末项多余逗号。

依据：[1.2.6 官方配置模板](https://github.com/Livox-SDK/livox_ros_driver2/blob/1.2.6/config/MID360_config.json)。别把其他版本的数组形式 `host_net_info` 与此对象形式混用。

停止驱动后检查并同步配置到安装区：

```bash
jq . ~/livox_ws/src/livox_ros_driver2/config/MID360_config.json
bash ~/livox_ws/scripts/build_ros.sh
cmp ~/livox_ws/src/livox_ros_driver2/config/MID360_config.json \
  ~/livox_ws/install/livox_ros_driver2/share/livox_ros_driver2/config/MID360_config.json
```

两份 JSON 相同时 `cmp` 无输出。构建脚本同步配置到安装区，日常 launch 读取安装区的副本。

## 8. 防火墙与端口

```bash
sudo ufw status verbose
sudo ss -lunp
```

UFW 未启用时无需新增规则。若已启用且拦截数据，在仍保存 `MID360_IF` 和 `MID360_IP` 的终端定向放行；新终端需重新输入第 6 节两个变量：

```bash
# 56000 为固定 SDK 的 Linux 发现端口，其余为模板主机接收端口
for port in 56000 56101 56201 56301 56401 56501; do
  sudo ufw allow in on "$MID360_IF" proto udp \
    from "$MID360_IP" to any port "$port"
done
```

启动前退出占用该雷达的 Viewer 2、SDK 示例或另一份驱动；不要同时启动标准点云与 CustomMsg 两份驱动。数据收不到时先查地址、路由和 UDP，不直接关闭整机防火墙。

## 9. 启动与验证

连好雷达后，按 [日常启动](README.md) 运行统一扫描入口。数据采集约定如下。

| 项目 | 实机配置 |
| --- | --- |
| 主机有线连接 | `mid360` → `enp3s0` → `192.168.1.50/24`，有链路时自动连接 |
| 当前雷达 IP | 2026-11-30 核对为 `192.168.1.102` |
| 驱动生效配置 | `~/livox_ws/install/livox_ros_driver2/share/livox_ros_driver2/config/MID360_config.json` |
| 定位输入 | `/livox/lidar` 为 `livox_ros_driver2/msg/CustomMsg`，`/livox/imu` 为 `sensor_msgs/msg/Imu` |
| 实机短测频率 | 时间戳和消息数量记录见部署测试，点云约 10 Hz、IMU 约 200 Hz |

先在另一个终端检查数据类型和频率。每次 `timeout` 持续观察 10 秒。

```bash
source ~/lio_ws/scripts/activate_ros.sh
ros2 topic type /livox/lidar
ros2 topic type /livox/imu
timeout 10s ros2 topic hz /livox/lidar
timeout 10s ros2 topic hz /livox/imu
```

基础检查时短距离移动箱子可以确认点云随场景更新，持续取流时记录断流、CPU、内存和网口丢包。

### 单独看雷达原始点云

先按 Ctrl+C 停止统一扫描，在上位机3图形桌面另开终端，启动驱动自带的 RViz。Fixed Frame 为 `livox_frame`，`/livox/lidar` 的消息类型为 `PointCloud2`，用于核对原始视野。

```bash
source ~/lio_ws/scripts/activate_ros.sh
ros2 launch livox_ros_driver2 rviz_MID360_launch.py
```

### 只启动驱动录原始包

需要在纯 SSH 中只测驱动或单独录原始数据时，先停止统一扫描，再启动同一个 `CustomMsg` 驱动入口。

```bash
source ~/lio_ws/scripts/activate_ros.sh
ros2 launch livox_ros_driver2 msg_MID360_launch.py
```

## 10. 录包与回放

**录给 FAST-LIO2 或 Point-LIO 用的包**。扫描运行时或单独启动 `msg_MID360_launch.py` 后，在录包终端确认点云是 `livox_ros_driver2/msg/CustomMsg`。

```bash
source ~/lio_ws/scripts/activate_ros.sh
ros2 topic type /livox/lidar
```

类型正确、两路均有数据时，在同一终端录制。

```bash
mkdir -p ~/robot_data/bags/mid360
MID360_BAG="$HOME/robot_data/bags/mid360/$(date +%Y%m%d-%H%M%S)-custommsg"
ros2 bag record -o "$MID360_BAG" /livox/lidar /livox/imu
```

录好后按 Ctrl+C 等待写盘，再运行 `ros2 bag info "$MID360_BAG"`。检查两路话题的类型、消息数量和持续时间。回放前正常停止实时驱动和旧定位节点。给算法回放时启用 `use_sim_time`，让算法使用录包的 `/clock`。换终端时填写已存在的录包绝对路径。[FAST-LIO2 回放命令](slam_deploy.md#52-原始录包与回放) · [Point-LIO 回放命令](point_lio_guide.md#6-原始数据回放)

已有 `PointCloud2` 包可用于原始点云显示。在已加载 Livox 环境的两个终端分别运行 `ros2 bag play <录包目录> --clock` 和 `rviz2 --ros-args -p use_sim_time:=true`，后者在上位机3图形桌面运行。RViz 使用 `livox_frame` 和 `/livox/lidar`。包的实际类型以 `ros2 bag info` 为准。回放期间只保留 rosbag 作为这两个话题的数据来源。

## 11. 安装外参与定位

室内短测的里程计输出为 `camera_init → body`，`body` 对应算法的 IMU 参考点。雷达固定支架的俯角属于传感器到车体的安装外参。定位算法 YAML 中的雷达到 IMU 内部外参，应按设备内部定义核对。场地对齐和旧图重定位的状态见定位指南。[车体坐标约定](slam_deploy.md#7-统一车体坐标与有效性的待实现约定)

## 12. 留存配置与验收记录

停止驱动后，在上位机保存本次实际版本和配置：

```bash
MID360_RECORD="$HOME/robot_data/deployment/mid360/$(date +%Y%m%d-%H%M%S)"
mkdir -p "$MID360_RECORD"
# 如果源码来自 Git 克隆，记录提交与本地改动；若来自压缩包，记录包来源和校验值
if git -C ~/third_party/Livox-SDK2 rev-parse --is-inside-work-tree >/dev/null 2>&1; then
  git -C ~/third_party/Livox-SDK2 rev-parse HEAD > "$MID360_RECORD/sdk-commit.txt"
fi
if git -C ~/livox_ws/src/livox_ros_driver2 rev-parse --is-inside-work-tree >/dev/null 2>&1; then
  git -C ~/livox_ws/src/livox_ros_driver2 rev-parse HEAD > "$MID360_RECORD/driver-commit.txt"
  git -C ~/livox_ws/src/livox_ros_driver2 diff > "$MID360_RECORD/driver-changes.patch"
fi
# 保存默认 launch 实际使用的配置和驱动库校验值。
MID360_INSTALL="$HOME/livox_ws/install/livox_ros_driver2"
cp "$MID360_INSTALL/share/livox_ros_driver2/config/MID360_config.json" "$MID360_RECORD/"
sha256sum "$MID360_INSTALL/lib/liblivox_ros_driver2.so" > "$MID360_RECORD/driver-sha256.txt"
nmcli -f connection.id,connection.interface-name,ipv4.addresses,ipv4.never-default \
  connection show mid360 > "$MID360_RECORD/network.txt"
```

另外记录测试日期、上位机名称、雷达固件版本、实际网卡和 IP、录包位置、频率、持续运行时长、停止/重新启动结果。手册不要求把所有环境变量、命令历史或凭据写入日志。

完成条件：版本与包路径明确 → 专用网络可用 → 点云和 IMU 持续收到 → 配置路径明确 → 录包非空且可回放 → 停止/重启驱动可重复成功。满足这些条件后才记录“基础接入已通过”；定位精度和导航仍需另验。

## 13. 常见问题

| 现象 | 先检查 |
| --- | --- |
| `enp3s0` 显示 `NO-CARRIER` | 供电和网线。用 `ip -br link show enp3s0` 看链路状态 |
| 有链路，雷达仍 ping 不通 | 用 `nmcli connection show --active` 检查专用连接。到 `192.168.1.102` 的路由应走 `enp3s0`，使用源地址 `192.168.1.50` |
| 连接存在但未激活 | 确认物理链路后，用 `sudo nmcli connection up mid360` 激活已有连接 |
| ping 通但 ROS 无点云 | 核对安装区 JSON 的收包 IP，确认 Viewer 或其他驱动已退出。再查 UDP 和防火墙 |
| `ros2` 或包找不到 | 新终端加载 `~/lio_ws/scripts/activate_ros.sh`，再用 `ros2 pkg prefix livox_ros_driver2` 查看实际安装区 |
| 重建时找不到 SDK | 核对 `~/third_party/Livox-SDK2` 和 `~/livox_ws/scripts/build_ros.sh`，重建脚本使用该源码构建 PIC 静态库 |
| 改 JSON 后仍读旧值 | 默认 launch 读取安装区。按第 7 节同步并用 `cmp` 核对 |
| 点云有数据但里程计为空 | `/livox/lidar` 应是 `CustomMsg`，`/livox/imu` 应有数据，定位算法需完成静置初始化 |
| RViz 没画面 | 定位结果用 `camera_init` 和 `/cloud_registered`。原始点云检查用 `livox_frame` 和 `/livox/lidar` 的 `PointCloud2` |
| SSH 提示无法打开显示器 | 使用 [SSH 无窗口启动](README.md#13-rviz-显示说明与纯-ssh-启动) 的 `rviz:=false` |
| 回放没有输出 | 检查 `ros2 bag info` 的消息数、消息类型，以及定位节点的 `use_sim_time` |

## 14. 停用与回退边界

驱动使用 Ctrl+C 正常停止。网络需要恢复时，在本地桌面或不经过雷达网口的 SSH 会话中先执行 `sudo nmcli connection down mid360`，再激活第 2 节记录的原连接；如需避免下次自动激活，可执行 `sudo nmcli connection modify mid360 connection.autoconnect no`。本流程没有删除原连接。

配置可从第 7 节备份恢复，恢复后按同节同步安装区。2026-11-30 修复的回退资产包括旧驱动库、旧源码和校验清单，位于 `~/robot_data/deployment/mid360-shutdown-20261130/`。9 月的系统级 SDK 仍需按原有工程依赖管理。[部署备份说明](slam_deploy.md#正式部署与复验)
