# imu_ws — 外接串口 IMU 备选驱动工作空间

本工作空间保留外接串口 IMU 的 ROS 2 驱动 `imu_ros2_device` 及其底层串口通信库 `YbImuLib`。当前 R2 优先使用 MID-360 内置 IMU 配合 LIO 前端；如需启用外接 IMU，接入前须核验时间同步、坐标轴向与安装外参。

## 依赖安装与构建

```bash
# 首次部署在系统 Python 环境中安装串口通信依赖库（或确认已安装 pyserial）
/usr/bin/python3 -m pip install --no-deps -e ~/imu_ws/third_party/YbImuLib

# 纯净环境构建 ROS 2 驱动包
bash ~/imu_ws/scripts/build_ros.sh

# 新终端加载环境
source ~/imu_ws/scripts/activate_ros.sh
```
