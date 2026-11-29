"""一键启动：IMU 驱动 + 纯 IMU 里程计（x / y / yaw）。

    ros2 launch imu_ros2_device imu_odom.launch.py                     # 默认 accel，输出 x/y/yaw
    ros2 launch imu_ros2_device imu_odom.launch.py mode:=yaw           # 只要航向，x/y 恒为 0
    ros2 launch imu_ros2_device imu_odom.launch.py imu_topic:=imu/raw_data
    ros2 launch imu_ros2_device imu_odom.launch.py xy_scale:=1.0       # x/y 改回以米为单位
    ros2 topic echo /imu/odom_log                                      # 易读文本日志

位置单位：xy_scale 默认 100，即 x/y 以厘米输出（Odometry、Path、TF 同步换算），
Odometry 的 x/y 保留 4 位有效数字。
易读日志：imu/odom_log，形如 t=1791088430.123 s  x=13.45 cm  y=-2.100 cm  yaw=45.23 deg
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    mode = LaunchConfiguration('mode')
    imu_topic = LaunchConfiguration('imu_topic')
    odom_topic = LaunchConfiguration('odom_topic')
    xy_scale = LaunchConfiguration('xy_scale')
    log_topic = LaunchConfiguration('log_topic')
    log_rate = LaunchConfiguration('log_rate')

    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='accel',
                              description='yaw(只给航向) | accel(加速度积分给 x/y)'),
        DeclareLaunchArgument('imu_topic', default_value='imu/data_raw',
                              description='原始 IMU 话题，ybimu_driver 默认发 imu/data_raw'),
        DeclareLaunchArgument('odom_topic', default_value='imu/odom'),
        DeclareLaunchArgument('xy_scale', default_value='100.0',
                              description='x/y 单位换算系数，100=厘米, 1=米'),
        DeclareLaunchArgument('log_topic', default_value='imu/odom_log',
                              description='易读文本日志话题（std_msgs/String）'),
        DeclareLaunchArgument('log_rate', default_value='10.0',
                              description='易读文本日志发布频率 Hz'),

        Node(
            package='imu_ros2_device',
            executable='ybimu_driver',
            name='ybimu_node',
            output='screen',
        ),
        Node(
            package='imu_ros2_device',
            executable='imu_odom',
            name='imu_odom',
            output='screen',
            parameters=[{
                'imu_topic': imu_topic,
                'odom_topic': odom_topic,
                'odom_frame': 'odom',
                'base_frame': 'base_link',
                'publish_tf': True,
                'publish_rate': 50.0,
                'mode': mode,
                'yaw_source': 'orientation',   # 用模块九轴融合的四元数
                'accel_in_g': True,            # driver 发的加速度单位是 g
                'zupt_enable': True,           # 静止时零速修正，摁住积分漂移
                'zupt_lin_tol': 0.30,          # 世界系残差阈值 (m/s²)，运动时应 >1m/s²
                'zupt_gyro_tol': 0.05,         # 旋转阈值 (rad/s)，陀螺恒 0 时由四元数差分兜底
                'zupt_frames': 10,             # 连续静止 10 帧(1s)才清零速
                'bias_tau': 2.0,               # 静止时学重力残差零偏 (s)
                'velocity_decay_tau': 0.0,     # 速度阻尼，默认关（会压低位移）
                'zero_on_start': True,         # 启动时把当前朝向当 0 度
                'path_stride': 5,
                'xy_scale': xy_scale,          # 100 → x/y 以厘米输出
                'xy_digits': 4,                # x/y 保留 4 位有效数字
                'log_topic': log_topic,        # 易读文本日志
                'log_enable': True,
                'log_rate': log_rate,
            }],
        ),
    ])
