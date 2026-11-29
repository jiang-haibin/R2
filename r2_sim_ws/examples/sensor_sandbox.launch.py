"""在独立通信域中启动 Gazebo Fortress 教学场景和 ROS 2 桥接。"""

import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction
from launch.actions import SetEnvironmentVariable
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start_sandbox(context):
    raw = LaunchConfiguration('domain_id').perform(context).strip()
    if not raw.isdigit() or int(raw) > 232:
        raise ValueError(f"无效的 domain_id='{raw}'：必须为 0..232 之间的整数")
    resolved_domain = str(int(raw))
    env_domain = os.environ.get('ROS_DOMAIN_ID', '').strip()
    env_localhost = os.environ.get('ROS_LOCALHOST_ONLY', '').strip() or '1'
    env_partition = os.environ.get('IGN_PARTITION', '').strip()

    if env_partition and (not env_domain or resolved_domain == env_domain):
        partition = env_partition
    else:
        partition = f'r2_sim_{resolved_domain}'

    if env_domain and resolved_domain != env_domain:
        print(
            f"[注意] 仿真启动域 domain_id={resolved_domain} 与当前终端 ROS_DOMAIN_ID={env_domain} 不同；"
            f"观察话题终端请统一使用 ROS_DOMAIN_ID={resolved_domain} IGN_PARTITION={partition}。",
            flush=True,
        )

    examples = Path(__file__).resolve().parent
    gazebo_command = ['ign', 'gazebo', '-r', '-v', '3']
    if LaunchConfiguration('headless').perform(context) == 'true':
        # GPU 雷达仍需渲染。无桌面时由 OGRE2 通过 EGL 渲染。
        gazebo_command.extend(['-s', '--headless-rendering'])
    gazebo_command.append(str(examples / 'sensor_sandbox.sdf'))

    return [
        SetEnvironmentVariable('ROS_DOMAIN_ID', resolved_domain),
        SetEnvironmentVariable('ROS_LOCALHOST_ONLY', env_localhost),
        SetEnvironmentVariable('IGN_PARTITION', partition),
        ExecuteProcess(
            cmd=gazebo_command,
            name='r2_sensor_sandbox',
            output='screen',
            on_exit=[EmitEvent(event=Shutdown(reason='Gazebo 已退出'))],
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='r2_sensor_bridge',
            parameters=[{'config_file': str(examples / 'bridge.yaml')}],
            output='screen',
            on_exit=[EmitEvent(event=Shutdown(reason='传感器桥接已退出'))],
        ),
    ]


def generate_launch_description():
    # 默认继承当前终端的 ROS_DOMAIN_ID（未设置时与仿真空间统一回退 87）。
    default_domain = os.environ.get('ROS_DOMAIN_ID', '').strip() or '87'
    return LaunchDescription([
        DeclareLaunchArgument(
            'domain_id', default_value=default_domain,
            description='仿真 ROS 域（默认继承当前终端 ROS_DOMAIN_ID，未设置时为 87）',
        ),
        DeclareLaunchArgument(
            'headless', default_value='false', choices=['true', 'false'],
            description='使用 EGL 并且不打开 Gazebo 窗口',
        ),
        OpaqueFunction(function=start_sandbox),
    ])
