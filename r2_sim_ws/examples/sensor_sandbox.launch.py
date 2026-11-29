"""在独立通信域中启动 Gazebo Fortress 教学场景和 ROS 2 桥接。"""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction
from launch.actions import SetEnvironmentVariable
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start_sandbox(context):
    examples = Path(__file__).resolve().parent
    gazebo_command = ['ign', 'gazebo', '-r', '-v', '3']
    if LaunchConfiguration('headless').perform(context) == 'true':
        # GPU 雷达仍需渲染。无桌面时由 OGRE2 通过 EGL 渲染。
        gazebo_command.extend(['-s', '--headless-rendering'])
    gazebo_command.append(str(examples / 'sensor_sandbox.sdf'))

    return [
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
    domain = LaunchConfiguration('domain_id')
    return LaunchDescription([
        DeclareLaunchArgument('domain_id', default_value='86', description='仿真 ROS 域'),
        DeclareLaunchArgument(
            'headless', default_value='false', choices=['true', 'false'],
            description='使用 EGL 并且不打开 Gazebo 窗口',
        ),
        SetEnvironmentVariable('ROS_DOMAIN_ID', domain),
        SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '1'),
        SetEnvironmentVariable('IGN_PARTITION', ['r2_sim_', domain]),
        OpaqueFunction(function=start_sandbox),
    ])
