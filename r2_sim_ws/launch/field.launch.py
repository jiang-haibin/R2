"""启动一个用于手动扫图的国赛场地、虚拟雷达和可选 FAST-LIO2。"""

from datetime import datetime
from pathlib import Path
from xml.sax.saxutils import escape

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction
from launch.actions import SetEnvironmentVariable
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start_field(context):
    workspace = Path(__file__).resolve().parents[1]
    pattern = Path(get_package_share_directory('livox_mid360_gz_sim')) / 'config/mid360-real-centr.csv'
    if not pattern.is_file():
        raise FileNotFoundError(pattern)
    model_xml = (workspace / 'models/mid360.sdf').read_text(encoding='utf-8')
    model_xml = model_xml.replace('__MID360_PATTERN__', escape(str(pattern)))
    gazebo_command = ['ign', 'gazebo', '-r', '-v', '3']
    if LaunchConfiguration('headless').perform(context) == 'true':
        gazebo_command.extend(['-s', '--headless-rendering'])
    gazebo_command.append(str(workspace / 'worlds/nvwa_v3.sdf'))

    processes = [
        ExecuteProcess(
            cmd=gazebo_command,
            output='screen',
            on_exit=[EmitEvent(event=Shutdown(reason='比赛场景已退出'))],
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            parameters=[{'config_file': str(workspace / 'config/field_bridge.yaml')}],
            output='screen',
            on_exit=[EmitEvent(event=Shutdown(reason='话题桥接已退出'))],
        ),
        Node(
            package='ros_gz_sim',
            executable='create',
            arguments=[
                '-world', 'nvwa_v3', '-string', model_xml, '-name', 'mid360',
                '-x', LaunchConfiguration('spawn_x'),
                '-y', LaunchConfiguration('spawn_y'),
                '-z', LaunchConfiguration('spawn_z'),
            ],
            output='screen',
        ),
    ]
    if LaunchConfiguration('lio').perform(context) == 'true':
        map_dir = Path.home() / 'robot_data/sim/maps'
        map_dir.mkdir(parents=True, exist_ok=True)
        map_path = map_dir / f'nvwa-v3-{datetime.now():%Y%m%d-%H%M%S-%f}.pcd'
        print(f'/map_save 保存路径：{map_path}', flush=True)
        processes.append(Node(
            package='fast_lio',
            executable='fastlio_mapping',
            parameters=[
                str(workspace / 'config/mid360_fastlio.yaml'),
                {'use_sim_time': True, 'map_file_path': str(map_path)},
            ],
            output='screen',
        ))
    return processes


def generate_launch_description():
    domain = LaunchConfiguration('domain_id')
    return LaunchDescription([
        DeclareLaunchArgument('domain_id', default_value='87'),
        DeclareLaunchArgument('headless', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('lio', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('spawn_x', default_value='-2.2', description='雷达初始 X，单位 m'),
        DeclareLaunchArgument('spawn_y', default_value='0.5', description='雷达初始 Y，单位 m'),
        DeclareLaunchArgument('spawn_z', default_value='1.2', description='固定离地坐标 Z，单位 m'),
        SetEnvironmentVariable('ROS_DOMAIN_ID', domain),
        SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '1'),
        SetEnvironmentVariable('IGN_PARTITION', ['r2_sim_', domain]),
        OpaqueFunction(function=start_field),
    ])
