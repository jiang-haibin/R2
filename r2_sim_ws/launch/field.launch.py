"""启动一个用于手动扫图的国赛场地、虚拟雷达和可选 FAST-LIO2。"""

from datetime import datetime
import os
from pathlib import Path
from xml.sax.saxutils import escape

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction
from launch.actions import SetEnvironmentVariable
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _resolve_sim_domain(context):
    raw = LaunchConfiguration('domain_id').perform(context).strip()
    if not raw.isdigit() or int(raw) > 232:
        raise ValueError(f"无效的 domain_id='{raw}'：必须为 0..232 之间的整数")
    resolved_domain = str(int(raw))
    env_domain = os.environ.get('ROS_DOMAIN_ID', '').strip()
    env_localhost = os.environ.get('ROS_LOCALHOST_ONLY', '').strip() or '1'
    env_partition = os.environ.get('IGN_PARTITION', '').strip()

    # 若未偏离当前终端域且环境已设 IGN_PARTITION，沿用当前分区；否则与目标域保持同步。
    if env_partition and (not env_domain or resolved_domain == env_domain):
        partition = env_partition
    else:
        partition = f'r2_sim_{resolved_domain}'

    if env_domain and resolved_domain != env_domain:
        print(
            f"[注意] 仿真启动域 domain_id={resolved_domain} 与当前终端 ROS_DOMAIN_ID={env_domain} 不同；"
            f"观察话题与控制终端请统一使用 ROS_DOMAIN_ID={resolved_domain} IGN_PARTITION={partition}。",
            flush=True,
        )
    return [
        SetEnvironmentVariable('ROS_DOMAIN_ID', resolved_domain),
        SetEnvironmentVariable('ROS_LOCALHOST_ONLY', env_localhost),
        SetEnvironmentVariable('IGN_PARTITION', partition),
    ]


def start_field(context):
    env_actions = _resolve_sim_domain(context)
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
    return env_actions + processes


def generate_launch_description():
    # 默认继承当前终端的 ROS_DOMAIN_ID（未设置时回退 87），避免启动终端与观察终端落入不同域。
    default_domain = os.environ.get('ROS_DOMAIN_ID', '').strip() or '87'
    return LaunchDescription([
        DeclareLaunchArgument(
            'domain_id', default_value=default_domain,
            description='仿真 ROS 域（默认继承当前终端 ROS_DOMAIN_ID，未设置时为 87）',
        ),
        DeclareLaunchArgument('headless', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('lio', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('spawn_x', default_value='-2.2', description='雷达初始 X，单位 m'),
        DeclareLaunchArgument('spawn_y', default_value='0.5', description='雷达初始 Y，单位 m'),
        DeclareLaunchArgument('spawn_z', default_value='1.2', description='固定离地坐标 Z，单位 m'),
        OpaqueFunction(function=start_field),
    ])
