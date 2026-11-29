"""启动一个用于手动扫图的国赛场地、虚拟雷达和可选 FAST-LIO2。"""

from datetime import datetime
import os
from pathlib import Path
import re
from xml.sax.saxutils import escape

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction
from launch.actions import SetEnvironmentVariable
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

DEFAULT_SIM_DOMAIN = '87'
_DECIMAL_DOMAIN_RE = re.compile(r'^(0|[1-9][0-9]*)$')


def _validate_decimal_domain(raw: str, source_name: str) -> str:
    # 拒绝空白字符与多位前导零（如 010）：ROS 2 Humble rcl 底层 strtoul(..., 0) 会按八进制解析成 8。
    if not _DECIMAL_DOMAIN_RE.match(raw) or int(raw) > 232:
        raise ValueError(
            f"无效的 {source_name}='{raw}'：须为 0..232 的十进制整数，不含空格与前导零"
            "（如使用 10 而非 010，避免与 ROS 2 底层八进制解析产生分叉）"
        )
    return raw


def _validate_localhost_only(raw: str) -> str:
    if raw not in ('0', '1'):
        raise ValueError(
            f"无效的 ROS_LOCALHOST_ONLY='{raw}'：ROS 2 底层仅识别 '0' 或 '1'（请勿填写 true/false）"
        )
    return raw


def _resolve_sim_domain(context):
    raw = LaunchConfiguration('domain_id').perform(context)
    resolved_domain = _validate_decimal_domain(raw, 'domain_id')
    env_domain = os.environ.get('ROS_DOMAIN_ID', '')
    if env_domain != '':
        _validate_decimal_domain(env_domain, 'ROS_DOMAIN_ID')
    caller_domain = env_domain if env_domain != '' else DEFAULT_SIM_DOMAIN

    raw_localhost = os.environ.get('ROS_LOCALHOST_ONLY', '')
    env_localhost = _validate_localhost_only(raw_localhost) if raw_localhost != '' else '1'
    env_partition = os.environ.get('IGN_PARTITION', '').strip()

    # 缺省域按 87 参与比较：仅当目标域未偏离调用者有效域且环境已设 IGN_PARTITION 时沿用自定义分区；
    # 显式传入不同 domain_id 时同步切换分区为 r2_sim_<domain_id>。
    if env_partition and resolved_domain == caller_domain:
        partition = env_partition
    else:
        partition = f'r2_sim_{resolved_domain}'

    if resolved_domain != caller_domain:
        caller_desc = f'ROS_DOMAIN_ID={env_domain}' if env_domain != '' else f'缺省域 {DEFAULT_SIM_DOMAIN}'
        print(
            f"[注意] 仿真启动域 domain_id={resolved_domain} 与当前终端 ({caller_desc}) 不同；"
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
    # 默认继承当前终端的 ROS_DOMAIN_ID（须为合法无前导零十进制数，未设置时回退 87）。
    env_domain = os.environ.get('ROS_DOMAIN_ID', '')
    default_domain = _validate_decimal_domain(env_domain, 'ROS_DOMAIN_ID') if env_domain != '' else DEFAULT_SIM_DOMAIN
    raw_localhost = os.environ.get('ROS_LOCALHOST_ONLY', '')
    if raw_localhost != '':
        _validate_localhost_only(raw_localhost)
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
