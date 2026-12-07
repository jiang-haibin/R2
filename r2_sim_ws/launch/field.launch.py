"""启动国赛场地、虚拟雷达，可选择 MCU 控制和 FAST-LIO2。"""

from datetime import datetime
import math
import os
from pathlib import Path
import re
import sys
import xml.etree.ElementTree as ET
from xml.sax.saxutils import escape

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction
from launch.actions import SetEnvironmentVariable
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SIM_LIDAR_HEIGHT_M = 0.60
DEFAULT_SIM_DOMAIN = '87'
REAL_RESERVED_DOMAIN = '81'
_DECIMAL_DOMAIN_RE = re.compile(r'^(0|[1-9][0-9]{0,2})\Z')
_AUTO_PARTITION_RE = re.compile(r'^r2_sim_[0-9]+\Z')


def _validate_sim_domain(raw: str, source_name: str) -> str:
    # \Z 严格锚定末尾（拒绝末尾 \n），最多三位纯十进制无前导零；并拦截实机保留域 81。
    if not _DECIMAL_DOMAIN_RE.match(raw) or int(raw) > 232:
        raise ValueError(
            f"无效的 {source_name}='{raw}'：须为 0..232 的十进制整数，不含空格、换行与前导零"
            "（如使用 10 而非 010，避免与 ROS 2 底层八进制解析产生分叉）"
        )
    if raw == REAL_RESERVED_DOMAIN:
        raise ValueError(
            f"禁止仿真使用实机保留域 {source_name}='{raw}'（避免虚拟 /livox/imu 等话题混入真车）；"
            "如需将 r2_ws 接入仿真，请在业务终端使用 ROS_DOMAIN_ID=87"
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
    resolved_domain = _validate_sim_domain(raw, 'domain_id')
    env_domain = os.environ.get('ROS_DOMAIN_ID', '')
    if env_domain != '':
        _validate_sim_domain(env_domain, 'ROS_DOMAIN_ID')
    caller_domain = env_domain if env_domain != '' else DEFAULT_SIM_DOMAIN

    raw_localhost = os.environ.get('ROS_LOCALHOST_ONLY', '')
    env_localhost = _validate_localhost_only(raw_localhost) if raw_localhost != '' else '1'
    env_partition = os.environ.get('IGN_PARTITION', '').strip()

    # 与 ros_env.sh 使用同一规则：仅当未切域且 env_partition 为非自动前缀自定义名（或恰好匹配当前域）时保留，否则重算。
    if env_partition and resolved_domain == caller_domain and not _AUTO_PARTITION_RE.match(env_partition):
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


def _build_model_xml(
    sdf_text: str,
    pattern_path: Path,
    show_chassis: bool,
    pitch_rad: float = 0.0,
) -> str:
    """替换雷达扫描图案路径与前倾角，并按开关决定是否保留纯视觉简化车身。"""
    model_xml = sdf_text.replace('__MID360_PATTERN__', escape(str(pattern_path)))
    model_xml = model_xml.replace('__MID360_PITCH_RAD__', f'{pitch_rad:.9f}')
    if show_chassis:
        return model_xml
    root = ET.fromstring(model_xml)
    for link in root.findall('.//link'):
        for visual in list(link.findall('visual')):
            if visual.get('name', '').startswith('chassis_'):
                link.remove(visual)
    return ET.tostring(root, encoding='unicode', xml_declaration=True)


def _parse_pitch_deg(raw: str) -> float:
    """解析并校验雷达前倾角（度），正值表示绕车体 +Y 轴向车头俯倾。"""
    pitch_deg = float(raw)
    if not math.isfinite(pitch_deg) or abs(pitch_deg) > 45.0:
        raise ValueError(f"无效的 lidar_pitch_deg='{raw}'：须为 [-45.0, 45.0] 内的有限数（单位度）")
    return pitch_deg


def start_field(context):
    env_actions = _resolve_sim_domain(context)
    workspace = Path(__file__).resolve().parents[1]
    use_mcu = LaunchConfiguration('mcu').perform(context) == 'true'
    use_lio = LaunchConfiguration('lio').perform(context) == 'true'
    use_ideal_odom = LaunchConfiguration('ideal_odom').perform(context) == 'true'
    show_chassis = LaunchConfiguration('chassis').perform(context) == 'true'
    pitch_deg = _parse_pitch_deg(LaunchConfiguration('lidar_pitch_deg').perform(context))
    pitch_rad = math.radians(pitch_deg)
    if use_lio and use_ideal_odom:
        raise ValueError(
            '禁止同时启用 lio:=true 与 ideal_odom:=true：'
            '理想定位与 LIO 传感器定位必须二选一，避免争抢 odom/map TF 发布权'
        )
    # 默认高度以轮下支承面为基准。旧的 spawn_z 参数仍按光心绝对场地高度解释。
    absolute_z = LaunchConfiguration('spawn_z').perform(context)
    if absolute_z:
        lidar_z = float(absolute_z)
    else:
        lidar_z = float(LaunchConfiguration('surface_z').perform(context)) + SIM_LIDAR_HEIGHT_M
    if not math.isfinite(lidar_z):
        raise ValueError('雷达光心场地高度须为有限数，单位 m')
    pattern = Path(get_package_share_directory('livox_mid360_gz_sim')) / 'config/mid360-real-centr.csv'
    if not pattern.is_file():
        raise FileNotFoundError(pattern)
    model_xml = _build_model_xml(
        (workspace / 'models/mid360.sdf').read_text(encoding='utf-8'),
        pattern,
        show_chassis=show_chassis,
        pitch_rad=pitch_rad,
    )
    print(f'MID-360 仿真安装前倾角：lidar_pitch_deg={pitch_deg:.2f}° ({pitch_rad:.6f} rad)', flush=True)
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
            # MCU 模式只桥接仲裁出口，原扫图键盘话题不会绕过 STOP。
            remappings=[('/sim/mid360/cmd_vel', '/sim/chassis/cmd_vel')] if use_mcu else [],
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
                '-z', str(lidar_z),
            ],
            output='screen',
        ),
    ]
    if use_mcu:
        comm_launch = Path(get_package_share_directory('r2_start')) / 'launch/comm.launch.py'
        processes.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(comm_launch)),
            launch_arguments={'transport': 'sim', 'use_sim_time': 'true'}.items(),
        ))
    if use_ideal_odom:
        ideal_odom_script = workspace / 'tools/sim_ideal_odom.py'
        processes.append(ExecuteProcess(
            cmd=[
                sys.executable, str(ideal_odom_script), '--ros-args',
                '-p', 'use_sim_time:=true',
                '-p', f"spawn_x:={float(LaunchConfiguration('spawn_x').perform(context))}",
                '-p', f"spawn_y:={float(LaunchConfiguration('spawn_y').perform(context))}",
                '-p', f'lidar_height:={SIM_LIDAR_HEIGHT_M}',
                '-p', f'lidar_pitch:={pitch_rad}',
            ],
            output='screen',
        ))
    if use_lio:
        raw_map_path = LaunchConfiguration('map_save_path').perform(context).strip()
        if raw_map_path:
            map_path = Path(raw_map_path).expanduser()
            map_path.parent.mkdir(parents=True, exist_ok=True)
        else:
            map_dir = Path.home() / 'robot_data/sim/maps'
            map_dir.mkdir(parents=True, exist_ok=True)
            map_path = map_dir / f'nvwa-v3-{datetime.now():%Y%m%d-%H%M%S-%f}.pcd'
        raw_fastlio_cfg = LaunchConfiguration('fastlio_config').perform(context).strip()
        if raw_fastlio_cfg:
            fastlio_cfg = Path(raw_fastlio_cfg).expanduser()
            if not fastlio_cfg.is_file():
                raise FileNotFoundError(f'FAST-LIO2 配置文件不存在：{fastlio_cfg}')
        else:
            fastlio_cfg = workspace / 'config/mid360_fastlio.yaml'
        print(f'FAST-LIO2 参数文件：{fastlio_cfg}', flush=True)
        print(f'/map_save 保存路径：{map_path}', flush=True)
        processes.append(Node(
            package='fast_lio',
            executable='fastlio_mapping',
            parameters=[
                str(fastlio_cfg),
                {'use_sim_time': True, 'map_file_path': str(map_path)},
            ],
            output='screen',
        ))
    return env_actions + processes


def generate_launch_description():
    # 默认继承当前终端的 ROS_DOMAIN_ID（须为合法无前导零十进制数且非实机域 81，未设置时回退 87）。
    env_domain = os.environ.get('ROS_DOMAIN_ID', '')
    default_domain = _validate_sim_domain(env_domain, 'ROS_DOMAIN_ID') if env_domain != '' else DEFAULT_SIM_DOMAIN
    raw_localhost = os.environ.get('ROS_LOCALHOST_ONLY', '')
    if raw_localhost != '':
        _validate_localhost_only(raw_localhost)
    return LaunchDescription([
        DeclareLaunchArgument(
            'domain_id', default_value=default_domain,
            description='仿真 ROS 域（默认继承当前终端 ROS_DOMAIN_ID，未设置时为 87，禁止使用实机域 81）',
        ),
        DeclareLaunchArgument('headless', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('chassis', default_value='true', choices=['true', 'false'],
                              description='显示 0.65×0.65 m 简化车体视觉结构（纯视觉无碰撞，false 仅显示裸雷达方块）'),
        DeclareLaunchArgument('lio', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('mcu', default_value='false', choices=['true', 'false'],
                              description='启用 MCU 速度仲裁并驱动理想底盘，默认保留手动扫图'),
        DeclareLaunchArgument('ideal_odom', default_value='false', choices=['true', 'false'],
                              description='阶段 1 理想定位适配：发标准 map→odom→base_link 与 /odom，与 lio:=true 互斥'),
        DeclareLaunchArgument('spawn_x', default_value='-2.2', description='雷达初始 X，单位 m'),
        DeclareLaunchArgument('spawn_y', default_value='0.5', description='雷达初始 Y，单位 m'),
        DeclareLaunchArgument('surface_z', default_value='0.60',
                              description='本次轮下水平行驶面的场地 Z（m），地面 0、L1 0.60、L2 0.90'),
        DeclareLaunchArgument('spawn_z', default_value='',
                              description='可选的光心绝对场地 Z（m），默认行驶面上方 0.60 m'),
        DeclareLaunchArgument('lidar_pitch_deg', default_value='0.0',
                              description='雷达绕车体 +Y 轴向车头俯倾角（度），正值为前倾'),
        DeclareLaunchArgument('map_save_path', default_value='',
                              description='可选 /map_save 输出 .pcd 路径，留空按时间戳自动生成'),
        DeclareLaunchArgument('fastlio_config', default_value='',
                              description='可选 FAST-LIO2 参数 YAML 路径，留空使用默认 config/mid360_fastlio.yaml'),
        OpaqueFunction(function=start_field),
    ])
