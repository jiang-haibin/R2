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
R2_REAL_DEFAULT_LIDAR_X_M = 0.275
R2_REAL_DEFAULT_LIDAR_HEIGHT_M = 0.40
R2_REAL_DEFAULT_PITCH_DEG = 15.0
R2_CHASSIS_TOP_Z_M = 0.2574
MID360_OPTIC_FROM_BASE_M = 0.0365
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


def _build_r2_real_xml(
    sdf_text: str,
    pattern_path: Path,
    mesh_dir: Path,
    lidar_x: float,
    lidar_y: float,
    lidar_z: float,
    pitch_rad: float,
    arm_folded: bool,
    with_block: bool,
    caster_collision: bool = True,
) -> str:
    """渲染参数化的真实 R2 车体 SDF：联动支架高度、雷达外参、大臂折展、抱石与万向轮碰撞开关。"""
    base_z = lidar_z - MID360_OPTIC_FROM_BASE_M * math.cos(pitch_rad)
    bracket_len = max(0.015, base_z - R2_CHASSIS_TOP_Z_M)
    bracket_mid_z = R2_CHASSIS_TOP_Z_M + 0.5 * bracket_len
    arm_stl = 'arm_folded.stl' if arm_folded else 'arm_open.stl'

    replacements = {
        '__MID360_PATTERN__': escape(str(pattern_path)),
        '__R2_MESH_DIR__': escape(mesh_dir.resolve().as_uri()),
        '__R2_ARM_STL__': arm_stl,
        '__LIDAR_X__': f'{lidar_x:.6f}',
        '__LIDAR_Y__': f'{lidar_y:.6f}',
        '__LIDAR_Z__': f'{lidar_z:.6f}',
        '__MID360_PITCH_RAD__': f'{pitch_rad:.9f}',
        '__BRACKET_MID_Z__': f'{bracket_mid_z:.6f}',
        '__BRACKET_LEN__': f'{bracket_len:.6f}',
    }
    model_xml = sdf_text
    for key, val in replacements.items():
        model_xml = model_xml.replace(key, val)
    if with_block and caster_collision:
        return model_xml
    # 保留 ignition XML 命名空间前缀，避免重序列化后破坏 ignition:expressed_in 属性。
    ET.register_namespace('ignition', 'http://ignitionrobotics.org/schema')
    root = ET.fromstring(model_xml)
    for link in root.findall('.//link'):
        if not with_block:
            for visual in list(link.findall('visual')):
                if visual.get('name', '') == 'r2_earth_block':
                    link.remove(visual)
        if not caster_collision:
            for col in list(link.findall('collision')):
                if col.get('name', '').startswith('caster_'):
                    link.remove(col)
    return ET.tostring(root, encoding='unicode', xml_declaration=True)


def _parse_pitch_deg(raw: str) -> float:
    """解析并校验雷达前倾角（度），正值表示绕车体 +Y 轴向车头俯倾。"""
    pitch_deg = float(raw)
    if not math.isfinite(pitch_deg) or abs(pitch_deg) > 45.0:
        raise ValueError(f"无效的 lidar_pitch_deg='{raw}'：须为 [-45.0, 45.0] 内的有限数（单位度）")
    return pitch_deg


def _parse_optional_float(raw: str, default: float, name: str, lo: float, hi: float) -> float:
    text = raw.strip()
    val = default if text == '' else float(text)
    if not math.isfinite(val) or val < lo or val > hi:
        raise ValueError(f"无效的 {name}='{raw}'：须在 [{lo}, {hi}] 范围内")
    return val


def start_field(context):
    env_actions = _resolve_sim_domain(context)
    workspace = Path(__file__).resolve().parents[1]
    robot_model = LaunchConfiguration('robot_model').perform(context)
    is_r2_real = robot_model in ('r2_real', 'r2_real_3d')
    is_3d_physics = robot_model == 'r2_real_3d'
    use_mcu = LaunchConfiguration('mcu').perform(context) == 'true'
    use_lio = LaunchConfiguration('lio').perform(context) == 'true'
    use_ideal_odom = LaunchConfiguration('ideal_odom').perform(context) == 'true'
    use_lio_odom_bridge = LaunchConfiguration('lio_odom_bridge').perform(context) == 'true'
    use_prior_pcd_reloc = LaunchConfiguration('prior_pcd_reloc').perform(context) == 'true'
    show_chassis = LaunchConfiguration('chassis').perform(context) == 'true'
    arm_folded = LaunchConfiguration('arm_folded').perform(context) == 'true'
    with_block = LaunchConfiguration('with_block').perform(context) == 'true'
    caster_collision = LaunchConfiguration('caster_collision').perform(context) == 'true'
    spawn_yaw = _parse_optional_float(
        LaunchConfiguration('spawn_yaw').perform(context), 0.0, 'spawn_yaw', -math.pi * 2.0, math.pi * 2.0
    )

    default_pitch = R2_REAL_DEFAULT_PITCH_DEG if is_r2_real else 0.0
    raw_pitch = LaunchConfiguration('lidar_pitch_deg').perform(context).strip()
    pitch_deg = _parse_pitch_deg(raw_pitch if raw_pitch != '' else str(default_pitch))
    pitch_rad = math.radians(pitch_deg)

    default_h = R2_REAL_DEFAULT_LIDAR_HEIGHT_M if is_r2_real else SIM_LIDAR_HEIGHT_M
    lidar_height = _parse_optional_float(
        LaunchConfiguration('lidar_height').perform(context),
        default_h,
        'lidar_height',
        0.25 if is_r2_real else 0.10,
        1.20,
    )
    default_lx = R2_REAL_DEFAULT_LIDAR_X_M if is_r2_real else 0.0
    lidar_x = _parse_optional_float(
        LaunchConfiguration('lidar_x').perform(context), default_lx, 'lidar_x', -0.35, 0.35
    )
    lidar_y = _parse_optional_float(
        LaunchConfiguration('lidar_y').perform(context), 0.0, 'lidar_y', -0.35, 0.35
    )

    if use_lio and use_ideal_odom:
        raise ValueError(
            '禁止同时启用 lio:=true 与 ideal_odom:=true：'
            '理想定位与 LIO 传感器定位必须二选一，避免争抢 odom/map TF 发布权'
        )
    if use_lio_odom_bridge and not use_lio:
        raise ValueError('lio_odom_bridge:=true 必须配合 lio:=true 使用')
    if use_lio_odom_bridge and use_ideal_odom:
        raise ValueError('禁止同时启用 lio_odom_bridge:=true 与 ideal_odom:=true')
    if use_prior_pcd_reloc and not (use_lio and use_lio_odom_bridge):
        raise ValueError('prior_pcd_reloc:=true 必须配合 lio:=true 与 lio_odom_bridge:=true 使用')
    if use_prior_pcd_reloc and use_ideal_odom:
        raise ValueError('禁止同时启用 prior_pcd_reloc:=true 与 ideal_odom:=true')
    # 默认高度以轮下支承面为基准。旧的 spawn_z 参数仍按光心绝对场地高度解释。
    surface_z = float(LaunchConfiguration('surface_z').perform(context))
    absolute_z = LaunchConfiguration('spawn_z').perform(context).strip()
    if absolute_z:
        lidar_world_z = float(absolute_z)
        chassis_spawn_z = lidar_world_z - lidar_height
    else:
        lidar_world_z = surface_z + lidar_height
        chassis_spawn_z = surface_z
    if not math.isfinite(lidar_world_z) or not math.isfinite(chassis_spawn_z):
        raise ValueError('出生高度须为有限数，单位 m')

    pattern = Path(get_package_share_directory('livox_mid360_gz_sim')) / 'config/mid360-real-centr.csv'
    if not pattern.is_file():
        raise FileNotFoundError(pattern)

    if is_r2_real:
        sdf_filename = 'r2_real_3d.sdf' if is_3d_physics else 'r2_real.sdf'
        r2_sdf_path = workspace / f'models/r2_real/{sdf_filename}'
        r2_mesh_dir = workspace / 'models/r2_real/meshes'
        if not r2_sdf_path.is_file():
            raise FileNotFoundError(r2_sdf_path)
        model_xml = _build_r2_real_xml(
            r2_sdf_path.read_text(encoding='utf-8'),
            pattern,
            r2_mesh_dir,
            lidar_x=lidar_x,
            lidar_y=lidar_y,
            lidar_z=lidar_height,
            pitch_rad=pitch_rad,
            arm_folded=arm_folded,
            with_block=with_block,
            caster_collision=caster_collision,
        )
        # 带重力模型出生微抬 5 mm，避免第 0 帧轮底与地面穿透弹跳
        spawn_model_z = chassis_spawn_z + (0.005 if is_3d_physics else 0.0)
        print(
            f'仿真车型：{robot_model}（真车 STL，干净边=+X，physics_3d={is_3d_physics}，'
            f'arm_folded={arm_folded}，with_block={with_block}，caster_collision={caster_collision}）',
            flush=True,
        )
    else:
        model_xml = _build_model_xml(
            (workspace / 'models/mid360.sdf').read_text(encoding='utf-8'),
            pattern,
            show_chassis=show_chassis,
            pitch_rad=pitch_rad,
        )
        spawn_model_z = lidar_world_z
    print(
        f'MID-360 仿真外参：xyz=({lidar_x:.3f}, {lidar_y:.3f}, {lidar_height:.3f}) m，'
        f'lidar_pitch_deg={pitch_deg:.2f}° ({pitch_rad:.6f} rad)，轮底面={chassis_spawn_z:.2f} m',
        flush=True,
    )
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
                '-z', str(spawn_model_z),
                '-Y', str(spawn_yaw),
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
    if is_3d_physics:
        swerve_script = workspace / 'tools/sim_swerve_drive.py'
        swerve_cmd_topic = '/sim/chassis/cmd_vel' if use_mcu else '/sim/mid360/cmd_vel'
        processes.append(ExecuteProcess(
            cmd=[
                sys.executable, str(swerve_script), '--ros-args',
                '-p', 'use_sim_time:=true',
                '-p', f'cmd_vel_topic:={swerve_cmd_topic}',
            ],
            output='screen',
        ))
    if use_ideal_odom:
        ideal_odom_script = workspace / 'tools/sim_ideal_odom.py'
        processes.append(ExecuteProcess(
            cmd=[
                sys.executable, str(ideal_odom_script), '--ros-args',
                '-p', 'use_sim_time:=true',
                '-p', f"spawn_x:={float(LaunchConfiguration('spawn_x').perform(context))}",
                '-p', f"spawn_y:={float(LaunchConfiguration('spawn_y').perform(context))}",
                '-p', f'spawn_z:={chassis_spawn_z if is_3d_physics else 0.0}',
                '-p', f'spawn_yaw:={spawn_yaw}',
                '-p', f'use_3d_pose:={"true" if is_3d_physics else "false"}',
                '-p', f'lidar_x:={lidar_x}',
                '-p', f'lidar_y:={lidar_y}',
                '-p', f'lidar_height:={lidar_height}',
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
        if use_lio_odom_bridge:
            lio_bridge_script = workspace / 'tools/lio_odom_bridge.py'
            processes.append(ExecuteProcess(
                cmd=[
                    sys.executable, str(lio_bridge_script), '--ros-args',
                    '-p', 'use_sim_time:=true',
                    '-p', f"spawn_x:={float(LaunchConfiguration('spawn_x').perform(context))}",
                    '-p', f"spawn_y:={float(LaunchConfiguration('spawn_y').perform(context))}",
                    '-p', f'spawn_z:={chassis_spawn_z if is_3d_physics else 0.0}',
                    '-p', f'spawn_yaw:={spawn_yaw}',
                    '-p', f'lidar_x:={lidar_x}',
                    '-p', f'lidar_y:={lidar_y}',
                    '-p', f'lidar_height:={lidar_height}',
                    '-p', f'lidar_pitch:={pitch_rad}',
                    '-p', f'publish_map_odom_tf:={"false" if use_prior_pcd_reloc else "true"}',
                ],
                output='screen',
            ))
        if use_prior_pcd_reloc:
            raw_prior_pcd = LaunchConfiguration('prior_pcd').perform(context).strip()
            prior_pcd_path = (
                Path(raw_prior_pcd).expanduser()
                if raw_prior_pcd else (workspace / 'maps/nvwa_v3_field.pcd')
            )
            if not prior_pcd_path.is_file():
                raise FileNotFoundError(f'先验 PCD 地图不存在：{prior_pcd_path}')
            reloc_script = workspace / 'tools/pcd_localizer.py'
            print(f'先验 PCD 重定位地图：{prior_pcd_path}', flush=True)
            processes.append(ExecuteProcess(
                cmd=[
                    sys.executable, str(reloc_script), '--ros-args',
                    '-p', 'use_sim_time:=true',
                    '-p', f'prior_pcd:={prior_pcd_path}',
                    '-p', f'lidar_x:={lidar_x}',
                    '-p', f'lidar_y:={lidar_y}',
                    '-p', f'lidar_height:={lidar_height}',
                    '-p', f'lidar_pitch:={pitch_rad}',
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
        DeclareLaunchArgument('robot_model', default_value='mid360', choices=['mid360', 'r2_real', 'r2_real_3d'],
                              description='仿真车型：mid360（简化方盒）、r2_real（无重力真车 STL）或 r2_real_3d（带重力与四轮全向关节的 3D 爬坡真车）'),
        DeclareLaunchArgument('chassis', default_value='true', choices=['true', 'false'],
                              description='仅 robot_model:=mid360 时生效：显示 0.65×0.65 m 简化车体视觉结构'),
        DeclareLaunchArgument('arm_folded', default_value='true', choices=['true', 'false'],
                              description='仅 r2_real / r2_real_3d 时生效：true 为大臂折回检录态，false 为斜伸作业态'),
        DeclareLaunchArgument('with_block', default_value='false', choices=['true', 'false'],
                              description='仅 r2_real / r2_real_3d 时生效：是否在右侧夹爪显示 350 mm 抱持地石'),
        DeclareLaunchArgument('caster_collision', default_value='true', choices=['true', 'false'],
                              description='仅 robot_model:=r2_real_3d 时生效：是否启用车尾离地 6.1 mm 万向轮碰撞体'),
        DeclareLaunchArgument('lio', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('lio_odom_bridge', default_value='false', choices=['true', 'false'],
                              description='与 lio:=true 配合启用：把 FAST-LIO2 /Odometry 转为标准 odom→base_link/base_footprint、odom→camera_init 与 /odom 供 Nav2 闭环'),
        DeclareLaunchArgument('prior_pcd_reloc', default_value='false', choices=['true', 'false'],
                              description='与 lio:=true lio_odom_bridge:=true 配合启用：在线用先验 .pcd 地图匹配校正 map→odom 动态 TF，消除开环漂移'),
        DeclareLaunchArgument('prior_pcd', default_value='',
                              description='先验重定位 .pcd 路径，留空默认 maps/nvwa_v3_field.pcd'),
        DeclareLaunchArgument('mcu', default_value='false', choices=['true', 'false'],
                              description='启用 MCU 速度仲裁并驱动理想底盘，默认保留手动扫图'),
        DeclareLaunchArgument('ideal_odom', default_value='false', choices=['true', 'false'],
                              description='阶段 1 理想定位适配：发标准 map→odom→base_link 与 /odom，与 lio:=true 互斥'),
        DeclareLaunchArgument('spawn_x', default_value='-2.2', description='车体/雷达初始 X，单位 m'),
        DeclareLaunchArgument('spawn_y', default_value='0.5', description='车体/雷达初始 Y，单位 m'),
        DeclareLaunchArgument('spawn_yaw', default_value='0.0', description='车体初始朝向 yaw（rad，0=+X 东，-1.5708=-Y 南/朝西坡顶）'),
        DeclareLaunchArgument('surface_z', default_value='0.60',
                              description='本次轮下水平行驶面的场地 Z（m），地面 0、L1 0.60、L2 0.90'),
        DeclareLaunchArgument('spawn_z', default_value='',
                              description='可选的光心绝对场地 Z（m），留空时按 surface_z + lidar_height 计算'),
        DeclareLaunchArgument('lidar_x', default_value='',
                              description='可选雷达光心车体 X 偏置（m），留空时 mid360=0.0、r2_real=0.275'),
        DeclareLaunchArgument('lidar_y', default_value='0.0',
                              description='雷达光心车体 Y 偏置（m）'),
        DeclareLaunchArgument('lidar_height', default_value='',
                              description='雷达光心离轮底行驶面高度（m），留空时 mid360=0.60、r2_real=0.40（可传 0.45 切至 45 cm 方案）'),
        DeclareLaunchArgument('lidar_pitch_deg', default_value='',
                              description='雷达绕车体 +Y 轴向车头俯倾角（度），留空时 mid360=0.0、r2_real=15.0'),
        DeclareLaunchArgument('map_save_path', default_value='',
                              description='可选 /map_save 输出 .pcd 路径，留空按时间戳自动生成'),
        DeclareLaunchArgument('fastlio_config', default_value='',
                              description='可选 FAST-LIO2 参数 YAML 路径，留空使用默认 config/mid360_fastlio.yaml'),
        OpaqueFunction(function=start_field),
    ])
