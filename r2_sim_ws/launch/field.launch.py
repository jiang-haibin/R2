"""启动国赛场地、虚拟雷达，可选择 MCU 控制和 FAST-LIO2。"""

from datetime import datetime
import json
import math
import os
from pathlib import Path
import re
import sys
import xml.etree.ElementTree as ET
from xml.sax.saxutils import escape

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction
from launch.actions import SetEnvironmentVariable
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SIM_LIDAR_HEIGHT_M = 0.60
# R2 真车雷达安装位姿预设：(lidar_x, lidar_y, lidar_height, lidar_pitch_deg)，高度为光心距轮底行驶面 (m)
R2_REAL_LIDAR_MOUNTS = {
    'mid_front': (0.160, 0.0, 0.50, 10.0),    # 2026-12-14 路线 A 优选默认：不动臂 F1 平躺 + 中前 +16 cm / 50 cm / 10° (G01)
    'mid_front_53': (0.160, 0.0, 0.53, 10.0), # 2026-12-14 路线 A 宽隙对照：不动臂 F1b 平躺 + 中前 +16 cm / 53 cm / 10° (G04)
    'center': (0.0, 0.0, 0.44, 10.0),         # 历史对照保留：正装居中 44 cm / 10° (M5/G10，需斜臂 OBB 滤波)
    'front': (0.275, 0.0, 0.40, 15.0),        # 旧默认兜底并存：前横梁 40 cm / 15° (M1)
    'front_45': (0.275, 0.0, 0.45, 15.0),     # 历史高支架对照：前横梁 45 cm / 15°
}
R2_REAL_DEFAULT_MOUNT = 'mid_front'
R2_REAL_DEFAULT_LIDAR_X_M = 0.160
R2_REAL_DEFAULT_LIDAR_HEIGHT_M = 0.50
R2_REAL_DEFAULT_PITCH_DEG = 10.0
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
    detachable_joints_xml: str = '',
) -> str:
    """渲染参数化的真实 R2 车体 SDF：联动支架高度、雷达外参、大臂折展、抱石、万向轮与地石吸附插件。"""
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
        '__DETACHABLE_JOINTS__': detachable_joints_xml,
    }
    model_xml = sdf_text
    for key, val in replacements.items():
        model_xml = model_xml.replace(key, val)
    # 雷达不在前后主框横梁上（|x| < 0.22 m）时保留跨接左右纵梁的横担；前装于横梁时自动移除
    need_crossbar = abs(lidar_x) < 0.22
    if with_block and caster_collision and need_crossbar:
        return model_xml
    # 保留 ignition XML 命名空间前缀，避免重序列化后破坏 ignition:expressed_in 属性。
    ET.register_namespace('ignition', 'http://ignitionrobotics.org/schema')
    root = ET.fromstring(model_xml)
    for link in root.findall('.//link'):
        if not with_block:
            for visual in list(link.findall('visual')):
                if visual.get('name', '') == 'r2_earth_block':
                    link.remove(visual)
        if not need_crossbar:
            for visual in list(link.findall('visual')):
                if visual.get('name', '') == 'r2_lidar_center_crossbar':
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
    use_prior_fastlio = LaunchConfiguration('prior_fastlio').perform(context) == 'true'
    use_prior_pcd_reloc = LaunchConfiguration('prior_pcd_reloc').perform(context) == 'true'
    raw_env_crop = LaunchConfiguration('envelope_crop').perform(context).strip()
    use_envelope_crop = is_r2_real if raw_env_crop == 'auto' else (raw_env_crop == 'true')
    prior_voxel_size = _parse_optional_float(
        LaunchConfiguration('prior_voxel_size').perform(context), 0.05, 'prior_voxel_size', 0.02, 0.30
    )
    prior_max_match_sq_dist = _parse_optional_float(
        LaunchConfiguration('prior_max_match_sq_dist').perform(context), 0.64, 'prior_max_match_sq_dist', 0.04, 25.0
    )
    show_chassis = LaunchConfiguration('chassis').perform(context) == 'true'
    arm_folded = LaunchConfiguration('arm_folded').perform(context) == 'true'
    with_block = LaunchConfiguration('with_block').perform(context) == 'true'
    caster_collision = LaunchConfiguration('caster_collision').perform(context) == 'true'
    spawn_yaw = _parse_optional_float(
        LaunchConfiguration('spawn_yaw').perform(context), 0.0, 'spawn_yaw', -math.pi * 2.0, math.pi * 2.0
    )

    lidar_mount = LaunchConfiguration('lidar_mount').perform(context).strip() or R2_REAL_DEFAULT_MOUNT
    if lidar_mount not in R2_REAL_LIDAR_MOUNTS:
        raise ValueError(f"无效的 lidar_mount='{lidar_mount}'：仅支持 {sorted(R2_REAL_LIDAR_MOUNTS)}")
    mount_x, mount_y, mount_h, mount_pitch = R2_REAL_LIDAR_MOUNTS[lidar_mount]

    default_pitch = mount_pitch if is_r2_real else 0.0
    raw_pitch = LaunchConfiguration('lidar_pitch_deg').perform(context).strip()
    pitch_deg = _parse_pitch_deg(raw_pitch if raw_pitch != '' else str(default_pitch))
    pitch_rad = math.radians(pitch_deg)

    default_h = mount_h if is_r2_real else SIM_LIDAR_HEIGHT_M
    lidar_height = _parse_optional_float(
        LaunchConfiguration('lidar_height').perform(context),
        default_h,
        'lidar_height',
        0.25 if is_r2_real else 0.10,
        1.20,
    )
    default_lx = mount_x if is_r2_real else 0.0
    lidar_x = _parse_optional_float(
        LaunchConfiguration('lidar_x').perform(context), default_lx, 'lidar_x', -0.35, 0.35
    )
    default_ly = mount_y if is_r2_real else 0.0
    lidar_y = _parse_optional_float(
        LaunchConfiguration('lidar_y').perform(context), default_ly, 'lidar_y', -0.35, 0.35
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
    if use_prior_fastlio and not (use_lio and use_lio_odom_bridge):
        raise ValueError('prior_fastlio:=true 必须配合 lio:=true 与 lio_odom_bridge:=true 使用')
    if use_prior_fastlio and use_ideal_odom:
        raise ValueError('禁止同时启用 prior_fastlio:=true 与 ideal_odom:=true')
    if use_prior_fastlio and use_prior_pcd_reloc:
        raise ValueError('禁止同时启用 prior_fastlio:=true 与 prior_pcd_reloc:=true：冻结先验前端与外挂重定位后端请二选一')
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

    raw_blocks_json = LaunchConfiguration('blocks_json').perform(context).strip()
    blocks_spec: list[dict] = json.loads(raw_blocks_json) if raw_blocks_json else []
    if not isinstance(blocks_spec, list):
        raise ValueError('blocks_json 必须是 JSON 数组')
    block_names: list[str] = []
    for item in blocks_spec:
        bname = str(item.get('name', '')).strip()
        if not re.match(r'^[A-Za-z0-9_]+\Z', bname):
            raise ValueError(f'无效的地石名称 "{bname}"（仅允许字母/数字/下划线）')
        if bname in block_names:
            raise ValueError(f'存在重复地石名称：{bname}')
        block_names.append(bname)

    detachable_xml = ''
    bridge_config_path = workspace / 'config/field_bridge.yaml'
    if block_names:
        tools_dir = str(workspace / 'tools')
        if tools_dir not in sys.path:
            sys.path.insert(0, tools_dir)
        from sim_manipulator import (
            build_blocks_bridge_entries,
            render_detachable_joints_xml,
            render_earth_block_sdf,
        )
        if is_3d_physics:
            detachable_xml = render_detachable_joints_xml(block_names)
        base_bridge = yaml.safe_load(bridge_config_path.read_text(encoding='utf-8')) or []
        merged_bridge = list(base_bridge) + build_blocks_bridge_entries(block_names)
        resolved_dom = LaunchConfiguration('domain_id').perform(context)
        dyn_bridge = Path(f'/tmp/r2_sim_field_bridge_{resolved_dom}.yaml')
        dyn_bridge.write_text(yaml.safe_dump(merged_bridge, sort_keys=False), encoding='utf-8')
        bridge_config_path = dyn_bridge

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
            detachable_joints_xml=detachable_xml,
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
    effective_mount = 'custom'
    for m_name, (mx, my, mh, mp) in R2_REAL_LIDAR_MOUNTS.items():
        if (
            abs(lidar_x - mx) < 1e-4
            and abs(lidar_y - my) < 1e-4
            and abs(lidar_height - mh) < 1e-4
            and abs(pitch_deg - mp) < 1e-3
        ):
            effective_mount = m_name
            break
    mount_tag = f'mount={effective_mount}，' if is_r2_real else ''
    print(
        f'MID-360 仿真外参（{mount_tag}xyz=({lidar_x:.3f}, {lidar_y:.3f}, {lidar_height:.3f}) m，'
        f'lidar_pitch_deg={pitch_deg:.2f}° ({pitch_rad:.6f} rad)，轮底面={chassis_spawn_z:.2f} m）',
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
            parameters=[{'config_file': str(bridge_config_path)}],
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
    if block_names:
        block_tpl = (workspace / 'models/earth_block.sdf').read_text(encoding='utf-8')
        spawned_on_start: list[str] = []
        for item in blocks_spec:
            if not bool(item.get('spawn_on_start', False)):
                continue
            bname = str(item['name']).strip()
            bcolor = str(item.get('color', 'red')).strip()
            bx = float(item['x'])
            by = float(item['y'])
            bz = float(item.get('z', 0.778))
            byaw = math.radians(float(item.get('yaw_deg', 0.0)))
            bxml = render_earth_block_sdf(block_tpl, bname, color=bcolor)
            spawned_on_start.append(bname)
            processes.append(Node(
                package='ros_gz_sim',
                executable='create',
                arguments=[
                    '-world', 'nvwa_v3', '-string', bxml, '-name', bname,
                    '-x', f'{bx:.4f}', '-y', f'{by:.4f}', '-z', f'{bz:.4f}', '-Y', f'{byaw:.6f}',
                ],
                output='screen',
            ))
        if is_3d_physics:
            manip_script = workspace / 'tools/sim_manipulator.py'
            resolved_dom = LaunchConfiguration('domain_id').perform(context)
            blocks_file = Path(f'/tmp/r2_sim_blocks_{resolved_dom}.json')
            blocks_file.write_text(json.dumps(blocks_spec, ensure_ascii=False, indent=2), encoding='utf-8')
            print(
                f'已启用 3D 物理地石抓放仿真：托管 {block_names}（开局生成={spawned_on_start}，其余按任务延迟生成）',
                flush=True,
            )
            processes.append(ExecuteProcess(
                cmd=[
                    sys.executable, str(manip_script), '--ros-args',
                    '-p', 'use_sim_time:=true',
                    '-p', f'blocks_spec_file:={blocks_file}',
                    '-p', f'block_sdf_template:={workspace / "models/earth_block.sdf"}',
                ],
                output='screen',
            ))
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
        climber_script = workspace / 'tools/sim_climber.py'
        if use_prior_fastlio or use_prior_pcd_reloc:
            climber_odom_topic = '/localization/odom'
        elif use_lio_odom_bridge or use_ideal_odom:
            climber_odom_topic = '/odom'
        else:
            climber_odom_topic = '/sim/chassis/odom'
        processes.append(ExecuteProcess(
            cmd=[
                sys.executable, str(climber_script), '--ros-args',
                '-p', 'use_sim_time:=true',
                '-p', f'odom_topic:={climber_odom_topic}',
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
        raw_prior_pcd = LaunchConfiguration('prior_pcd').perform(context).strip()
        prior_pcd_path = (
            Path(raw_prior_pcd).expanduser()
            if raw_prior_pcd else (workspace / 'maps/field.pcd')
        )
        fastlio_overrides: dict = {'use_sim_time': True, 'map_file_path': str(map_path)}
        if use_envelope_crop:
            fastlio_overrides.update({
                'envelope.enable': True,
                'envelope.lidar_pos': [float(lidar_x), float(lidar_y), float(lidar_height)],
                'envelope.lidar_rpy_deg': [0.0, float(pitch_deg), 0.0],
                'envelope.body_box': [-0.41, 0.42, -0.44, 0.32, 0.02, 0.80],
                'envelope.carrying_block': bool(with_block),
                'envelope.block_box': [-0.25, 0.25, -0.73, -0.23, 0.03, 0.88],
            })
            print(
                f'已启用 FAST-LIO2 预处理包络盒：lidar=({lidar_x:.3f}, {lidar_y:.3f}, {lidar_height:.3f}) m, '
                f'pitch={pitch_deg:.1f}°, 初始抱石={with_block}',
                flush=True,
            )
        if use_prior_fastlio:
            if not prior_pcd_path.is_file():
                raise FileNotFoundError(f'冻结先验 PCD 地图不存在：{prior_pcd_path}')
            tools_dir = str(workspace / 'tools')
            if tools_dir not in sys.path:
                sys.path.insert(0, tools_dir)
            from lio_odom_bridge import RigidTransform3D
            from sim_ideal_odom import quaternion_from_rpy

            sp_x = float(LaunchConfiguration('spawn_x').perform(context))
            sp_y = float(LaunchConfiguration('spawn_y').perform(context))
            sp_z = chassis_spawn_z if is_3d_physics else 0.0
            t_map_base0 = RigidTransform3D((sp_x, sp_y, sp_z), quaternion_from_rpy(0.0, 0.0, spawn_yaw))
            t_base_lidar = RigidTransform3D((lidar_x, lidar_y, lidar_height), quaternion_from_rpy(0.0, pitch_rad, 0.0))
            t_mc = t_map_base0.compose(t_base_lidar)
            fastlio_overrides.update({
                'publish.map_en': False,
                'pcd_save.pcd_save_en': False,
                'prior.map_path': str(prior_pcd_path),
                'prior.freeze_map': True,
                'prior.voxel_size': float(prior_voxel_size),
                'prior.max_match_sq_dist': float(prior_max_match_sq_dist),
                'prior.init_pos': [float(t_mc.pos[0]), float(t_mc.pos[1]), float(t_mc.pos[2])],
                'prior.init_quat': [float(t_mc.quat[0]), float(t_mc.quat[1]), float(t_mc.quat[2]), float(t_mc.quat[3])],
            })
            print(
                f'已启用冻结先验图 Prior-Map FAST-LIO2：{prior_pcd_path} '
                f'(voxel={prior_voxel_size:.3f} m, sq_dist={prior_max_match_sq_dist:.2f})',
                flush=True,
            )
        print(f'FAST-LIO2 参数文件：{fastlio_cfg}', flush=True)
        print(f'/map_save 保存路径：{map_path}', flush=True)
        processes.append(Node(
            package='fast_lio',
            executable='fastlio_mapping',
            parameters=[
                str(fastlio_cfg),
                fastlio_overrides,
            ],
            output='screen',
        ))
        if use_lio_odom_bridge:
            lio_bridge_script = workspace / 'tools/lio_odom_bridge.py'
            bridge_cmd = [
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
                '-p', f'publish_localized_odom:={"true" if use_prior_fastlio else "false"}',
            ]
            if use_prior_fastlio:
                bridge_cmd.extend(['-p', f'prior_pcd_viz_path:={prior_pcd_path}'])
            processes.append(ExecuteProcess(cmd=bridge_cmd, output='screen'))
        if use_prior_pcd_reloc:
            if not prior_pcd_path.is_file():
                raise FileNotFoundError(f'先验 PCD 地图不存在：{prior_pcd_path}')
            reloc_script = workspace / 'tools/pcd_localizer.py'
            print(f'先验 PCD 重定位地图（旧双层后端）：{prior_pcd_path}', flush=True)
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
        DeclareLaunchArgument('blocks_json', default_value='[]',
                              description='可选 3D 物理地石 JSON 列表，例如 [{"name":"earth_block_1","x":-3.2,"y":-1.3,"z":0.778,"color":"red"}]'),
        DeclareLaunchArgument('lio', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('lio_odom_bridge', default_value='false', choices=['true', 'false'],
                              description='与 lio:=true 配合启用：把 FAST-LIO2 /Odometry 转为标准 odom→base_link/base_footprint、odom→camera_init 与 /odom 供 Nav2 闭环'),
        DeclareLaunchArgument('prior_fastlio', default_value='false', choices=['true', 'false'],
                              description='与 lio:=true lio_odom_bridge:=true 配合启用：单系统冻结先验图 Prior-Map FAST-LIO2（零外挂后端，与 prior_pcd_reloc 互斥）'),
        DeclareLaunchArgument('prior_voxel_size', default_value='0.05',
                              description='仅 prior_fastlio:=true 时生效：冻结先验 ikd-Tree 体素分辨率（m）'),
        DeclareLaunchArgument('prior_max_match_sq_dist', default_value='0.64',
                              description='仅 prior_fastlio:=true 时生效：IESKF 平面近邻最大平方距离门限（m^2，默认 0.64 即 0.8 m）'),
        DeclareLaunchArgument('prior_pcd_reloc', default_value='false', choices=['true', 'false'],
                              description='与 lio:=true lio_odom_bridge:=true 配合启用（旧双层后端并存）：在线用 pcd_localizer 校正 map→odom 动态 TF'),
        DeclareLaunchArgument('prior_pcd', default_value='',
                              description='先验重定位 .pcd 路径，留空默认 maps/field.pcd'),
        DeclareLaunchArgument('envelope_crop', default_value='auto', choices=['auto', 'true', 'false'],
                              description='FAST-LIO2 预处理包络盒开关：auto 对 r2_real/r2_real_3d 自动启用，过滤车体与动态抱石，保留车外地石'),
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
        DeclareLaunchArgument('lidar_mount', default_value=R2_REAL_DEFAULT_MOUNT,
                              choices=['mid_front', 'mid_front_53', 'center', 'front', 'front_45'],
                              description='仅 r2_real / r2_real_3d 时生效的雷达预设：mid_front=路线A中前 +16cm/50cm/10°(默认)、mid_front_53=中前 +16cm/53cm/10°、center=居中 44cm/10°、front=前装 40cm/15°(旧兜底)、front_45=前装 45cm/15°；显式传 lidar_x/y/height/pitch_deg 优先覆盖'),
        DeclareLaunchArgument('lidar_x', default_value='',
                              description='可选雷达光心车体 X 偏置（m），留空时按 lidar_mount（mid_front=0.16、center=0.0、front=0.275）'),
        DeclareLaunchArgument('lidar_y', default_value='',
                              description='可选雷达光心车体 Y 偏置（m），留空时按 lidar_mount（0.0）'),
        DeclareLaunchArgument('lidar_height', default_value='',
                              description='雷达光心离轮底行驶面高度（m），留空时 mid360=0.60、r2_real 按 lidar_mount（mid_front=0.50、center=0.44、front=0.40）'),
        DeclareLaunchArgument('lidar_pitch_deg', default_value='',
                              description='雷达绕车体 +Y 轴向车头俯倾角（度），留空时 mid360=0.0、r2_real 按 lidar_mount（mid_front=10.0、center=10.0、front=15.0）'),
        DeclareLaunchArgument('map_save_path', default_value='',
                              description='可选 /map_save 输出 .pcd 路径，留空按时间戳自动生成'),
        DeclareLaunchArgument('fastlio_config', default_value='',
                              description='可选 FAST-LIO2 参数 YAML 路径，留空使用默认 config/mid360_fastlio.yaml'),
        OpaqueFunction(function=start_field),
    ])
