"""在独立通信域中启动 Gazebo Fortress 教学场景和 ROS 2 桥接。"""

import os
from pathlib import Path
import re

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction
from launch.actions import SetEnvironmentVariable
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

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
            f"禁止仿真使用实机保留域 {source_name}='{raw}'（避免虚拟传感器话题混入真车）；"
            "如需将 r2_ws 接入仿真，请在业务终端使用 ROS_DOMAIN_ID=87"
        )
    return raw


def _validate_localhost_only(raw: str) -> str:
    if raw not in ('0', '1'):
        raise ValueError(
            f"无效的 ROS_LOCALHOST_ONLY='{raw}'：ROS 2 底层仅识别 '0' 或 '1'（请勿填写 true/false）"
        )
    return raw


def start_sandbox(context):
    raw = LaunchConfiguration('domain_id').perform(context)
    resolved_domain = _validate_sim_domain(raw, 'domain_id')
    env_domain = os.environ.get('ROS_DOMAIN_ID', '')
    if env_domain != '':
        _validate_sim_domain(env_domain, 'ROS_DOMAIN_ID')
    caller_domain = env_domain if env_domain != '' else DEFAULT_SIM_DOMAIN

    raw_localhost = os.environ.get('ROS_LOCALHOST_ONLY', '')
    env_localhost = _validate_localhost_only(raw_localhost) if raw_localhost != '' else '1'
    env_partition = os.environ.get('IGN_PARTITION', '').strip()

    # 与 ros_env.sh 使用同一规则：仅当未切域且 env_partition 为非自动前缀自定义名时保留，否则重算。
    if env_partition and resolved_domain == caller_domain and not _AUTO_PARTITION_RE.match(env_partition):
        partition = env_partition
    else:
        partition = f'r2_sim_{resolved_domain}'

    if resolved_domain != caller_domain:
        caller_desc = f'ROS_DOMAIN_ID={env_domain}' if env_domain != '' else f'缺省域 {DEFAULT_SIM_DOMAIN}'
        print(
            f"[注意] 仿真启动域 domain_id={resolved_domain} 与当前终端 ({caller_desc}) 不同；"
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
    # 默认继承当前终端的 ROS_DOMAIN_ID（须为合法无前导零十进制数且非实机域 81，未设置时与仿真空间统一回退 87）。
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
        DeclareLaunchArgument(
            'headless', default_value='false', choices=['true', 'false'],
            description='使用 EGL 并且不打开 Gazebo 窗口',
        ),
        OpaqueFunction(function=start_sandbox),
    ])
