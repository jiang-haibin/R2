"""启动一期模拟通信，速度来源由 MCU 节点内的显式模式选择。"""
import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml


def static_transforms(context):
    # 显式读标定文件，参数错误时停止启动，不发布猜测的安装关系。
    config_path = Path(LaunchConfiguration('tf_config').perform(context)).expanduser()
    with config_path.open(encoding='utf-8') as stream:
        config = yaml.safe_load(stream)
    if not isinstance(config, dict) or not isinstance(config.get('transforms'), list):
        raise ValueError('static_tf.yaml 必须包含 transforms 列表')
    nodes = []
    children = set()
    namespace = LaunchConfiguration('namespace').perform(context)
    for index, transform in enumerate(config['transforms']):
        if not isinstance(transform, dict):
            raise ValueError('每项静态 TF 必须是字典')
        parent, child = transform.get('parent'), transform.get('child')
        if not isinstance(parent, str) or not isinstance(child, str):
            raise ValueError('静态 TF 的 parent/child 必须是字符串')
        if not parent or not child or parent == child or child in children:
            raise ValueError('静态 TF 不能同父子、空名称或重复子坐标系')
        translation = transform.get('translation')
        rotation = transform.get('rotation_rpy')
        if not isinstance(translation, list) or not isinstance(rotation, list):
            raise ValueError('静态 TF 的 translation/rotation_rpy 必须是列表')
        if len(translation) != 3 or len(rotation) != 3:
            raise ValueError('静态 TF 的平移和 RPY 必须各有三个数值')
        values = translation + rotation
        if any(isinstance(value, bool) or not isinstance(value, (int, float))
               or not math.isfinite(value) for value in values):
            raise ValueError('静态 TF 只能包含有限数值，单位为米和弧度')
        children.add(child)
        arguments = []
        for flag, value in zip(('x', 'y', 'z', 'roll', 'pitch', 'yaw'), values):
            arguments.extend((f'--{flag}', str(value)))
        arguments.extend(('--frame-id', parent, '--child-frame-id', child))
        nodes.append(Node(
            package='tf2_ros', executable='static_transform_publisher',
            name=f'static_tf_{index}', namespace=namespace,
            arguments=arguments, output='screen',
            parameters=[{'use_sim_time': ParameterValue(
                LaunchConfiguration('use_sim_time'), value_type=bool)}],
        ))
    return nodes


def generate_launch_description():
    start_share = Path(get_package_share_directory('r2_start'))
    mcu_share = Path(get_package_share_directory('r2_mcu'))
    namespace = LaunchConfiguration('namespace')
    sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    monitor_port = ParameterValue(LaunchConfiguration('monitor_port'), value_type=int)
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value=''),
        DeclareLaunchArgument('transport', default_value='mock', choices=['mock', 'sim']),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('monitor', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('monitor_port', default_value='8080'),
        DeclareLaunchArgument('mcu_config', default_value=str(mcu_share / 'config/mcu.yaml')),
        DeclareLaunchArgument('tf_config', default_value=str(start_share / 'config/static_tf.yaml')),
        OpaqueFunction(function=static_transforms),
        Node(
            package='r2_mcu', executable='mcu', name='mcu', namespace=namespace,
            parameters=[LaunchConfiguration('mcu_config'), {
                'transport': LaunchConfiguration('transport'), 'use_sim_time': sim_time}],
            output='screen',
            # Gazebo 会持续执行最后一条速度，仿真 MCU 意外退出时连同场景一起停止。
            on_exit=[EmitEvent(event=Shutdown(reason='仿真 MCU 已退出'),
                               condition=LaunchConfigurationEquals('transport', 'sim'))],
        ),
        Node(
            package='r2_start', executable='monitor', name='r2_monitor', namespace=namespace,
            parameters=[{'port': monitor_port, 'use_sim_time': sim_time}],
            output='screen',
            condition=IfCondition(LaunchConfiguration('monitor')),
        ),
    ])
