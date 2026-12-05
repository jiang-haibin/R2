"""R2 裁剪版 Nav2 统一启动入口（绝不启动 AMCL，错开 /cmd_vel_nav 撞名）。

最小运行节点集：
  map_server -> planner_server -> bt_navigator -> controller_server
  -> (/cmd_vel_nav_raw) -> velocity_smoother -> (/cmd_vel_nav) -> r2_mcu

当 use_stvl:=true 时，叠加 nav2_stvl_override.yaml 并自动拉起 cloud_filter 节点。
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _build_nav_nodes(context):
    r2_nav_share = Path(get_package_share_directory('r2_nav'))
    map_raw = LaunchConfiguration('map').perform(context).strip()
    if not map_raw:
        raise ValueError(
            '必须通过 map:=/path/to/l1_map.yaml 显式指定二维地图 YAML 路径'
        )
    map_path = Path(map_raw).expanduser().resolve()
    if not map_path.is_file():
        raise FileNotFoundError(f'二维地图 YAML 不存在：{map_path}')

    params_path = Path(LaunchConfiguration('params_file').perform(context)).expanduser().resolve()
    if not params_path.is_file():
        raise FileNotFoundError(f'Nav2 参数文件不存在：{params_path}')

    use_sim_time = LaunchConfiguration('use_sim_time').perform(context) == 'true'
    use_stvl = LaunchConfiguration('use_stvl').perform(context) == 'true'
    autostart = LaunchConfiguration('autostart').perform(context) == 'true'

    bt_to_pose = str(r2_nav_share / 'config/bt_navigate_simple.xml')
    bt_through_poses = str(r2_nav_share / 'config/bt_navigate_through_poses_simple.xml')
    stvl_override = str(r2_nav_share / 'config/nav2_stvl_override.yaml')

    common_params = [str(params_path)]
    if use_stvl:
        common_params.append(stvl_override)
    common_params.append({'use_sim_time': use_sim_time})

    lifecycle_nodes = [
        'map_server',
        'controller_server',
        'planner_server',
        'bt_navigator',
        'velocity_smoother',
    ]

    nodes = [
        # 1. 单启 map_server，绝不调用官方 localization_launch.py（避免拉起 AMCL 抢发 map→odom）
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            parameters=common_params + [{'yaml_filename': str(map_path)}],
        ),
        # 2. 全局路径规划器（allow_unknown=false，严禁穿越台沿外禁区）
        Node(
            package='nav2_planner',
            executable='planner_server',
            name='planner_server',
            output='screen',
            parameters=common_params,
        ),
        # 3. 全向 DWB 局部控制器：输出改发内部 /cmd_vel_nav_raw，防止与 r2_mcu 撞名绕过平滑器
        Node(
            package='nav2_controller',
            executable='controller_server',
            name='controller_server',
            output='screen',
            parameters=common_params,
            remappings=[('cmd_vel', '/cmd_vel_nav_raw')],
        ),
        # 4. 极简行为树导航器（已彻底删除 BackUp / Spin）
        Node(
            package='nav2_bt_navigator',
            executable='bt_navigator',
            name='bt_navigator',
            output='screen',
            parameters=common_params + [{
                'default_nav_to_pose_bt_xml': bt_to_pose,
                'default_nav_through_poses_bt_xml': bt_through_poses,
            }],
        ),
        # 5. 速度平滑器：吃 /cmd_vel_nav_raw，输出平滑后的最终速度到 /cmd_vel_nav 给 r2_mcu 仲裁
        Node(
            package='nav2_velocity_smoother',
            executable='velocity_smoother',
            name='velocity_smoother',
            output='screen',
            parameters=common_params,
            remappings=[
                ('cmd_vel', '/cmd_vel_nav_raw'),
                ('cmd_vel_smoothed', '/cmd_vel_nav'),
            ],
        ),
        # 6. 生命周期管理器：统一配置并激活上述 5 个核心导航节点
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'autostart': autostart,
                'bond_timeout': 4.0,
                'node_names': lifecycle_nodes,
            }],
        ),
    ]

    if use_stvl:
        nodes.append(
            Node(
                package='r2_nav',
                executable='cloud_filter',
                name='cloud_filter',
                output='screen',
                parameters=[{
                    'use_sim_time': use_sim_time,
                    'input_topic': LaunchConfiguration('lidar_points_topic'),
                    'output_topic': '/r2/lidar_points_filtered',
                    'target_frame': 'base_footprint',
                    'carrying_block': ParameterValue(
                        LaunchConfiguration('carrying_block'), value_type=bool
                    ),
                }],
            )
        )

    return nodes


def generate_launch_description():
    r2_nav_share = Path(get_package_share_directory('r2_nav'))
    return LaunchDescription([
        DeclareLaunchArgument(
            'map',
            default_value=str(Path.home() / 'r2_sim_ws/maps/l1_map.yaml'),
            description='二维占据地图 YAML 路径（默认指向仿真 L1 封口图）',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=str(r2_nav_share / 'config/nav2_l1.yaml'),
            description='裁剪版 Nav2 参数 YAML 路径',
        ),
        DeclareLaunchArgument('use_sim_time', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument(
            'use_stvl', default_value='false', choices=['true', 'false'],
            description='Step 2 开关：开启 STVL 动态障碍时间衰减层并启动点云滤波节点',
        ),
        DeclareLaunchArgument(
            'lidar_points_topic', default_value='/livox/lidar/points',
            description='输入 PointCloud2 话题（供 cloud_filter 切片与自裁）',
        ),
        DeclareLaunchArgument(
            'carrying_block', default_value='false', choices=['true', 'false'],
            description='是否启用前方 350 mm 抱石 Self-CropBox 自裁盒',
        ),
        DeclareLaunchArgument('autostart', default_value='true', choices=['true', 'false']),
        OpaqueFunction(function=_build_nav_nodes),
    ])
