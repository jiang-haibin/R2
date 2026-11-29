# 可直接打开 USB 相机，也可订阅已有 ROS 相机话题。
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('yolo_ws')
    arguments = {
        'input_mode': ('camera', str), 'camera': ('0', str), 'video': ('', str),
        'image_topic': ('/camera/image_raw', str), 'show': ('false', bool),
        'publish_annotated': ('false', bool), 'fps': ('0.0', float),
        'conf': ('0.25', float), 'max_frames': ('0', int),
        'max_frame_age_ms': ('500.0', float),
        'model': (str(Path.home() / 'yolo_ws/models/yolo11n_ncnn_model'), str),
        'frame_id': ('camera_optical_frame', str),
    }
    actions = [DeclareLaunchArgument('params_file', default_value=share + '/config/detector.yaml')]
    actions.extend(DeclareLaunchArgument(name, default_value='',
                                        description=f'空值沿用配置或节点默认值 {default}')
                   for name, (default, _) in arguments.items())

    def create_node(context):
        # 只有明确传入的 launch 参数才覆盖 YAML，修改配置文件能够实际生效。
        overrides = {}
        for name, (_, kind) in arguments.items():
            raw = LaunchConfiguration(name).perform(context)
            if raw == '':
                continue
            if kind is bool:
                if raw.lower() not in ('true', 'false'):
                    raise ValueError(f'{name} 必须为 true 或 false')
                overrides[name] = raw.lower() == 'true'
            else:
                overrides[name] = kind(raw)
        return [Node(package='yolo_ws', executable='detector', name='detector',
                     namespace='yolo', output='screen',
                     parameters=[LaunchConfiguration('params_file').perform(context), overrides])]

    actions.append(OpaqueFunction(function=create_node))
    return LaunchDescription(actions)
