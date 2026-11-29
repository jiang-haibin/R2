from glob import glob
from setuptools import find_packages, setup

setup(
    name='yolo_ws', version='0.1.0', packages=find_packages(exclude=['tests']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/yolo_ws']),
        ('share/yolo_ws', ['package.xml']),
        ('share/yolo_ws/launch', glob('launch/*.launch.py')),
        ('share/yolo_ws/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'], zip_safe=False,
    maintainer='RC26 vision team', maintainer_email='rc26@example.invalid',
    description='YOLO11 NCNN Vulkan FP16 ROS 2 interface', license='Apache-2.0',
    entry_points={'console_scripts': ['detector = yolo_ws.detector_node:main']},
)
