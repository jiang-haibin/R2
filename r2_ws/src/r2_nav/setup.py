from glob import glob
from setuptools import find_packages, setup

setup(
    name='r2_nav',
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/r2_nav']),
        ('share/r2_nav', ['package.xml']),
        ('share/r2_nav/launch', glob('launch/*.launch.py')),
        ('share/r2_nav/config', glob('config/*.yaml') + glob('config/*.xml') + glob('config/*.rviz')),
        ('share/r2_nav/docs', glob('docs/*.html')),
    ],
    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='RC vision team',
    maintainer_email='rc@example.invalid',
    description='R2 omnidirectional trimmed Nav2 configs, launch, and point cloud filter',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'cloud_filter = r2_nav.cloud_filter_node:main',
        ],
    },
)
