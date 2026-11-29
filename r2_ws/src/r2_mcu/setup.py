from glob import glob
from setuptools import find_packages, setup

setup(
    name='r2_mcu',
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/r2_mcu']),
        ('share/r2_mcu', ['package.xml']),
        ('share/r2_mcu/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='RC vision team',
    maintainer_email='rc@example.invalid',
    description='R2 MCU interfaces with explicit mock transport',
    license='Apache-2.0',
    entry_points={'console_scripts': ['mcu = r2_mcu.mcu_node:main']},
)
