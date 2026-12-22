import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'amr_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Kiet Huynh',
    maintainer_email='tkiethuynh@users.noreply.github.com',
    description='ROS 2 Humble bringup, camera bridge, and sensor launch for the AMR Jetson Nano 2GB.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'camera_bridge = amr_bringup.camera_bridge:main',
            'lidar_bridge = amr_bringup.lidar_bridge:main',
            'yolo_bridge = amr_bringup.yolo_bridge:main',
        ],
    },
)
