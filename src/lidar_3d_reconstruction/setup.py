from glob import glob
import os

from setuptools import find_packages, setup


package_name = 'lidar_3d_reconstruction'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='iise',
    maintainer_email='iise@todo.todo',
    description='2D LiDAR plus one-axis servo 3D point cloud reconstruction for RViz.',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'servo_sweep_node = lidar_3d_reconstruction.servo_sweep_node:main',
            'servo_pwm_cleanup = lidar_3d_reconstruction.servo_pwm_cleanup:main',
            'scan_to_pointcloud3d_node = lidar_3d_reconstruction.scan_to_pointcloud3d_node:main',
        ],
    },
)
