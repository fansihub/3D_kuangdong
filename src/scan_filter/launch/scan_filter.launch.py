import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    # Get the package share directory
    pkg_dir = get_package_share_directory('scan_filter')
    

    return LaunchDescription([
        Node(
            package='scan_filter',
            executable='scan_filter_node',
            name='scan_filter_node',
            output='screen',
            parameters=[
                {'filter_threshold': 0.3},
            ]
        )
    ])