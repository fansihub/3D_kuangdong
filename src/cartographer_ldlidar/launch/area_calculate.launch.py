import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    cartographer_share = FindPackageShare(package='cartographer_ldlidar').find('cartographer_ldlidar')

    channel_type = LaunchConfiguration('channel_type')
    serial_port = LaunchConfiguration('serial_port')
    serial_baudrate = LaunchConfiguration('serial_baudrate')
    frame_id = LaunchConfiguration('frame_id')
    inverted = LaunchConfiguration('inverted')
    angle_compensate = LaunchConfiguration('angle_compensate')
    use_rviz = LaunchConfiguration('rviz')

    lidar_node = Node(
        package='sllidar_ros2',
        executable='sllidar_node',
        name='sllidar_node',
        output='screen',
        parameters=[{
            'channel_type': channel_type,
            'serial_port': serial_port,
            'serial_baudrate': serial_baudrate,
            'frame_id': frame_id,
            'inverted': inverted,
            'angle_compensate': angle_compensate,
        }],
        remappings=[
            ('scan', 'a1_scan'),
        ],
    )

    scan_filter_node = Node(
        package='scan_filter',
        executable='scan_filter_node',
        name='scan_filter_node',
        output='screen',
    )

    cartographer_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(cartographer_share, 'launch', 'cartographer_pure_laser.launch.py')
        ),
        launch_arguments={
            'rviz': use_rviz,
        }.items(),
    )

    map_analyzer_node = Node(
        package='map_analyzer',
        executable='fixed_map_analyzer',
        name='direct_laser_analyzer',
        output='screen',
    )

    qt_gui_node = Node(
        package='qt_ros2_gui',
        executable='qt_ros2_gui_node',
        name='qt_ros2_gui_node',
        output='screen',
    )

    return LaunchDescription([
        LogInfo(msg='Starting Area_calculate system with a single ROS2 launch file.'),

        DeclareLaunchArgument(
            'channel_type',
            default_value='serial',
            description='SLLIDAR communication channel type.',
        ),
        DeclareLaunchArgument(
            'serial_port',
            default_value='/dev/ttyUSB0',
            description='Serial port connected to the SLLIDAR.',
        ),
        DeclareLaunchArgument(
            'serial_baudrate',
            default_value='115200',
            description='Serial baudrate for SLLIDAR A1.',
        ),
        DeclareLaunchArgument(
            'frame_id',
            default_value='laser_link',
            description='Laser frame id used by Cartographer.',
        ),
        DeclareLaunchArgument(
            'inverted',
            default_value='false',
            description='Whether to invert scan data.',
        ),
        DeclareLaunchArgument(
            'angle_compensate',
            default_value='true',
            description='Whether to enable angle compensation for scan data.',
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='false',
            description='Whether to start RViz with the Cartographer map config.',
        ),

        lidar_node,
        scan_filter_node,
        cartographer_launch,
        map_analyzer_node,
        qt_gui_node,
    ])
