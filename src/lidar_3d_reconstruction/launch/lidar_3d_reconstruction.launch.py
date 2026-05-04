import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare(package='lidar_3d_reconstruction').find('lidar_3d_reconstruction')

    serial_port = LaunchConfiguration('serial_port')
    serial_baudrate = LaunchConfiguration('serial_baudrate')
    frame_id = LaunchConfiguration('frame_id')
    pwm_pin = LaunchConfiguration('pwm_pin')
    pwm_frequency_hz = LaunchConfiguration('pwm_frequency_hz')
    pulse_min_ms = LaunchConfiguration('pulse_min_ms')
    pulse_max_ms = LaunchConfiguration('pulse_max_ms')
    min_angle_deg = LaunchConfiguration('min_angle_deg')
    max_angle_deg = LaunchConfiguration('max_angle_deg')
    step_deg = LaunchConfiguration('step_deg')
    step_period_sec = LaunchConfiguration('step_period_sec')
    servo_axis = LaunchConfiguration('servo_axis')
    invert_servo_angle = LaunchConfiguration('invert_servo_angle')
    servo_angle_offset_deg = LaunchConfiguration('servo_angle_offset_deg')
    mount_roll_deg = LaunchConfiguration('mount_roll_deg')
    mount_pitch_deg = LaunchConfiguration('mount_pitch_deg')
    mount_yaw_deg = LaunchConfiguration('mount_yaw_deg')
    min_range_m = LaunchConfiguration('min_range_m')
    max_range_m = LaunchConfiguration('max_range_m')
    scan_stride = LaunchConfiguration('scan_stride')
    max_points = LaunchConfiguration('max_points')
    dry_run = LaunchConfiguration('dry_run')
    use_rviz = LaunchConfiguration('rviz')

    lidar_node = Node(
        package='sllidar_ros2',
        executable='sllidar_node',
        name='sllidar_node',
        output='screen',
        parameters=[{
            'channel_type': 'serial',
            'serial_port': serial_port,
            'serial_baudrate': ParameterValue(serial_baudrate, value_type=int),
            'frame_id': frame_id,
            'inverted': False,
            'angle_compensate': True,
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

    servo_node = Node(
        package='lidar_3d_reconstruction',
        executable='servo_sweep_node',
        name='servo_sweep_node',
        output='screen',
        parameters=[{
            'pwm_pin': ParameterValue(pwm_pin, value_type=int),
            'pwm_frequency_hz': ParameterValue(pwm_frequency_hz, value_type=float),
            'pulse_min_ms': ParameterValue(pulse_min_ms, value_type=float),
            'pulse_max_ms': ParameterValue(pulse_max_ms, value_type=float),
            'min_angle_deg': ParameterValue(min_angle_deg, value_type=float),
            'max_angle_deg': ParameterValue(max_angle_deg, value_type=float),
            'step_deg': ParameterValue(step_deg, value_type=float),
            'step_period_sec': ParameterValue(step_period_sec, value_type=float),
            'dry_run': ParameterValue(dry_run, value_type=bool),
        }],
    )

    reconstruction_node = Node(
        package='lidar_3d_reconstruction',
        executable='scan_to_pointcloud3d_node',
        name='scan_to_pointcloud3d_node',
        output='screen',
        parameters=[{
            'scan_topic': 'scan',
            'angle_topic': 'servo/angle_deg',
            'cloud_topic': 'lidar_3d/points',
            'frame_id': 'laser_3d_frame',
            'servo_axis': servo_axis,
            'invert_servo_angle': ParameterValue(invert_servo_angle, value_type=bool),
            'servo_angle_offset_deg': ParameterValue(servo_angle_offset_deg, value_type=float),
            'mount_roll_deg': ParameterValue(mount_roll_deg, value_type=float),
            'mount_pitch_deg': ParameterValue(mount_pitch_deg, value_type=float),
            'mount_yaw_deg': ParameterValue(mount_yaw_deg, value_type=float),
            'min_range_m': ParameterValue(min_range_m, value_type=float),
            'max_range_m': ParameterValue(max_range_m, value_type=float),
            'scan_stride': ParameterValue(scan_stride, value_type=int),
            'max_points': ParameterValue(max_points, value_type=int),
        }],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2_lidar_3d',
        arguments=['-d', os.path.join(pkg_share, 'rviz', 'lidar_3d.rviz')],
        output='screen',
        condition=IfCondition(use_rviz),
    )

    return LaunchDescription([
        DeclareLaunchArgument('serial_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('serial_baudrate', default_value='115200'),
        DeclareLaunchArgument('frame_id', default_value='laser_link'),
        DeclareLaunchArgument('pwm_pin', default_value='33'),
        DeclareLaunchArgument('pwm_frequency_hz', default_value='333.0'),
        DeclareLaunchArgument('pulse_min_ms', default_value='0.52'),
        DeclareLaunchArgument('pulse_max_ms', default_value='2.52'),
        DeclareLaunchArgument('min_angle_deg', default_value='-45.0'),
        DeclareLaunchArgument('max_angle_deg', default_value='45.0'),
        DeclareLaunchArgument('step_deg', default_value='1.0'),
        DeclareLaunchArgument('step_period_sec', default_value='0.08'),
        DeclareLaunchArgument('servo_axis', default_value='y'),
        DeclareLaunchArgument('invert_servo_angle', default_value='false'),
        DeclareLaunchArgument('servo_angle_offset_deg', default_value='0.0'),
        DeclareLaunchArgument('mount_roll_deg', default_value='0.0'),
        DeclareLaunchArgument('mount_pitch_deg', default_value='0.0'),
        DeclareLaunchArgument('mount_yaw_deg', default_value='0.0'),
        DeclareLaunchArgument('min_range_m', default_value='0.10'),
        DeclareLaunchArgument('max_range_m', default_value='8.0'),
        DeclareLaunchArgument('scan_stride', default_value='2'),
        DeclareLaunchArgument('max_points', default_value='250000'),
        DeclareLaunchArgument('dry_run', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),

        lidar_node,
        scan_filter_node,
        servo_node,
        reconstruction_node,
        rviz_node,
    ])
