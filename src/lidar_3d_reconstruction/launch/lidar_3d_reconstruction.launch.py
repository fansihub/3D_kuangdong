import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _as_bool(value):
    return str(value).strip().lower() in ('1', 'true', 'yes', 'on')


def cleanup_servo_pwm(context, *args, **kwargs):
    pwm_pin = int(LaunchConfiguration('pwm_pin').perform(context))
    pwm_frequency_hz = float(LaunchConfiguration('pwm_frequency_hz').perform(context))

    try:
        import Hobot.GPIO as GPIO
    except Exception as exc:
        print('Cannot initialize Hobot.GPIO during launch shutdown cleanup: %s' % exc)
        return []

    GPIO.setwarnings(False)
    pwm = None
    try:
        GPIO.setmode(GPIO.BOARD)
        pwm = GPIO.PWM(pwm_pin, int(round(pwm_frequency_hz)))
        pwm.start(0)
        pwm.stop()
        print('Launch shutdown cleanup stopped PWM on pin %d.' % pwm_pin)
    except Exception as exc:
        print('Launch shutdown cleanup could not stop PWM on pin %d: %s' % (pwm_pin, exc))
    finally:
        if pwm is not None:
            try:
                pwm.stop()
            except Exception:
                pass
        try:
            GPIO.cleanup()
        except Exception:
            pass

    return []


def launch_setup(context, *args, **kwargs):
    pkg_share = FindPackageShare(package='lidar_3d_reconstruction').find('lidar_3d_reconstruction')

    mode = LaunchConfiguration('mode').perform(context).strip().lower()
    if mode not in ('2d', 'fixed_3d', 'servo_3d'):
        raise ValueError('mode must be 2d, fixed_3d, or servo_3d')

    use_scan_filter = _as_bool(LaunchConfiguration('use_scan_filter').perform(context))
    use_rviz = _as_bool(LaunchConfiguration('rviz').perform(context))

    serial_port = LaunchConfiguration('serial_port')
    serial_baudrate = LaunchConfiguration('serial_baudrate')
    frame_id = LaunchConfiguration('frame_id')
    pwm_pin = LaunchConfiguration('pwm_pin')
    pwm_frequency_hz = LaunchConfiguration('pwm_frequency_hz')
    pulse_min_ms = LaunchConfiguration('pulse_min_ms')
    pulse_max_ms = LaunchConfiguration('pulse_max_ms')
    control_mode = LaunchConfiguration('control_mode')
    duty_min_percent = LaunchConfiguration('duty_min_percent')
    duty_max_percent = LaunchConfiguration('duty_max_percent')
    duty_center_percent = LaunchConfiguration('duty_center_percent')
    duty_step_percent = LaunchConfiguration('duty_step_percent')
    min_angle_deg = LaunchConfiguration('min_angle_deg')
    max_angle_deg = LaunchConfiguration('max_angle_deg')
    calibrated_min_angle_deg = LaunchConfiguration('calibrated_min_angle_deg')
    calibrated_max_angle_deg = LaunchConfiguration('calibrated_max_angle_deg')
    step_deg = LaunchConfiguration('step_deg')
    step_period_sec = LaunchConfiguration('step_period_sec')
    servo_axis = LaunchConfiguration('servo_axis')
    invert_servo_angle = LaunchConfiguration('invert_servo_angle')
    servo_angle_offset_deg = LaunchConfiguration('servo_angle_offset_deg')
    fixed_angle_deg = LaunchConfiguration('fixed_angle_deg')
    mount_roll_deg = LaunchConfiguration('mount_roll_deg')
    mount_pitch_deg = LaunchConfiguration('mount_pitch_deg')
    mount_yaw_deg = LaunchConfiguration('mount_yaw_deg')
    min_range_m = LaunchConfiguration('min_range_m')
    max_range_m = LaunchConfiguration('max_range_m')
    scan_stride = LaunchConfiguration('scan_stride')
    max_points = LaunchConfiguration('max_points')
    dry_run = LaunchConfiguration('dry_run')
    center_on_shutdown = LaunchConfiguration('center_on_shutdown')
    disable_pwm_on_shutdown = LaunchConfiguration('disable_pwm_on_shutdown')

    actions = []

    lidar_remappings = [('scan', 'a1_scan')] if use_scan_filter else []
    actions.append(
        Node(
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
            remappings=lidar_remappings,
        )
    )

    if use_scan_filter:
        actions.append(
            Node(
                package='scan_filter',
                executable='scan_filter_node',
                name='scan_filter_node',
                output='screen',
            )
        )

    if mode == 'servo_3d':
        actions.append(
            Node(
                package='lidar_3d_reconstruction',
                executable='servo_sweep_node',
                name='servo_sweep_node',
                output='screen',
                parameters=[{
                    'pwm_pin': ParameterValue(pwm_pin, value_type=int),
                    'pwm_frequency_hz': ParameterValue(pwm_frequency_hz, value_type=float),
                    'pulse_min_ms': ParameterValue(pulse_min_ms, value_type=float),
                    'pulse_max_ms': ParameterValue(pulse_max_ms, value_type=float),
                    'control_mode': control_mode,
                    'duty_min_percent': ParameterValue(duty_min_percent, value_type=float),
                    'duty_max_percent': ParameterValue(duty_max_percent, value_type=float),
                    'duty_center_percent': ParameterValue(duty_center_percent, value_type=float),
                    'duty_step_percent': ParameterValue(duty_step_percent, value_type=float),
                    'min_angle_deg': ParameterValue(min_angle_deg, value_type=float),
                    'max_angle_deg': ParameterValue(max_angle_deg, value_type=float),
                    'calibrated_min_angle_deg': ParameterValue(
                        calibrated_min_angle_deg,
                        value_type=float,
                    ),
                    'calibrated_max_angle_deg': ParameterValue(
                        calibrated_max_angle_deg,
                        value_type=float,
                    ),
                    'step_deg': ParameterValue(step_deg, value_type=float),
                    'step_period_sec': ParameterValue(step_period_sec, value_type=float),
                    'dry_run': ParameterValue(dry_run, value_type=bool),
                    'center_on_shutdown': ParameterValue(center_on_shutdown, value_type=bool),
                    'disable_pwm_on_shutdown': ParameterValue(
                        disable_pwm_on_shutdown,
                        value_type=bool,
                    ),
                }],
            )
        )

    if mode in ('fixed_3d', 'servo_3d'):
        actions.append(
            Node(
                package='lidar_3d_reconstruction',
                executable='scan_to_pointcloud3d_node',
                name='scan_to_pointcloud3d_node',
                output='screen',
                parameters=[{
                    'scan_topic': 'scan',
                    'angle_source': 'fixed' if mode == 'fixed_3d' else 'topic',
                    'angle_topic': 'servo/angle_deg',
                    'fixed_angle_deg': ParameterValue(fixed_angle_deg, value_type=float),
                    'cloud_topic': 'lidar_3d/points',
                    'frame_id': 'laser_3d_frame',
                    'servo_axis': servo_axis,
                    'invert_servo_angle': ParameterValue(invert_servo_angle, value_type=bool),
                    'servo_angle_offset_deg': ParameterValue(
                        servo_angle_offset_deg,
                        value_type=float,
                    ),
                    'mount_roll_deg': ParameterValue(mount_roll_deg, value_type=float),
                    'mount_pitch_deg': ParameterValue(mount_pitch_deg, value_type=float),
                    'mount_yaw_deg': ParameterValue(mount_yaw_deg, value_type=float),
                    'min_range_m': ParameterValue(min_range_m, value_type=float),
                    'max_range_m': ParameterValue(max_range_m, value_type=float),
                    'scan_stride': ParameterValue(scan_stride, value_type=int),
                    'max_points': ParameterValue(max_points, value_type=int),
                }],
            )
        )

    if use_rviz:
        rviz_config = 'lidar_2d.rviz' if mode == '2d' else 'lidar_3d.rviz'
        actions.append(
            Node(
                package='rviz2',
                executable='rviz2',
                name='rviz2_lidar',
                arguments=['-d', os.path.join(pkg_share, 'rviz', rviz_config)],
                output='screen',
            )
        )

    if mode == 'servo_3d':
        actions.append(
            RegisterEventHandler(
                OnShutdown(on_shutdown=[
                    OpaqueFunction(function=cleanup_servo_pwm),
                ])
            )
        )

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='2d'),
        DeclareLaunchArgument('use_scan_filter', default_value='false'),
        DeclareLaunchArgument('serial_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('serial_baudrate', default_value='115200'),
        DeclareLaunchArgument('frame_id', default_value='laser_link'),
        DeclareLaunchArgument('pwm_pin', default_value='33'),
        DeclareLaunchArgument('pwm_frequency_hz', default_value='333.0'),
        DeclareLaunchArgument('pulse_min_ms', default_value='0.52'),
        DeclareLaunchArgument('pulse_max_ms', default_value='2.52'),
        DeclareLaunchArgument('control_mode', default_value='duty'),
        DeclareLaunchArgument('duty_min_percent', default_value='16.0'),
        DeclareLaunchArgument('duty_max_percent', default_value='83.0'),
        DeclareLaunchArgument('duty_center_percent', default_value='50.0'),
        DeclareLaunchArgument('duty_step_percent', default_value='1.0'),
        DeclareLaunchArgument('min_angle_deg', default_value='0.0'),
        DeclareLaunchArgument('max_angle_deg', default_value='270.0'),
        DeclareLaunchArgument('calibrated_min_angle_deg', default_value='0.0'),
        DeclareLaunchArgument('calibrated_max_angle_deg', default_value='270.0'),
        DeclareLaunchArgument('step_deg', default_value='1.0'),
        DeclareLaunchArgument('step_period_sec', default_value='0.25'),
        DeclareLaunchArgument('servo_axis', default_value='y'),
        DeclareLaunchArgument('invert_servo_angle', default_value='false'),
        DeclareLaunchArgument('servo_angle_offset_deg', default_value='0.0'),
        DeclareLaunchArgument('fixed_angle_deg', default_value='0.0'),
        DeclareLaunchArgument('mount_roll_deg', default_value='0.0'),
        DeclareLaunchArgument('mount_pitch_deg', default_value='0.0'),
        DeclareLaunchArgument('mount_yaw_deg', default_value='0.0'),
        DeclareLaunchArgument('min_range_m', default_value='0.10'),
        DeclareLaunchArgument('max_range_m', default_value='8.0'),
        DeclareLaunchArgument('scan_stride', default_value='2'),
        DeclareLaunchArgument('max_points', default_value='250000'),
        DeclareLaunchArgument('dry_run', default_value='false'),
        DeclareLaunchArgument('center_on_shutdown', default_value='false'),
        DeclareLaunchArgument('disable_pwm_on_shutdown', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        OpaqueFunction(function=launch_setup),
    ])
