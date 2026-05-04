#!/usr/bin/env python3
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32


class ServoSweepNode(Node):
    """Sweep one PWM servo and publish the current reconstruction angle."""

    def __init__(self):
        super().__init__('servo_sweep_node')

        self.declare_parameter('pwm_pin', 33)
        self.declare_parameter('pwm_frequency_hz', 333.0)
        self.declare_parameter('min_angle_deg', -45.0)
        self.declare_parameter('max_angle_deg', 45.0)
        self.declare_parameter('step_deg', 1.0)
        self.declare_parameter('step_period_sec', 0.08)
        self.declare_parameter('servo_command_center_deg', 90.0)
        self.declare_parameter('servo_command_min_deg', 0.0)
        self.declare_parameter('servo_command_max_deg', 180.0)
        self.declare_parameter('pulse_min_ms', 0.52)
        self.declare_parameter('pulse_max_ms', 2.52)
        self.declare_parameter('gpio_mode', 'BOARD')
        self.declare_parameter('dry_run', False)
        self.declare_parameter('center_on_shutdown', True)

        self.pwm_pin = int(self.get_parameter('pwm_pin').value)
        self.pwm_frequency_hz = float(self.get_parameter('pwm_frequency_hz').value)
        self.min_angle_deg = float(self.get_parameter('min_angle_deg').value)
        self.max_angle_deg = float(self.get_parameter('max_angle_deg').value)
        self.step_deg = abs(float(self.get_parameter('step_deg').value))
        self.step_period_sec = float(self.get_parameter('step_period_sec').value)
        self.servo_command_center_deg = float(self.get_parameter('servo_command_center_deg').value)
        self.servo_command_min_deg = float(self.get_parameter('servo_command_min_deg').value)
        self.servo_command_max_deg = float(self.get_parameter('servo_command_max_deg').value)
        self.pulse_min_ms = float(self.get_parameter('pulse_min_ms').value)
        self.pulse_max_ms = float(self.get_parameter('pulse_max_ms').value)
        self.gpio_mode = str(self.get_parameter('gpio_mode').value)
        self.dry_run = bool(self.get_parameter('dry_run').value)
        self.center_on_shutdown = bool(self.get_parameter('center_on_shutdown').value)

        self.angle_pub = self.create_publisher(Float32, 'servo/angle_deg', 10)
        self.current_angle_deg = self.min_angle_deg
        self.direction = 1.0
        self.gpio = None
        self.pwm = None

        self._init_pwm()
        self._write_servo_angle(self.current_angle_deg)

        self.timer = self.create_timer(self.step_period_sec, self.timer_callback)
        self.get_logger().info(
            'Servo sweep started | angle %.1f..%.1f deg | step %.2f deg | pin %d | %.1f Hz | dry_run=%s'
            % (
                self.min_angle_deg,
                self.max_angle_deg,
                self.step_deg,
                self.pwm_pin,
                self.pwm_frequency_hz,
                self.dry_run,
            )
        )

    def _init_pwm(self):
        if self.dry_run:
            self.get_logger().warn('dry_run=true: PWM output is disabled, only publishing servo angle.')
            return

        try:
            import Hobot.GPIO as GPIO
        except ImportError:
            self.dry_run = True
            self.get_logger().error(
                'Cannot import Hobot.GPIO. Running in dry-run mode. '
                'Install/run on an RDK board to drive PWM.'
            )
            return

        self.gpio = GPIO

        GPIO.setwarnings(False)

        mode = self.gpio_mode.upper()
        if mode == 'BOARD':
            GPIO.setmode(GPIO.BOARD)
        elif mode == 'BCM':
            GPIO.setmode(GPIO.BCM)
        else:
            raise ValueError('gpio_mode must be BOARD or BCM')

        self.pwm = GPIO.PWM(self.pwm_pin, int(round(self.pwm_frequency_hz)))

        # 先用和测试程序一样的初始 duty
        self.pwm.ChangeDutyCycle(25)
        self.pwm.start(25)

        self.get_logger().info(
            'PWM initialized on pin %d, freq %.1f Hz, start duty 25%%'
            % (self.pwm_pin, self.pwm_frequency_hz)
        )

    def _angle_to_duty(self, reconstruction_angle_deg):
        command_angle = self.servo_command_center_deg + reconstruction_angle_deg
        command_angle = max(self.servo_command_min_deg, min(self.servo_command_max_deg, command_angle))

        command_span = self.servo_command_max_deg - self.servo_command_min_deg
        if command_span <= 0:
            raise ValueError('servo_command_max_deg must be greater than servo_command_min_deg')

        pulse_ms = self.pulse_min_ms + (
            (command_angle - self.servo_command_min_deg) / command_span
        ) * (self.pulse_max_ms - self.pulse_min_ms)

        period_ms = 1000.0 / self.pwm_frequency_hz
        return max(0.0, min(100.0, (pulse_ms / period_ms) * 100.0))

    def _write_servo_angle(self, reconstruction_angle_deg):
        duty = self._angle_to_duty(reconstruction_angle_deg)
        if self.pwm is not None:
            self.pwm.ChangeDutyCycle(duty)

        msg = Float32()
        msg.data = float(reconstruction_angle_deg)
        self.angle_pub.publish(msg)

    def timer_callback(self):
        if not hasattr(self, 'test_duty'):
            self.test_duty = 25.0
            self.test_incr = 5.0

        if self.pwm is not None:
            self.pwm.ChangeDutyCycle(self.test_duty)

        self.get_logger().info('PWM duty=%.1f%%' % self.test_duty)

        if self.test_duty >= 100:
            self.test_incr = -5.0
        elif self.test_duty <= 0:
            self.test_incr = 5.0

        self.test_duty += self.test_incr

    def shutdown_pwm(self):
        if self.center_on_shutdown:
            self._write_servo_angle(0.0)
            time.sleep(0.3)

        if self.pwm is not None:
            self.pwm.stop()
        if self.gpio is not None:
            self.gpio.cleanup()


def main(args=None):
    rclpy.init(args=args)
    node = ServoSweepNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown_pwm()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
