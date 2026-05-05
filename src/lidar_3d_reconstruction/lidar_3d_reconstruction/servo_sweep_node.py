#!/usr/bin/env python3
import atexit
import signal
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Float32


class ServoSweepNode(Node):
    """Sweep one PWM servo and publish the current reconstruction angle."""

    def __init__(self):
        super().__init__('servo_sweep_node')

        self.declare_parameter('pwm_pin', 33)
        self.declare_parameter('pwm_frequency_hz', 333.0)
        self.declare_parameter('min_angle_deg', 0.0)
        self.declare_parameter('max_angle_deg', 270.0)
        self.declare_parameter('calibrated_min_angle_deg', 0.0)
        self.declare_parameter('calibrated_max_angle_deg', 270.0)
        self.declare_parameter('step_deg', 1.0)
        self.declare_parameter('step_period_sec', 0.25)
        self.declare_parameter('control_mode', 'duty')
        self.declare_parameter('duty_min_percent', 16.0)
        self.declare_parameter('duty_max_percent', 83.0)
        self.declare_parameter('duty_center_percent', 50.0)
        self.declare_parameter('duty_step_percent', 1.0)
        self.declare_parameter('servo_command_center_deg', 90.0)
        self.declare_parameter('servo_command_min_deg', 0.0)
        self.declare_parameter('servo_command_max_deg', 180.0)
        self.declare_parameter('pulse_min_ms', 0.52)
        self.declare_parameter('pulse_max_ms', 2.52)
        self.declare_parameter('gpio_mode', 'BOARD')
        self.declare_parameter('dry_run', False)
        self.declare_parameter('center_on_shutdown', False)
        self.declare_parameter('disable_pwm_on_shutdown', True)

        self.pwm_pin = int(self.get_parameter('pwm_pin').value)
        self.pwm_frequency_hz = float(self.get_parameter('pwm_frequency_hz').value)
        self.min_angle_deg = float(self.get_parameter('min_angle_deg').value)
        self.max_angle_deg = float(self.get_parameter('max_angle_deg').value)
        self.calibrated_min_angle_deg = float(self.get_parameter('calibrated_min_angle_deg').value)
        self.calibrated_max_angle_deg = float(self.get_parameter('calibrated_max_angle_deg').value)
        self.step_deg = abs(float(self.get_parameter('step_deg').value))
        self.step_period_sec = float(self.get_parameter('step_period_sec').value)
        self.control_mode = str(self.get_parameter('control_mode').value).lower()
        self.duty_min_percent = float(self.get_parameter('duty_min_percent').value)
        self.duty_max_percent = float(self.get_parameter('duty_max_percent').value)
        self.duty_center_percent = float(self.get_parameter('duty_center_percent').value)
        self.duty_step_percent = abs(float(self.get_parameter('duty_step_percent').value))
        self.servo_command_center_deg = float(self.get_parameter('servo_command_center_deg').value)
        self.servo_command_min_deg = float(self.get_parameter('servo_command_min_deg').value)
        self.servo_command_max_deg = float(self.get_parameter('servo_command_max_deg').value)
        self.pulse_min_ms = float(self.get_parameter('pulse_min_ms').value)
        self.pulse_max_ms = float(self.get_parameter('pulse_max_ms').value)
        self.gpio_mode = str(self.get_parameter('gpio_mode').value)
        self.dry_run = bool(self.get_parameter('dry_run').value)
        self.center_on_shutdown = bool(self.get_parameter('center_on_shutdown').value)
        self.disable_pwm_on_shutdown = bool(self.get_parameter('disable_pwm_on_shutdown').value)

        if self.control_mode not in ('center', 'duty', 'pulse'):
            raise ValueError('control_mode must be center, duty, or pulse')
        if self.max_angle_deg < self.min_angle_deg:
            raise ValueError('max_angle_deg must be greater than or equal to min_angle_deg')
        if self.calibrated_max_angle_deg <= self.calibrated_min_angle_deg:
            raise ValueError('calibrated_max_angle_deg must be greater than calibrated_min_angle_deg')
        if self.control_mode == 'duty':
            if self.min_angle_deg < self.calibrated_min_angle_deg or self.max_angle_deg > self.calibrated_max_angle_deg:
                raise ValueError(
                    'duty mode requires min_angle_deg/max_angle_deg to stay within '
                    'calibrated_min_angle_deg/calibrated_max_angle_deg'
                )

        self.angle_pub = self.create_publisher(Float32, 'servo/angle_deg', 10)
        self.current_angle_deg = self.min_angle_deg
        self.direction = 1.0
        self.gpio = None
        self.pwm = None
        self._pwm_shutdown_done = False

        self._init_pwm()
        self._write_current_position()

        self.timer = self.create_timer(self.step_period_sec, self.timer_callback)
        self.get_logger().info(
            'Servo control started | mode=%s | angle %.1f..%.1f deg | pin %d | %.1f Hz | dry_run=%s'
            % (
                self.control_mode,
                self.min_angle_deg,
                self.max_angle_deg,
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

        start_duty = self._current_duty()
        self.pwm = GPIO.PWM(self.pwm_pin, int(round(self.pwm_frequency_hz)))
        self.pwm.ChangeDutyCycle(start_duty)
        self.pwm.start(start_duty)

        self.get_logger().info(
            'PWM initialized on pin %d, freq %.1f Hz, start duty %.1f%%'
            % (self.pwm_pin, self.pwm_frequency_hz, start_duty)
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

    def _angle_to_calibrated_duty(self, angle_deg):
        duty_span = self.duty_max_percent - self.duty_min_percent
        if duty_span <= 0:
            raise ValueError('duty_max_percent must be greater than duty_min_percent')

        calibrated_span = self.calibrated_max_angle_deg - self.calibrated_min_angle_deg
        if calibrated_span <= 0:
            raise ValueError('calibrated_max_angle_deg must be greater than calibrated_min_angle_deg')

        angle_deg = max(
            self.calibrated_min_angle_deg,
            min(self.calibrated_max_angle_deg, angle_deg),
        )
        ratio = (angle_deg - self.calibrated_min_angle_deg) / calibrated_span
        return self.duty_min_percent + ratio * duty_span

    def _duty_step_to_angle_step(self):
        duty_span = self.duty_max_percent - self.duty_min_percent
        if duty_span <= 0:
            raise ValueError('duty_max_percent must be greater than duty_min_percent')

        calibrated_span = self.calibrated_max_angle_deg - self.calibrated_min_angle_deg
        if calibrated_span <= 0:
            raise ValueError('calibrated_max_angle_deg must be greater than calibrated_min_angle_deg')

        return max(0.0, self.duty_step_percent * calibrated_span / duty_span)

    def _current_duty(self):
        if self.control_mode == 'center':
            return max(0.0, min(100.0, self.duty_center_percent))
        if self.control_mode == 'duty':
            return max(0.0, min(100.0, self._angle_to_calibrated_duty(self.current_angle_deg)))
        return self._angle_to_duty(self.current_angle_deg)

    def _current_angle(self):
        if self.control_mode == 'center':
            return (self.min_angle_deg + self.max_angle_deg) / 2.0
        if self.control_mode == 'duty':
            return self.current_angle_deg
        return self.current_angle_deg

    def _write_current_position(self):
        duty = self._current_duty()
        angle = self._current_angle()

        if self.pwm is not None:
            self.pwm.ChangeDutyCycle(duty)

        msg = Float32()
        msg.data = float(angle)
        self.angle_pub.publish(msg)
        self.get_logger().info('PWM duty=%.1f%% | angle=%.1f deg' % (duty, angle))

    def _write_servo_angle(self, reconstruction_angle_deg):
        duty = self._angle_to_duty(reconstruction_angle_deg)
        if self.pwm is not None:
            self.pwm.ChangeDutyCycle(duty)

        msg = Float32()
        msg.data = float(reconstruction_angle_deg)
        self.angle_pub.publish(msg)

    def timer_callback(self):
        self._write_current_position()

        if self.control_mode == 'center':
            return

        if self.max_angle_deg == self.min_angle_deg:
            return

        if self.control_mode == 'duty':
            angle_step = self._duty_step_to_angle_step()
            next_angle = self.current_angle_deg + self.direction * angle_step
            if next_angle >= self.max_angle_deg:
                next_angle = self.max_angle_deg
                self.direction = -1.0
            elif next_angle <= self.min_angle_deg:
                next_angle = self.min_angle_deg
                self.direction = 1.0
            self.current_angle_deg = next_angle
            return

        next_angle = self.current_angle_deg + self.direction * self.step_deg
        if next_angle >= self.max_angle_deg:
            next_angle = self.max_angle_deg
            self.direction = -1.0
        elif next_angle <= self.min_angle_deg:
            next_angle = self.min_angle_deg
            self.direction = 1.0
        self.current_angle_deg = next_angle

    def shutdown_pwm(self):
        if self._pwm_shutdown_done:
            return

        try:
            if hasattr(self, 'timer'):
                self.timer.cancel()

            if self.pwm is not None:
                if self.center_on_shutdown:
                    self.get_logger().info(
                        'Moving to calibrated center before shutdown: duty=%.1f%%'
                        % self.duty_center_percent
                    )
                    self.pwm.ChangeDutyCycle(max(0.0, min(100.0, self.duty_center_percent)))
                    time.sleep(0.3)

                if self.disable_pwm_on_shutdown:
                    self.get_logger().info('Stopping PWM output and cleaning up GPIO.')

                self.pwm.stop()
                self.pwm = None
        finally:
            if self.gpio is not None:
                self.gpio.cleanup()
                self.gpio = None
            self._pwm_shutdown_done = True



def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = ServoSweepNode()
    node.context.on_shutdown(node.shutdown_pwm)
    atexit.register(node.shutdown_pwm)

    def signal_handler(signum, frame):
        node.shutdown_pwm()
        sys.exit(0)

    signal.signal(signal.SIGINT, signal_handler)
    signal.signal(signal.SIGTERM, signal_handler)

    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.shutdown_pwm()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
