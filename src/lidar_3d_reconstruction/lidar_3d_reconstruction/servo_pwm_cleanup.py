#!/usr/bin/env python3
import argparse


def main(args=None):
    parser = argparse.ArgumentParser(description='Stop PWM output on the servo pin.')
    parser.add_argument('--pwm-pin', type=int, default=33)
    parser.add_argument('--pwm-frequency-hz', type=float, default=333.0)
    parser.add_argument('--gpio-mode', choices=['BOARD', 'BCM'], default='BOARD')
    parsed_args = parser.parse_args(args)

    try:
        import Hobot.GPIO as GPIO
    except Exception as exc:
        print('Cannot initialize Hobot.GPIO; nothing to clean up: %s' % exc)
        return

    GPIO.setwarnings(False)
    pwm = None
    try:
        if parsed_args.gpio_mode == 'BOARD':
            GPIO.setmode(GPIO.BOARD)
        else:
            GPIO.setmode(GPIO.BCM)

        pwm = GPIO.PWM(parsed_args.pwm_pin, int(round(parsed_args.pwm_frequency_hz)))
        pwm.start(0)
        pwm.stop()
        print('Stopped PWM on pin %d.' % parsed_args.pwm_pin)
    finally:
        if pwm is not None:
            try:
                pwm.stop()
            except Exception:
                pass
        GPIO.cleanup()


if __name__ == '__main__':
    main()
