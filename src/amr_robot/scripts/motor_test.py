#!/usr/bin/env python3
"""Spin one MD02 motor port and show the encoder counts (wiring check, no ROS).

    ros2 run amr_robot motor_test.py PORT [VALUE] [SECONDS] [--pwm]

PORT 1..4 (M1..M4).  Default: closed-loop speed VALUE 10 pulses per 10 ms
(about 0.15 m/s wheel speed) for 2 s.  --pwm: open-loop PWM instead, VALUE in
percent (-100..100, default 30): turns the motor even with a bad encoder.
Stop robot.sh first (only one program may drive the board).  Wheels off
the ground.  Ctrl+C stops the motor.

    closed loop turns, counts change      motor and encoder fine
    PWM turns, closed loop does not       encoder (cable, phase) problem
    neither turns                         motor power wire or port problem
"""

import struct
import sys
import time

from i2c_device import I2CDevice

ADDRESS = 0x34
REG_BATTERY, REG_MOTOR_TYPE, REG_POLARITY = 0x00, 0x14, 0x15
REG_PWM, REG_SPEED, REG_ENCODERS = 0x1F, 0x33, 0x3C


def counts(board):
    return struct.unpack('<4i', board.read(REG_ENCODERS, 16))


def main():
    args = [a for a in sys.argv[1:] if not a.startswith('-')]
    pwm = '--pwm' in sys.argv
    if not args or args[0] not in '1234':
        print(__doc__)
        return
    port = int(args[0])
    value = int(args[1]) if len(args) > 1 else (30 if pwm else 10)
    seconds = float(args[2]) if len(args) > 2 else 2.0
    value = max(-100, min(100, value)) if pwm else max(-127, min(127, value))

    board = I2CDevice(1, ADDRESS)
    board.write(REG_MOTOR_TYPE, bytes([3]))
    time.sleep(0.01)
    board.write(REG_POLARITY, bytes([0]))
    time.sleep(0.01)
    battery = struct.unpack('<H', board.read(REG_BATTERY, 2))[0]
    print(f'battery register: {battery} (mV)')

    register = REG_PWM if pwm else REG_SPEED
    command = [0, 0, 0, 0]
    command[port - 1] = value
    before = counts(board)
    print(f'M{port}: {"PWM" if pwm else "speed"} {value} for {seconds} s')
    try:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            board.write(register, struct.pack('<4b', *command))
            time.sleep(0.1)
    except KeyboardInterrupt:
        pass
    finally:
        for reg in (REG_PWM, REG_SPEED):
            board.write(reg, struct.pack('<4b', 0, 0, 0, 0))
            time.sleep(0.01)
    time.sleep(0.3)
    after = counts(board)
    for i in range(4):
        mark = '  <- commanded' if i == port - 1 else ''
        print(f'M{i + 1}: {before[i]:>8} -> {after[i]:>8}   change {after[i] - before[i]:>+6}{mark}')
    board.close()


if __name__ == '__main__':
    main()
