#!/usr/bin/env python3
"""MPU6050 gyro and accelerometer over I2C (real robot).

    /amr/imu  sensor_msgs/Imu, 100 Hz: angular_velocity (rad/s) and
              linear_acceleration (m/s^2); no orientation (covariance[0] = -1)

The Kalman filter uses only angular_velocity.z (positive = turning left).
At start the robot must stand still for calibration_time: the mean gyro
reading is taken as bias and subtracted; nothing is published until then.
The filter also tracks a remaining slow bias.

Parameters: config/robot_hw.yaml.
"""

import math
import struct
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Imu

from i2c_device import I2CDevice

REG_SMPLRT_DIV = 0x19
REG_CONFIG = 0x1A
REG_GYRO_CONFIG = 0x1B
REG_ACCEL_CONFIG = 0x1C
REG_DATA = 0x3B                 # accel x y z, temp, gyro x y z (14 bytes)
REG_PWR_MGMT_1 = 0x6B
REG_WHO_AM_I = 0x75

GYRO_SCALE = math.radians(1.0 / 131.0)   # +-250 deg/s range
ACCEL_SCALE = 9.80665 / 16384.0          # +-2 g range


class MPU6050Driver(Node):
    def __init__(self):
        super().__init__('mpu6050_driver')
        p = self.declare_parameter
        bus = p('i2c_bus', 1).value
        address = p('address', 0x68).value
        rate = p('rate', 100.0).value
        # axis signs (chip x y z -> robot x forward, y left, z up)
        self.signs = list(p('axis_signs', [1.0, 1.0, 1.0]).value)
        self.gyro_noise = p('gyro_noise_std', 0.01).value          # rad/s
        # true rate / measured rate, from the floor calibration (marker turns)
        self.gyro_scale = p('gyro_scale', 1.0).value
        self.calibration_samples = int(p('calibration_time', 2.0).value * rate)

        self.chip = I2CDevice(bus, address)
        self.ready = False
        self.last_setup = -1e9
        self.failed = 0

        self.sum = [0.0, 0.0, 0.0]
        self.count = 0
        self.bias = None
        self.errors = 0
        self.pub = self.create_publisher(Imu, '/amr/imu', 50)
        self.create_timer(1.0 / rate, self.on_timer)
        self.get_logger().info(
            f'MPU6050 on i2c-{bus} 0x{address:02x}: keep the robot still, calibrating')
        self.setup()

    def setup(self) -> None:
        self.last_setup = time.monotonic()
        try:
            who = self.chip.read(REG_WHO_AM_I, 1)[0]
            self.chip.write(REG_PWR_MGMT_1, bytes([0x01]))   # wake, gyro x clock
            self.chip.write(REG_SMPLRT_DIV, bytes([0x09]))   # 1 kHz / 10 = 100 Hz
            self.chip.write(REG_CONFIG, bytes([0x03]))       # low-pass 44 Hz
            self.chip.write(REG_GYRO_CONFIG, bytes([0x00]))  # +-250 deg/s
            self.chip.write(REG_ACCEL_CONFIG, bytes([0x00]))  # +-2 g
        except OSError as e:
            self.get_logger().error(f'I2C: MPU6050 not answering ({e}); retrying',
                                    throttle_duration_sec=5.0)
            return
        if who != 0x68:
            self.get_logger().warn(f'WHO_AM_I = 0x{who:02x} (expected 0x68, a clone?)')
        if self.errors:
            self.get_logger().warn(f'MPU6050 set up again after {self.errors} I2C errors')
        self.ready = True
        self.failed = 0

    def on_timer(self) -> None:
        if not self.ready:
            if time.monotonic() - self.last_setup > 1.0:
                self.setup()
            return
        try:
            raw = struct.unpack('>7h', self.chip.read(REG_DATA, 14))
        except OSError as e:
            self.errors += 1
            self.failed += 1
            self.get_logger().error(f'I2C: {e} ({self.errors} errors)',
                                    throttle_duration_sec=1.0)
            if self.failed >= 20:
                self.ready = False
            return
        self.failed = 0
        stamp = self.get_clock().now().to_msg()
        accel = [raw[i] * ACCEL_SCALE * s for i, s in zip((0, 1, 2), self.signs)]
        gyro = [raw[i] * GYRO_SCALE * s for i, s in zip((4, 5, 6), self.signs)]

        if self.bias is None:
            self.sum = [a + g for a, g in zip(self.sum, gyro)]
            self.count += 1
            if self.count >= self.calibration_samples:
                self.bias = [s / self.count for s in self.sum]
                self.get_logger().info(
                    'gyro bias [rad/s]: ' + ' '.join(f'{b:+.4f}' for b in self.bias))
            return

        msg = Imu()
        msg.header.stamp = stamp
        msg.header.frame_id = 'imu_link'
        msg.orientation_covariance[0] = -1.0
        msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = (
            (g - b) * self.gyro_scale for g, b in zip(gyro, self.bias))
        msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = accel
        for i in (0, 4, 8):
            msg.angular_velocity_covariance[i] = self.gyro_noise ** 2
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = MPU6050Driver()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.chip.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
