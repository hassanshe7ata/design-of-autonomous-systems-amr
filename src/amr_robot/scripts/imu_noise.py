#!/usr/bin/env python3
"""Cheap-IMU model for the simulation.

    /amr/imu_raw  ideal IMU from Gazebo
    /amr/imu      heading = true heading + drift + white noise,
                  gyro z  = true rate + bias + white noise,
                  accel   = true + white noise

The heading drifts because the gyro bias is integrated, like on an IMU
without a magnetometer.  Every level is a ROS parameter and can be changed
while running, e.g.
    ros2 param set /imu_noise theta_noise_std 0.1

Not used on hardware: the real IMU driver publishes /amr/imu directly.
"""

import math

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu

# defaults: assumed values for an MPU6050-class IMU, measure the real one
PARAMETERS = {
    'theta_noise_std': 0.02,    # rad
    'gyro_noise_std': 0.01,     # rad/s
    'gyro_bias': 0.01,          # rad/s (heading drifts at this rate)
    'accel_noise_std': 0.1,     # m/s^2
}


class ImuNoise(Node):
    def __init__(self):
        super().__init__('imu_noise')
        for name, value in PARAMETERS.items():
            self.declare_parameter(name, value)
        seed = self.declare_parameter('seed', 0).value  # 0 = random
        self.rng = np.random.default_rng(seed or None)
        self.drift = 0.0
        self.last_t = None
        self.pub = self.create_publisher(Imu, '/amr/imu', 10)
        self.create_subscription(Imu, '/amr/imu_raw', self.on_imu, 10)

    def level(self, name):
        return float(self.get_parameter(name).value)

    def noise(self, name):
        return float(self.rng.normal(0.0, abs(self.level(name))))

    def on_imu(self, msg: Imu) -> None:
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.last_t is not None:
            self.drift += self.level('gyro_bias') * max(0.0, t - self.last_t)
        self.last_t = t

        q = msg.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        yaw += self.drift + self.noise('theta_noise_std')
        q.x, q.y = 0.0, 0.0               # planar robot: heading only
        q.z, q.w = math.sin(yaw / 2.0), math.cos(yaw / 2.0)

        msg.angular_velocity.z += (self.level('gyro_bias')
                                   + self.noise('gyro_noise_std'))
        msg.linear_acceleration.x += self.noise('accel_noise_std')
        msg.linear_acceleration.y += self.noise('accel_noise_std')
        msg.orientation_covariance[8] = self.level('theta_noise_std') ** 2
        msg.angular_velocity_covariance[8] = self.level('gyro_noise_std') ** 2
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = ImuNoise()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
