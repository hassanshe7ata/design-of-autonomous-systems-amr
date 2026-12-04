#!/usr/bin/env python3
"""Ultrasonic sensor model for the simulation.

    /amr/scan_raw  narrow Gazebo ray fan
    /amr/range     sensor_msgs/Range: nearest echo + noise; inf = no echo

Not used on hardware: the real HC-SR04 driver publishes /amr/range.
Noise and dropout are ROS parameters and can be changed while running.
"""

import math

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, Range

FOV = 0.26                       # rad
MIN_RANGE, MAX_RANGE = 0.03, 4.0  # m


class UltrasonicSim(Node):
    def __init__(self):
        super().__init__('ultrasonic_sim')
        self.declare_parameter('noise_std', 0.01)   # m
        self.declare_parameter('dropout', 0.05)     # chance of a missed echo
        seed = self.declare_parameter('seed', 0).value  # 0 = random
        self.rng = np.random.default_rng(seed or None)
        self.pub = self.create_publisher(Range, '/amr/range', 10)
        self.create_subscription(LaserScan, '/amr/scan_raw', self.on_scan, 10)

    def on_scan(self, scan: LaserScan) -> None:
        hits = [r for r in scan.ranges if math.isfinite(r)]
        distance = min(hits) if hits else math.inf
        if self.rng.random() < self.get_parameter('dropout').value:
            distance = math.inf
        elif math.isfinite(distance):
            distance += float(self.rng.normal(
                0.0, abs(self.get_parameter('noise_std').value)))
        msg = Range(header=scan.header, radiation_type=Range.ULTRASOUND,
                    field_of_view=FOV, min_range=MIN_RANGE, max_range=MAX_RANGE)
        msg.range = float(max(MIN_RANGE, distance))
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = UltrasonicSim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
