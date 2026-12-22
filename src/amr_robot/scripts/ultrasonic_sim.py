#!/usr/bin/env python3
"""Ultrasonic sensor model for the simulation.

    /amr/scan_raw  narrow Gazebo ray fan
    /amr/range     sensor_msgs/Range: nearest echo + noise; inf = no echo

Not used on hardware: the real HC-SR04 driver publishes /amr/range.
All parameters can be changed while running.

model:=ideal   the middle +-7.5 deg of the fan, small noise, 5 % dropouts.
model:=field   what the real sensor does on the granite field (2026-12-21
               logs): the whole +-20 deg cone (it also hears the box in the
               other lane), floor / tile-gap echoes at 0.65-1.0 m
               (floor_echo), stray echoes at 1.5-2.5 m (stray_echo: these
               made the median trigger early on the field) and dropouts.
"""

import math

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, Range

FOV = 0.26                       # rad, ideal model
FIELD_FOV = 0.70                 # rad, real cone (+-20 deg)
MIN_RANGE, MAX_RANGE = 0.03, 4.0  # m


class UltrasonicSim(Node):
    def __init__(self):
        super().__init__('ultrasonic_sim')
        self.declare_parameter('model', 'field')     # ideal | field
        self.declare_parameter('noise_std', 0.01)   # m
        self.declare_parameter('dropout', 0.05)     # chance of a missed echo
        self.declare_parameter('floor_echo', 0.35)  # field: chance of 0.65-1.0 m
        self.declare_parameter('stray_echo', 0.15)  # field: chance of 1.5-2.5 m
        seed = self.declare_parameter('seed', 0).value  # 0 = random
        self.rng = np.random.default_rng(seed or None)
        self.pub = self.create_publisher(Range, '/amr/range', 10)
        self.create_subscription(LaserScan, '/amr/scan_raw', self.on_scan, 10)

    def on_scan(self, scan: LaserScan) -> None:
        param = lambda name: self.get_parameter(name).value
        field = param('model') == 'field'
        half = (FIELD_FOV if field else FOV) / 2.0
        hits = [r for i, r in enumerate(scan.ranges) if math.isfinite(r)
                and abs(scan.angle_min + i * scan.angle_increment) <= half + 1e-6]
        distance = min(hits) if hits else math.inf
        u = self.rng.random()
        if u < param('dropout'):
            distance = math.inf
        elif field and u < param('dropout') + param('floor_echo'):
            distance = min(distance, float(self.rng.uniform(0.65, 1.0)))
        elif field and u < param('dropout') + param('floor_echo') + param('stray_echo'):
            distance = min(distance, float(self.rng.uniform(1.5, 2.5)))
        elif math.isfinite(distance):
            distance += float(self.rng.normal(0.0, abs(param('noise_std'))))
        msg = Range(header=scan.header, radiation_type=Range.ULTRASOUND,
                    field_of_view=2.0 * half, min_range=MIN_RANGE, max_range=MAX_RANGE)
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
