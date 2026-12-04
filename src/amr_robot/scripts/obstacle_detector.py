#!/usr/bin/env python3
"""Obstacle detection from the front ultrasonic sensor.

    /amr/range              sensor_msgs/Range
    /amr/obstacle_distance  std_msgs/Float32, filtered distance ahead [m],
                            inf = nothing seen

A median over the last readings removes single missed echoes and spikes.
"""

import collections
import math
import statistics

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Range
from std_msgs.msg import Float32


class ObstacleDetector(Node):
    def __init__(self):
        super().__init__('obstacle_detector')
        window = self.declare_parameter('window', 5).value
        self.readings = collections.deque(maxlen=window)
        self.pub = self.create_publisher(Float32, '/amr/obstacle_distance', 10)
        self.create_subscription(Range, '/amr/range', self.on_range, 10)

    def on_range(self, msg: Range) -> None:
        valid = math.isfinite(msg.range) and msg.min_range <= msg.range < msg.max_range
        self.readings.append(msg.range if valid else math.inf)
        if len(self.readings) < self.readings.maxlen:
            return
        self.pub.publish(Float32(data=float(statistics.median(self.readings))))


def main():
    rclpy.init()
    node = ObstacleDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
