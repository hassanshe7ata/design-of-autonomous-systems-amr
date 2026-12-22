#!/usr/bin/env python3
"""Obstacle detection from the front ultrasonic sensor.

    /amr/range              sensor_msgs/Range
    /amr/obstacle_distance  std_msgs/Float32, filtered distance ahead [m],
                            NOTHING (9.99) = nothing seen (not inf: JSON
                            tools such as the web UI show inf as null)

Filter: readings under min_distance (1 m) count as "nothing" (on the field
the HC-SR04 sees the granite floor / tape at 0.65-1.0 m all the time), then
the median of the last 10.  A box is seen from about 1.5 m, so it is
reported before it is 1 m away.
"""

import collections
import math
import statistics

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Range
from std_msgs.msg import Float32


NOTHING = 9.99          # m, published when nothing is seen


class ObstacleDetector(Node):
    def __init__(self):
        super().__init__('obstacle_detector')
        window = self.declare_parameter('window', 10).value
        self.min_distance = self.declare_parameter('min_distance', 1.0).value
        self.readings = collections.deque(maxlen=window)
        self.pub = self.create_publisher(Float32, '/amr/obstacle_distance', 10)
        self.create_subscription(Range, '/amr/range', self.on_range, 10)

    def on_range(self, msg: Range) -> None:
        valid = (math.isfinite(msg.range) and msg.range < msg.max_range
                 and msg.range >= max(msg.min_range, self.min_distance))
        self.readings.append(msg.range if valid else math.inf)
        if len(self.readings) < self.readings.maxlen:
            return
        self.pub.publish(Float32(data=float(min(statistics.median(self.readings), NOTHING))))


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
