#!/usr/bin/env python3
"""Obstacle detection from the front ultrasonic sensor.

    /amr/range              sensor_msgs/Range
    /amr/obstacle_distance  std_msgs/Float32, filtered distance ahead [m],
                            NOTHING (9.99) = nothing seen (not inf: JSON
                            tools such as the web UI show inf as null)

Filter: readings under min_distance (1 m) count as "nothing" (on the field
the HC-SR04 sees the granite floor / tape at 0.65-1.0 m all the time), then
the median of the last 10 (0.4 s at 25 Hz: a box must give 6 of 10).
Window 20 was tested in Gazebo with field-like echoes: it triggered
0.15-0.3 m later and once hit the second box; 10 cleared both by 16-20 cm.  A box is seen from about 1.5 m, so it is
reported before it is 1 m away.
"""

import collections
import math
import statistics

import rclpy
from rcl_interfaces.msg import SetParametersResult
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
        # live: ros2 param set /obstacle_detector window 6
        #       ros2 param set /obstacle_detector min_distance 0.8
        self.add_on_set_parameters_callback(self.on_params)

    def on_params(self, params):
        for p in params:
            if p.name == 'window':
                if p.value < 1:
                    return SetParametersResult(successful=False, reason='window >= 1')
                self.readings = collections.deque(self.readings, maxlen=p.value)
            elif p.name == 'min_distance':
                self.min_distance = p.value
            else:
                continue
            self.get_logger().info(f'{p.name} set to {p.value}')
        return SetParametersResult(successful=True)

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
