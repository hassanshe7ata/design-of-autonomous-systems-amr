#!/usr/bin/env python3
"""Mission 2 decision making: follow a lane, change lane at an obstacle.

    /amr/obstacle_distance  std_msgs/Float32 (obstacle_detector.py)
    /amr/diff_drive_base_controller/odom   wheel-encoder odometry
    /amr/lane_shift         std_msgs/Float32: target offset from the right
                            lane center [m], 0 = right, 0.45 = left
    /amr/stop               std_msgs/Bool: obstacle too close to drive on

State machine:
    FOLLOW  --obstacle closer than trigger_distance-->  CHANGE
    CHANGE  --lane_shift moved over change_length of travel-->  FOLLOW
A new change is only accepted after min_travel more metres, so the same
obstacle cannot trigger twice.  No obstacle positions are built in.
"""

import math

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32

LANE_SPACING = 0.45     # m between lane centers


class LaneManager(Node):
    def __init__(self):
        super().__init__('lane_manager')
        p = self.declare_parameter
        self.trigger = p('trigger_distance', 1.3).value  # m, from the sensor
        self.length = p('change_length', 0.7).value      # m of travel
        self.min_travel = p('min_travel', 0.8).value     # m after a change
        self.confirm = p('confirm', 2).value             # readings in a row
        self.stop_distance = p('stop_distance', 0.2).value

        self.lane = 0                   # 0 = right, 1 = left
        self.shift = 0.0
        self.progress = None            # travel inside a change, None = follow
        self.since_change = math.inf
        self.close_count = 0
        self.stopped = False
        self.position = None

        self.shift_pub = self.create_publisher(Float32, '/amr/lane_shift', 10)
        self.stop_pub = self.create_publisher(Bool, '/amr/stop', 10)
        self.create_subscription(
            Float32, '/amr/obstacle_distance', self.on_obstacle, 10)
        self.create_subscription(
            Odometry, '/amr/diff_drive_base_controller/odom', self.on_odom, 10)
        self.create_timer(0.02, self.publish)
        self.get_logger().info(
            f'Lane manager started in the right lane (trigger {self.trigger} m, '
            f'change over {self.length} m)')

    def on_odom(self, msg: Odometry) -> None:
        here = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        step = 0.0 if self.position is None else math.dist(here, self.position)
        self.position = here
        if self.progress is None:
            self.since_change += step
            return
        self.progress += step
        u = min(1.0, self.progress / self.length)
        start = LANE_SPACING * (1 - self.lane)
        goal = LANE_SPACING * self.lane
        self.shift = start + (goal - start) * u * u * (3.0 - 2.0 * u)
        if u >= 1.0:
            self.progress = None
            self.since_change = 0.0

    def on_obstacle(self, msg: Float32) -> None:
        distance = msg.data
        ready = self.progress is None and self.since_change >= self.min_travel
        self.close_count = self.close_count + 1 if distance < self.trigger else 0
        if ready and self.close_count >= self.confirm:
            self.lane = 1 - self.lane
            self.progress = 0.0
            self.close_count = 0
            self.get_logger().info(
                f'Obstacle at {distance:.2f} m: changing to the '
                f'{"left" if self.lane else "right"} lane')
        # too close while following and not allowed to change: hold still
        self.stopped = self.progress is None and distance < self.stop_distance

    def publish(self) -> None:
        self.shift_pub.publish(Float32(data=float(self.shift)))
        self.stop_pub.publish(Bool(data=self.stopped))


def main():
    rclpy.init()
    node = LaneManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
