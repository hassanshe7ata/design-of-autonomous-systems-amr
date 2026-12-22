#!/usr/bin/env python3
"""Mission 2 state machine: two lane changes, then the finish.

    /amr/obstacle_distance  std_msgs/Float32, filtered (obstacle_detector.py:
                            readings under 1 m dropped, median of 10)
    /amr/state              geometry_msgs/Vector3Stamped, y = heading to the
                            lane [rad] (state_estimator: IMU + camera)
    /amr/go                 std_msgs/Bool, operator go / hold (robot.sh)
    /amr/diff_drive_base_controller/odom   wheel odometry (travel)
    /amr/lane_shift         std_msgs/Float32 out: 0 = right lane, LANE_SPACING = left
    /amr/stop               std_msgs/Bool out: true in IDLE
    /amr/lane_state         std_msgs/String out: the state

    START --obstacle--> SWITCH_LEFT --obstacle--> SWITCH_RIGHT --> finish
      any state --hold / emergency stop--> IDLE (latched until relaunch)

START         right lane, waiting for obstacle 1.
SWITCH_LEFT   slide to the left lane over change_length of travel, then follow it.
SWITCH_RIGHT  slide back to the right lane and follow it to the finish.
IDLE          stand still.

Latch: a lane change is finished only when change_length is driven AND the
heading is back along the lane (|heading| < 5 deg, from the IMU); then
REARM more metres before the next obstacle can count, so the box just
passed cannot trigger again.  Nothing counts before the robot moves.
"""

import math

from geometry_msgs.msg import Vector3Stamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, Float32, String

LANE_SPACING = 0.42     # m between lane centers
STRAIGHT = math.radians(5.0)   # heading counted as "back along the lane"
REARM = 0.5             # m after a finished change before the next obstacle
ARM = 0.05              # m of travel before anything counts

START, SWITCH_LEFT, SWITCH_RIGHT, IDLE = 'START', 'SWITCH_LEFT', 'SWITCH_RIGHT', 'IDLE'
NEXT = {START: SWITCH_LEFT, SWITCH_LEFT: SWITCH_RIGHT}
GOAL = {SWITCH_LEFT: LANE_SPACING, SWITCH_RIGHT: 0.0}


class LaneManager(Node):
    def __init__(self):
        super().__init__('lane_manager')
        self.trigger = self.declare_parameter('trigger_distance', 2.0).value  # m
        self.length = self.declare_parameter('change_length', 1.2).value      # m

        self.state = START
        self.shift = 0.0
        self.from_shift = 0.0
        self.changing = False
        self.driven = 0.0               # travel inside the current change
        self.travel = 0.0               # path length since start
        self.armed_at = ARM             # travel from which an obstacle counts
        self.heading = None             # rad, None = no /amr/state
        self.position = None
        self.go = None

        self.shift_pub = self.create_publisher(Float32, '/amr/lane_shift', 10)
        self.stop_pub = self.create_publisher(Bool, '/amr/stop', 10)
        self.state_pub = self.create_publisher(String, '/amr/lane_state', 10)
        self.create_subscription(Float32, '/amr/obstacle_distance', self.on_obstacle, 10)
        self.create_subscription(Vector3Stamped, '/amr/state', self.on_state, 10)
        self.create_subscription(
            Odometry, '/amr/diff_drive_base_controller/odom', self.on_odom, 10)
        self.create_subscription(Bool, '/amr/go', self.on_go, QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(0.02, self.publish)
        self.get_logger().info(f'Lane manager: {START} (trigger {self.trigger} m, '
                               f'change over {self.length} m)')

    def enter(self, state, why):
        self.get_logger().info(f'{self.state} -> {state} at {self.travel:.2f} m: {why}')
        self.state = state
        self.changing = state in GOAL
        self.driven = 0.0
        self.from_shift = self.shift

    def on_go(self, msg: Bool) -> None:
        # a hold after go = operator / emergency stop
        if self.go and not msg.data and self.state != IDLE:
            self.enter(IDLE, 'hold / emergency stop')
        self.go = msg.data

    def on_state(self, msg: Vector3Stamped) -> None:
        self.heading = msg.vector.y

    def on_odom(self, msg: Odometry) -> None:
        here = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        step = 0.0 if self.position is None else math.dist(here, self.position)
        self.position = here
        self.travel += step
        if not self.changing:
            return
        self.driven += step
        u = min(1.0, self.driven / self.length)
        goal = GOAL[self.state]
        self.shift = self.from_shift + (goal - self.from_shift) * u * u * (3.0 - 2.0 * u)
        straight = self.heading is None or abs(self.heading) < STRAIGHT
        # latch: done when driven AND straight again (give up waiting at 3x;
        # the robot is straight about 2x change_length after the start)
        if u >= 1.0 and (straight or self.driven > 3.0 * self.length):
            self.changing = False
            self.armed_at = self.travel + REARM
            self.get_logger().info(f'{self.state} done at {self.travel:.2f} m')

    def on_obstacle(self, msg: Float32) -> None:
        if (self.state in NEXT and not self.changing
                and self.travel >= self.armed_at and msg.data < self.trigger):
            self.enter(NEXT[self.state], f'obstacle at {msg.data:.2f} m')

    def publish(self) -> None:
        self.shift_pub.publish(Float32(data=float(self.shift)))
        self.stop_pub.publish(Bool(data=self.state == IDLE))
        self.state_pub.publish(String(data=self.state))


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
