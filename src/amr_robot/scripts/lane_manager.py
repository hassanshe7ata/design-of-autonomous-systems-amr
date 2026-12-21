#!/usr/bin/env python3
"""Mission 2 decision making: a fixed sequence of lane changes.

    /amr/obstacle_distance  std_msgs/Float32 (obstacle_detector.py)
    /amr/diff_drive_base_controller/odom   wheel-encoder odometry
    /amr/lane_shift         std_msgs/Float32: target offset from the right
                            lane center [m], 0 = right, 0.45 = left
    /amr/stop               std_msgs/Bool: true in IDLE (robot stands)
    /amr/lane_state         std_msgs/String: the state below

Mission 2 is always: box 1 in the right lane, box 2 in the left lane, finish
in the right lane.  So the states only go forward:

    START ------obstacle 1------> SWITCH_LEFT ------obstacle 2------> SWITCH_RIGHT
      |                               |                                   |
      +-------------------------------+---- emergency ----> IDLE <--------+

    START         right lane, waiting for obstacle 1
    SWITCH_LEFT   change to the left lane over change_length of travel, then
                  follow it, waiting for obstacle 2
    SWITCH_RIGHT  change back to the right lane, then follow it to the finish;
                  no more lane changes (pure pursuit stops at the finish)
    IDLE          stand still, latched until restart.  Emergency (off by
                  default, stop_distance 0): something
                  closer than stop_distance in front while not changing lane
                  (an obstacle that was not avoided).

Readings under min_distance (1 m) are dropped: the real sensor is noisy
there.  So an obstacle is seen between min_distance and trigger_distance.
An obstacle counts (START -> SWITCH_LEFT, SWITCH_LEFT -> SWITCH_RIGHT) when:
  - the robot has started moving (arm_travel): nothing in front before go
    counts, e.g. the operator or a box at the start;
  - the previous change is finished, plus min_travel to straighten up;
  - `confirm` readings in a row are closer than trigger_distance and all
    put the obstacle at the same place along the track (travel + distance,
    within same_place): a fixed box does, stray echoes do not;
  - that place is at least min_gap past obstacle 1: the real HC-SR04 also
    hears the box just passed in the other lane (about 20 deg off its axis).
"""

import math

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, String

LANE_SPACING = 0.42   # m between lane centers (lane_detector scales it)
START, SWITCH_LEFT, SWITCH_RIGHT, IDLE = 'START', 'SWITCH_LEFT', 'SWITCH_RIGHT', 'IDLE'
NEXT = {START: SWITCH_LEFT, SWITCH_LEFT: SWITCH_RIGHT}   # on an obstacle
GOAL = {START: 0.0, SWITCH_LEFT: LANE_SPACING, SWITCH_RIGHT: 0.0}


class LaneManager(Node):
    def __init__(self):
        super().__init__('lane_manager')
        p = self.declare_parameter
        self.trigger = p('trigger_distance', 1.3).value  # m, from the sensor
        self.length = p('change_length', 0.7).value      # m of travel
        self.min_travel = p('min_travel', 0.3).value     # m after a change
        self.confirm = p('confirm', 2).value             # readings in a row
        self.min_distance = p('min_distance', 1.0).value  # m, nearer = noise
        # emergency IDLE below this; 0 = off (readings under min_distance
        # are ignored, so it only works if set above min_distance)
        self.stop_distance = p('stop_distance', 0.0).value
        self.stop_confirm = p('stop_confirm', 3).value   # readings in a row
        self.arm_travel = p('arm_travel', 0.05).value    # m before reacting
        self.min_gap = p('min_gap', 1.0).value           # m between obstacles
        self.same_place = p('same_place', 0.25).value    # m, confirm spread

        self.state = START
        self.shift = 0.0
        self.from_shift = 0.0
        self.progress = None            # travel inside a change, None = done
        self.since_change = math.inf
        self.travel = 0.0               # path length since start [m]
        self.places = []                # obstacle places of the pending trigger
        self.obstacle1 = -math.inf      # place of obstacle 1 along the track
        self.close_count = 0
        self.last_ignored = -math.inf
        self.position = None

        self.shift_pub = self.create_publisher(Float32, '/amr/lane_shift', 10)
        self.stop_pub = self.create_publisher(Bool, '/amr/stop', 10)
        self.state_pub = self.create_publisher(String, '/amr/lane_state', 10)
        self.create_subscription(
            Float32, '/amr/obstacle_distance', self.on_obstacle, 10)
        self.create_subscription(
            Odometry, '/amr/diff_drive_base_controller/odom', self.on_odom, 10)
        self.create_timer(0.02, self.publish)
        self.get_logger().info(
            f'Lane manager: {START} in the right lane (trigger {self.trigger} m, '
            f'ignore under {self.min_distance} m, change over {self.length} m, '
            f'emergency stop {self.stop_distance or "off"})')

    # --- state machine --------------------------------------------------------
    def enter(self, state, why):
        self.get_logger().info(
            f'{self.state} -> {state} at {self.travel:.2f} m of travel: {why}')
        self.state = state
        self.places = []
        if state == IDLE:
            self.progress = None
            return
        self.from_shift = self.shift
        self.progress = 0.0

    def on_odom(self, msg: Odometry) -> None:
        here = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        step = 0.0 if self.position is None else math.dist(here, self.position)
        self.position = here
        self.travel += step
        if self.progress is None:
            self.since_change += step
            return
        self.progress += step
        u = min(1.0, self.progress / self.length)
        goal = GOAL[self.state]
        self.shift = self.from_shift + (goal - self.from_shift) * u * u * (3.0 - 2.0 * u)
        if u >= 1.0:
            self.progress = None
            self.since_change = 0.0

    def ignore(self, distance, why):
        """Log an ignored obstacle (at most every 0.5 m of travel)."""
        if self.travel - self.last_ignored > 0.5:
            self.last_ignored = self.travel
            self.get_logger().info(
                f'{self.state}: ignored something at {distance:.2f} m at '
                f'{self.travel:.2f} m of travel ({why})')

    def on_obstacle(self, msg: Float32) -> None:
        distance = msg.data
        if self.state == IDLE:
            return
        if distance < self.min_distance:
            # the real HC-SR04 is noisy up close: skip the reading entirely
            # (it neither confirms nor breaks a pending trigger)
            return
        armed = self.travel >= self.arm_travel
        changing = self.progress is not None

        # emergency: something too close in front, not being avoided
        self.close_count = (self.close_count + 1
                            if armed and not changing and distance < self.stop_distance
                            else 0)
        if self.close_count >= self.stop_confirm:
            self.enter(IDLE, f'emergency: obstacle at {distance:.2f} m')
            return

        if (self.state not in NEXT or not armed or changing
                or not distance < self.trigger):
            self.places = []
            return
        self.places.append(self.travel + distance)
        if len(self.places) < self.confirm:
            return
        recent = self.places[-self.confirm:]
        place = recent[-1]
        if max(recent) - min(recent) > self.same_place:
            self.ignore(distance, f'not a fixed object: moved '
                                  f'{max(recent) - min(recent):.2f} m')
            self.places = self.places[-1:]
            return
        if place - self.obstacle1 < self.min_gap:
            self.ignore(distance, f'obstacle 1 at {self.obstacle1:.2f} m again')
            return
        if self.since_change < self.min_travel:
            return
        if self.state == START:
            self.obstacle1 = place
        self.enter(NEXT[self.state],
                   f'obstacle at {distance:.2f} m (track position {place:.2f} m)')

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
