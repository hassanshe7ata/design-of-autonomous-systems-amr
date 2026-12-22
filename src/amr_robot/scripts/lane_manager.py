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
    /amr/lane_changing      std_msgs/Bool out: true while a lane change is
                            driven (until the latch below releases); the
                            state estimator steers blind (IMU + encoders) then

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

Parameters (both can be changed while running, see below):

  trigger_distance [m]  WHEN to change lane.  The filtered ultrasonic distance
                        to the box ahead, measured from the sensor; the change
                        starts as soon as it reads less than this.  Bigger =
                        the change starts earlier, farther from the box.
                        Default 2.3 m (the real box reads steadily from ~2.3 m).
  change_length [m]     HOW SHARP the change is, at most.  The lane target
                        slides from one lane to the other (0.42 m sideways)
                        over this much travel, or less when the trigger came
                        late: each change ends BEFORE_BOX (0.4 m) before the
                        box.  Gentler is faster (turning takes wheel speed:
                        Gazebo 10 m in 14.4 s with 1.2, 14.0-14.2 s with 1.6,
                        13.1 s with no boxes).  Default 1.6 m.
                        The camera is ignored during the change (state
                        estimator lane_change:=blind), so steep angles where
                        the real camera loses the tapes do not matter.
  obstacle1_at, obstacle2_at [m]   where the boxes are along the track,
                        counted from where the robot starts (defaults 4.0 and
                        8.0).  A reading only counts if travel + distance puts
                        the object within position_tolerance (1.3 m: the boxes are
                        placed +-1 m, plus 0.3 m odometry / sensor error) of the
                        box expected next; anything else (floor / wall echoes,
                        the box already passed) is ignored and logged.

Debugging live (e.g. in ./robot.sh drive, pushing the robot by keyboard):
  ros2 topic echo /amr/lane_state              # START / SWITCH_LEFT / ...
  ros2 topic echo /amr/obstacle_distance       # what the state machine sees
  ros2 param set /lane_manager trigger_distance 1.8
  ros2 param set /lane_manager change_length 1.4
  ros2 param set /lane_manager obstacle1_at 3.5
  ros2 service call /lane_manager/reset std_srvs/srv/Trigger   # back to START,
                                               # travel = 0 here (the start line)
The state changes are also in the launch output ("START -> SWITCH_LEFT ...").
"""

import math

from geometry_msgs.msg import Vector3Stamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import SetParametersResult
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_srvs.srv import Trigger
from std_msgs.msg import Bool, Float32, String

LANE_SPACING = 0.42     # m between lane centers
STRAIGHT = math.radians(5.0)   # heading counted as "back along the lane"
REARM = 0.5             # m after a finished change before the next obstacle
ARM = 0.05              # m of travel before anything counts
BEFORE_BOX = 0.4        # m: a change ends at least this far before the box
MEDIAN_DELAY = 0.38     # s, lag of obstacle_detector (median of 10 at 25 Hz):
                        # nominal 0.18 s, but floor / stray echoes delay the
                        # median more; 0.38 put Gazebo boxes within 0.04 m:
                        # the box is this much travel closer than it reads

START, SWITCH_LEFT, SWITCH_RIGHT, IDLE = 'START', 'SWITCH_LEFT', 'SWITCH_RIGHT', 'IDLE'
NEXT = {START: SWITCH_LEFT, SWITCH_LEFT: SWITCH_RIGHT}
GOAL = {SWITCH_LEFT: LANE_SPACING, SWITCH_RIGHT: 0.0}


class LaneManager(Node):
    def __init__(self):
        super().__init__('lane_manager')
        self.trigger = self.declare_parameter('trigger_distance', 2.3).value  # m
        self.length = self.declare_parameter('change_length', 1.6).value      # m
        # where the boxes are along the track (from the start), +- tolerance
        self.expected = {
            START: self.declare_parameter('obstacle1_at', 4.0).value,         # m
            SWITCH_LEFT: self.declare_parameter('obstacle2_at', 8.0).value}   # m
        self.tolerance = self.declare_parameter('position_tolerance', 1.3).value  # m: boxes +-1 m, +0.3 for odometry/sensor error
        self.last_ignored = -math.inf

        self.travel = 0.0               # path length since start
        self.heading = None             # rad, None = no /amr/state
        self.position = None
        self.speed = 0.0                # m/s, from odometry
        self.go = None
        self.reset()
        self.add_on_set_parameters_callback(self.on_params)
        self.create_service(Trigger, '~/reset', self.on_reset)

        self.shift_pub = self.create_publisher(Float32, '/amr/lane_shift', 10)
        self.stop_pub = self.create_publisher(Bool, '/amr/stop', 10)
        self.state_pub = self.create_publisher(String, '/amr/lane_state', 10)
        self.changing_pub = self.create_publisher(Bool, '/amr/lane_changing', 10)
        self.create_subscription(Float32, '/amr/obstacle_distance', self.on_obstacle, 10)
        self.create_subscription(Vector3Stamped, '/amr/state', self.on_state, 10)
        self.create_subscription(
            Odometry, '/amr/diff_drive_base_controller/odom', self.on_odom, 10)
        self.create_subscription(Bool, '/amr/go', self.on_go, QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(0.02, self.publish)
        self.get_logger().info(f'Lane manager: {START} (trigger {self.trigger} m, '
                               f'change over {self.length} m)')

    def reset(self):
        """Back to START in the right lane; obstacles count after ARM more travel."""
        self.state = START
        self.shift = 0.0
        self.from_shift = 0.0
        self.changing = False
        self.driven = 0.0               # travel inside the current change
        self.length_now = self.length   # length of the current change
        self.armed_at = self.travel + ARM   # travel from which an obstacle counts

    def on_params(self, params):
        for p in params:
            if p.name in ('trigger_distance', 'change_length', 'obstacle1_at',
                          'obstacle2_at', 'position_tolerance'):
                if not isinstance(p.value, (int, float)) or p.value <= 0:
                    return SetParametersResult(successful=False,
                                               reason=f'{p.name} must be > 0 (metres)')
        for p in params:
            if p.name == 'trigger_distance':
                self.trigger = float(p.value)
            elif p.name == 'change_length':
                self.length = float(p.value)
            elif p.name == 'obstacle1_at':
                self.expected[START] = float(p.value)
            elif p.name == 'obstacle2_at':
                self.expected[SWITCH_LEFT] = float(p.value)
            elif p.name == 'position_tolerance':
                self.tolerance = float(p.value)
            else:
                continue
            self.get_logger().info(f'{p.name} set to {p.value} m')
        return SetParametersResult(successful=True)

    def on_reset(self, request, response):
        self.get_logger().info(f'{self.state} -> {START} at {self.travel:.2f} m: '
                               'reset (travel counts from here: put the robot '
                               'at the start line)')
        self.travel = 0.0
        self.reset()
        response.success, response.message = True, 'state START, right lane'
        return response

    def enter(self, state, why, length=None):
        self.get_logger().info(f'{self.state} -> {state} at {self.travel:.2f} m: {why}')
        self.state = state
        self.length_now = length or self.length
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
        self.speed = abs(msg.twist.twist.linear.x)
        if not self.changing:
            return
        self.driven += step
        u = min(1.0, self.driven / self.length_now)
        goal = GOAL[self.state]
        self.shift = self.from_shift + (goal - self.from_shift) * u * u * (3.0 - 2.0 * u)
        straight = self.heading is None or abs(self.heading) < STRAIGHT
        # latch: done when driven AND straight again (give up waiting at 3x;
        # the robot is straight about 2x change_length after the start)
        if u >= 1.0 and (straight or self.driven > 3.0 * self.length_now):
            self.changing = False
            self.armed_at = self.travel + REARM
            self.get_logger().info(f'{self.state} done at {self.travel:.2f} m')

    def on_obstacle(self, msg: Float32) -> None:
        if (self.state not in NEXT or self.changing
                or self.travel < self.armed_at or not msg.data < self.trigger):
            return
        # where along the track is it?  Only boxes near the expected place count
        place = self.travel + msg.data - self.speed * MEDIAN_DELAY
        expected = self.expected[self.state]
        if abs(place - expected) > self.tolerance:
            if self.travel - self.last_ignored > 0.3:      # log every 0.3 m at most
                self.last_ignored = self.travel
                self.get_logger().info(
                    f'{self.state}: ignored {msg.data:.2f} m at {self.travel:.2f} m '
                    f'(object at {place:.2f} m, expected {expected:.1f} '
                    f'+- {self.tolerance:.1f} m)')
            return
        # as gentle as the room allows (gentle = fast: turning takes wheel
        # speed), but done BEFORE_BOX before the box even after a late trigger
        length = max(0.5, min(self.length, place - self.travel - BEFORE_BOX))
        self.enter(NEXT[self.state], f'obstacle at {msg.data:.2f} m '
                                     f'(track position {place:.2f} m), '
                                     f'change over {length:.2f} m', length)

    def publish(self) -> None:
        self.shift_pub.publish(Float32(data=float(self.shift)))
        self.stop_pub.publish(Bool(data=self.state == IDLE))
        self.state_pub.publish(String(data=self.state))
        self.changing_pub.publish(Bool(data=self.changing))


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
