#!/usr/bin/env python3
"""Pure-pursuit lane controller: vision bearing -> wheel commands.

Separate node from pid_controller.py.  mission1.launch.py selects which
one runs via controller:=pid | pure_pursuit (both gated by enable_pid).

Subscribes:
    /amr/lane_error   std_msgs/Float32   vision cross-track proxy (-1..1)
                      (topic name = parameter 'error_topic')
    /amr/stop         std_msgs/Bool      true = hold still (Mission 2)
    /amr/lane_pose    geometry_msgs/Vector3Stamped  lane direction, to count
                                         only the travel ALONG the lane
    /amr/go           std_msgs/Bool      with wait_for_go: drive only while
                                         true (robot.sh mission console)
                                           e > 0 -> lane RIGHT of image centre

Publishes:
    /amr/diff_drive_base_controller/cmd_vel  geometry_msgs/TwistStamped
    /amr/progress     std_msgs/Float32   travel along the lane since go [m]

Why not the single-loop PID here:
    Image error already contains heading AND lateral offset.  A D-term on
    that mixed signal under start_yaw can dominate and drive the wrong
    way (observed: pegged left while the yellow line was on the right).
    Pure pursuit steers toward the bearing of the lane centre with no
    derivative kick — no second loop, no odom double-count of heading.

Pure pursuit (straight lane):
    # Bearing of the lane centre from the pinhole model.
    # e > 0 => lane on the right => bearing < 0 (right of nose).
    bearing = -atan(e * cx / f_px)
    # Angle to a virtual point at lookahead distance Ld on that bearing.
    alpha   = bearing          # negative => aim right
    omega   = 2 * v * sin(alpha) / Ld
                               # curvature * speed; alpha<0 => right turn

For small e this is still ~proportional to e (gain = 2 v cx / (f Ld)),
but without Kd*de/dt so yaw transients cannot reverse the command.

Signs (ROS: +angular.z = CCW = left):
    e > 0 (lane right of image) -> alpha < 0 -> omega < 0 -> turn right.
"""

import collections
import math
import os
import time

from geometry_msgs.msg import TwistStamped, Vector3Stamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Range
from std_msgs.msg import Bool, Float32, String

# --- geometry (must match amr_robot.urdf camera) ---------------------
IMAGE_WIDTH = 640.0
CX = IMAGE_WIDTH / 2.0

# --- pure-pursuit params --------------------------------------------
LOOKAHEAD_LD = 0.45     # m: virtual path point ahead of the robot
FORWARD_SPEED = 0.8     # m/s cruise when aligned
SLOWDOWN = 0.65         # fraction of speed removed at full vision error
STEER_LIMIT = 2.0       # rad/s clamp on angular.z
WARMUP_TIME = 1.0       # s: hold zero cmd after spawn drop

# --- drive limits (mecanum wheels driven as a differential robot) ----
WHEEL_RADIUS = 0.0394   # m, rolling radius measured on the floor
EFFECTIVE_TRACK = 0.5025  # m, wheelbase + track
MAX_WHEEL_SPEED = 16.5  # rad/s, 210 rpm motor under load (~75 % of 22.0)

# --- signal conditioning --------------------------------------------
ALPHA_E = 0.80          # EMA on vision error (no D term at all)
CONTROL_RATE = 20.0     # Hz
STALE_TIMEOUT = 0.5     # s without lane error -> stop
CAMERA_FRESH = 0.2      # s, run log: camera detection counted as current
LANE_STATES = {'START': 0, 'SWITCH_LEFT': 1, 'SWITCH_RIGHT': 2, 'IDLE': 3}

# --- end of the course (odometry travel along the lane, from go) -----
FINISH_DISTANCE = 10.3   # m: full speed up to here, then brake (stops ~0.35 m later).
                         # 10 m lane + 30 cm, so the line is crossed at full speed
                         # even if the odometry is 10 cm wrong
BLIND_FROM = 8.0         # m: past this, a lost lane means "tapes ended"


class PurePursuitController(Node):
    def __init__(self):
        super().__init__('pure_pursuit_controller')

        # Tuning (config/tuning_*.yaml); defaults = robust profile
        self.lookahead = self.declare_parameter('lookahead', LOOKAHEAD_LD).value
        hfov = self.declare_parameter('camera_hfov', 0.934).value  # camera.yaml
        self.focal_px = CX / math.tan(hfov / 2.0)                 # ~635
        self.speed = self.declare_parameter('forward_speed', FORWARD_SPEED).value
        self.slowdown = self.declare_parameter('slowdown', SLOWDOWN).value
        # Mission 2: no slowdown while a lane change is driven (/amr/lane_changing):
        # the turn already takes wheel speed; Gazebo 0.15 s faster, same clearance
        self.change_slowdown = self.declare_parameter('change_slowdown', 0.0).value
        self.changing = False
        self.create_subscription(Bool, '/amr/lane_changing', lambda m:
                                 setattr(self, 'changing', m.data), 10)
        self.steer_limit = self.declare_parameter('steer_limit', STEER_LIMIT).value

        # sideways slide per metre, + = left (robot_hw.yaml): aim from the
        # direction the robot really moves in, not from where its nose points
        self.slip_angle = math.atan(self.declare_parameter('side_slip', 0.0).value)
        self.steer_lead = self.declare_parameter('steer_lead', 0.1).value  # m/s, < 0: cruise speed
        self.max_wheel = self.declare_parameter(
            'max_wheel_speed', MAX_WHEEL_SPEED).value
        # A higher forward_speed than the wheels can do does not drive faster,
        # but the steering would be computed for it: steer_limit then allows
        # only half the curvature.  Use the speed the robot can have.
        asked, self.speed = self.speed, min(self.speed, self.max_wheel * WHEEL_RADIUS)
        if asked > self.speed:
            self.get_logger().warn(f'forward_speed {asked} is above the motor '
                                   f'limit: using {self.speed:.2f} m/s')
        error_topic = self.declare_parameter(
            'error_topic', '/amr/lane_error').value

        self.finish = self.declare_parameter(
            'finish_distance', FINISH_DISTANCE).value
        self.blind_from = self.declare_parameter('blind_from', BLIND_FROM).value
        # Travel along the lane: every odometry step times cos(lane angle).
        # Independent of the start heading (odometry x would be short by
        # cos(start angle) after a crooked start) and of weaving.
        self.travel = 0.0
        self.last_xy = None
        self.lane_angle, self.lane_time = 0.0, -1e9
        self.finished = False
        self.moved_at = None            # sim time when the robot started moving
        self.stop = False
        # real robot: hold still until the operator says go (robot.sh)
        self.go = not self.declare_parameter('wait_for_go', False).value
        # folder for a CSV of every run ('' = none)
        self.run_log = self.declare_parameter('run_log', '').value
        self.rows, self.state, self.measured = [], (math.nan, math.nan), (0.0, 0.0)
        self.obstacle, self.shift = math.inf, 0.0   # Mission 2 columns
        self.range, self.lane_state, self.tapes = math.inf, -1, 0
        if self.run_log:
            self.create_subscription(Vector3Stamped, '/amr/state', self.on_state, 10)
            self.create_subscription(Float32, '/amr/obstacle_distance', lambda m:
                                     setattr(self, 'obstacle', m.data), 10)
            self.create_subscription(Float32, '/amr/lane_shift', lambda m:
                                     setattr(self, 'shift', m.data), 10)
            self.create_subscription(Range, '/amr/range', lambda m:
                                     setattr(self, 'range', m.range), 10)
            self.create_subscription(String, '/amr/lane_state', lambda m: setattr(
                self, 'lane_state', LANE_STATES.get(m.data, -1)), 10)
        self.error = 0.0
        self.last_error_time = None
        self.e_f = 0.0
        self.start_time = time.monotonic()

        self.create_subscription(
            Float32, error_topic, self.on_error, 10)
        self.create_subscription(Vector3Stamped, '/amr/lane_pose', self.on_pose, 10)
        self.progress_pub = self.create_publisher(Float32, '/amr/progress', 10)
        self.create_subscription(Bool, '/amr/stop', self.on_stop, 10)
        self.create_subscription(Bool, '/amr/go', self.on_go, QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(
            Odometry, '/amr/diff_drive_base_controller/odom', self.on_odom, 10)
        # simulation test only: delay every command (0 = off, the robot's value)
        self.output_delay = self.declare_parameter('output_delay', 0.0).value
        self.delayed = collections.deque()
        self.cmd_pub = self.create_publisher(
            TwistStamped, '/amr/diff_drive_base_controller/cmd_vel', 10)
        self.create_timer(1.0 / CONTROL_RATE, self.on_timer)

        self.get_logger().info(
            f'Pure pursuit started (Ld={self.lookahead} m, v={self.speed} m/s, '
            f'slowdown={self.slowdown}, steer limit={self.steer_limit} rad/s)')

    def on_error(self, msg: Float32) -> None:
        self.error = float(msg.data)
        self.last_error_time = time.monotonic()

    def on_odom(self, msg: Odometry) -> None:
        xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        # before the first go the robot may be pushed into place by hand
        if self.last_xy is not None and (self.go or self.moved_at is not None):
            step = math.hypot(xy[0] - self.last_xy[0], xy[1] - self.last_xy[1])
            fresh = time.monotonic() - self.lane_time < STALE_TIMEOUT
            self.travel += step * (math.cos(self.lane_angle) if fresh else 1.0)
        self.last_xy = xy
        self.measured = (msg.twist.twist.linear.x, msg.twist.twist.angular.z)
        self.progress_pub.publish(Float32(data=self.travel))
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.moved_at is None and self.travel > 0.01:
            self.moved_at = now
        if self.travel >= self.finish and not self.finished:
            self.finished = True
            self.get_logger().info(
                f'Finished: {self.travel:.3f} m of odometry in '
                f'{now - self.moved_at:.1f} s (sim time)')

    def on_pose(self, msg: Vector3Stamped) -> None:
        self.lane_angle, self.lane_time = msg.vector.y, time.monotonic()
        self.tapes = int(msg.vector.z)

    def on_stop(self, msg: Bool) -> None:
        self.stop = msg.data

    def on_go(self, msg: Bool) -> None:
        if msg.data != self.go:
            self.get_logger().info('go' if msg.data else 'hold')
            if not msg.data:
                self.save_run()
        self.go = msg.data

    def on_timer(self) -> None:
        now = time.monotonic()
        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = 'odom'

        if (self.stop or not self.go or now - self.start_time < WARMUP_TIME
                or self.finished):
            self.send(cmd)           # zero: the driver brakes evenly
            if self.finished and self.rows:
                self.record(now, 0.0, 0.0)      # log the braking too
                if abs(self.measured[0]) < 0.01:
                    self.save_run()
            return

        if (self.last_error_time is None
                or now - self.last_error_time > STALE_TIMEOUT
                or not math.isfinite(self.error)):
            self.e_f = 0.0
            if self.travel >= self.blind_from:
                # the tapes have ended: straight on to the finish at full speed
                cmd.twist.linear.x = float(self.speed)
                self.record(now, self.speed, 0.0)
            else:
                self.record(now, 0.0, 0.0, lane_ok=False)   # lane lost: logged
            self.send(cmd)
            return

        self.e_f += ALPHA_E * (self.error - self.e_f)

        # Bearing of lane centre: e>0 (lane right) -> negative (right).
        bearing = -math.atan(self.e_f * CX / self.focal_px) - self.slip_angle

        # omega = v * curvature, curvature = 2 sin(alpha) / Ld, with the speed
        # the robot has now (plus what it gains until the wheels respond):
        # with the cruise speed it turned far too sharply while starting
        v_now = self.speed
        if self.steer_lead >= 0.0:
            v_now = min(self.speed, max(0.0, self.measured[0]) + self.steer_lead)
        steer = (2.0 * v_now * math.sin(bearing)) / self.lookahead
        steer = max(-self.steer_limit, min(self.steer_limit, steer))

        slowdown = self.change_slowdown if self.changing else self.slowdown
        speed = self.speed * (1.0 - slowdown * abs(self.e_f))

        speed = max(0.0, speed)

        # Never ask more than the motors can do: scale v and w together,
        # which keeps the path curvature.
        wheel = (speed + abs(steer) * EFFECTIVE_TRACK / 2.0) / WHEEL_RADIUS
        if wheel > self.max_wheel:
            speed *= self.max_wheel / wheel
            steer *= self.max_wheel / wheel

        cmd.twist.linear.x = float(speed)
        cmd.twist.angular.z = float(steer)
        self.send(cmd)
        self.record(now, speed, steer)

    def send(self, cmd) -> None:
        """Publish the command, or (simulation test only, output_delay > 0)
        hold it back that long to mimic the real robot's slower response."""
        if self.output_delay <= 0.0:
            self.cmd_pub.publish(cmd)
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        self.delayed.append((now, cmd))
        while self.delayed and now - self.delayed[0][0] >= self.output_delay - 1e-3:
            self.cmd_pub.publish(self.delayed.popleft()[1])

    def on_state(self, msg: Vector3Stamped) -> None:
        self.state = (msg.vector.x, msg.vector.y)

    def record(self, now, speed, steer, lane_ok=True) -> None:
        if self.run_log:
            fresh = (self.lane_time is not None
                     and time.monotonic() - self.lane_time < CAMERA_FRESH)
            self.rows.append((now, self.travel, self.state[0] * 100.0,
                              math.degrees(self.state[1]), self.e_f, speed, steer,
                              *self.measured,
                              min(self.obstacle, 9.99) * 100.0, self.shift * 100.0,
                              float(self.stop),
                              min(self.range, 9.99) * 100.0, self.lane_state,
                              self.tapes if fresh else 0, float(fresh), float(lane_ok)))

    def save_run(self) -> None:
        """The run as CSV, written when it ends (not while driving)."""
        rows, self.rows = self.rows, []
        if not rows:
            return
        path = os.path.join(self.run_log, time.strftime('run_%m-%d_%H-%M-%S.csv'))
        try:
            with open(path, 'w') as f:
                # lane_state: 0 START, 1 SWITCH_LEFT, 2 SWITCH_RIGHT, 3 IDLE,
                # -1 none; tapes: tapes the camera used (0 = no fresh frame);
                # camera_ok: fresh camera lane; lane_ok: 0 = lane lost, robot held
                f.write('t,travel_m,d_cm_left,heading_deg_left,lane_error,v_cmd,w_cmd,'
                        'v_wheels,w_wheels,obstacle_cm,lane_shift_cm,stop,'
                        'range_cm,lane_state,tapes,camera_ok,lane_ok\n')
                for r in rows:
                    f.write(','.join(f'{x:.3f}' for x in (r[0] - rows[0][0], *r[1:])) + '\n')
        except OSError as e:
            self.get_logger().warn(f'run log not written: {e}')


def main():
    rclpy.init()
    node = PurePursuitController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.save_run()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
