#!/usr/bin/env python3
"""Floor calibration (docs/SIM2REAL.md 3.2, 3.3), real robot, in 5 m.

Run with ./robot.sh calibrate (drivers without the keyboard).  Out and back:

  1. Put the robot's CENTRE (halfway between the axles) on a floor mark A,
     pointing along a straight reference line, 5 m free ahead, press Enter.
     It drives `DISTANCE` m by odometry, holding its heading with the gyro,
     and stops at B.
  2. Measure where the centre stopped: along the line from A, and sideways.
  3. Enter: it turns 180 deg left on the spot (by the gyro) and drives
     `DISTANCE` m back towards A.  Measure the same two distances.
  4. Enter: it turns 180 deg right, so it faces the start direction again.

Sideways is always + = left, - = right, seen from A along the line.

What comes out:
  - wheel_radius, from each way: old * measured / odometry distance.
  - side_slip: the robot slides sideways while its body points straight
    (uneven roller contact).  Seen at B; includes the aiming error at A.
  - yaw_slip: how much the body turns per metre while the encoders say
    straight.  Encoders cannot see either slip, so the heading is held with
    the gyro (checked 2026-12-19: with encoder heading the body turned 6 deg
    in 4.5 m).
  - gyro_scale: the angle between the two ways on the floor / by the gyro.
    Aiming error and side slip cancel.  1 deg is 8 cm at A.
  - effective_track: old * odometry angle / true angle, from both turns.
Results: config/robot_hw.yaml, and WHEEL_RADIUS / EFFECTIVE_TRACK in
scripts/pure_pursuit_controller.py.  Log: log/floor_calibration.txt.
The robot must stand still at the start of ./robot.sh (gyro bias).
Ctrl+C stops the robot at any time.

Environment: DISTANCE (default 4.5 m), STRAIGHT_SPEED (default 0.3 m/s),
SPEED (turning, default 1.0 rad/s).
"""

import math
import os
import threading
import time

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
import rclpy
import rclpy.executors
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu
import yaml

from ament_index_python.packages import get_package_share_directory

SLOW_ANGLE = math.radians(30.0)   # slow down for the last part
SLOW_SPEED = 0.3                  # rad/s
TURN_TOL = math.radians(1.0)      # a turn must end this close before driving on
SETTLE = 1.5                      # s standing still after the stop
DRIFT_TIME = 3.0                  # s standing still before a run: gyro drift
RATE = 20.0                       # Hz command rate
HEADING_GAIN = 2.0                # rad/s per rad, straight runs
HEADING_LIMIT = 0.3               # rad/s


def hw_param(node_name, name):
    path = os.path.join(get_package_share_directory('amr_robot'),
                        'config', 'robot_hw.yaml')
    with open(path) as f:
        return yaml.safe_load(f)[node_name]['ros__parameters'][name]


class FloorCalibration(Node):
    def __init__(self):
        super().__init__('floor_calibration')
        self.lock = threading.Lock()
        self.gyro = 0.0                 # integrated gyro angle [rad]
        self.odom = 0.0                 # unwrapped odometry yaw [rad]
        self.imu_t = None
        self.imu_rate = 0.0
        self.odom_yaw = None
        self.pos = None                 # odometry x, y
        self.imu_seen = self.odom_seen = 0.0
        self.pub = self.create_publisher(
            TwistStamped, '/amr/diff_drive_base_controller/cmd_vel',
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(Imu, '/amr/imu', self.on_imu, 50)
        self.create_subscription(
            Odometry, '/amr/diff_drive_base_controller/odom', self.on_odom, 10)

    def on_imu(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        w = msg.angular_velocity.z
        with self.lock:
            if self.imu_t is not None and 0.0 < t - self.imu_t < 0.2:
                self.gyro += 0.5 * (w + self.imu_rate) * (t - self.imu_t)
            self.imu_t, self.imu_rate = t, w
            self.imu_seen = time.monotonic()

    def on_odom(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        with self.lock:
            if self.odom_yaw is not None:
                self.odom += math.atan2(math.sin(yaw - self.odom_yaw),
                                        math.cos(yaw - self.odom_yaw))
            self.odom_yaw = yaw
            self.pos = (msg.pose.pose.position.x, msg.pose.pose.position.y)
            self.odom_seen = time.monotonic()

    def angles(self):
        with self.lock:
            return self.gyro, self.odom

    def alive(self):
        now = time.monotonic()
        return now - self.imu_seen < 0.5 and now - self.odom_seen < 0.5

    def command(self, w, v=0.0):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'odom'
        msg.twist.linear.x = float(v)
        msg.twist.angular.z = float(w)
        self.pub.publish(msg)

    def straight(self, goal, speed):
        """Drive `goal` m by odometry, heading held with the gyro.

        Returns (distance, direction of the line from start to end, heading at
        the end, heading change by the encoders); angles relative to the start
        heading, by gyro without its drift (except the last).  Relative, so the
        drift while the user measures between two runs does not count.
        """
        drift = self.measure_drift()
        with self.lock:
            last, gyro0, odom0 = self.pos, self.gyro, self.odom
        start = time.monotonic()
        x = y = 0.0                     # path in the frame of the start heading

        def update():
            nonlocal last, x, y
            with self.lock:
                pos, gyro = self.pos, self.gyro
            heading = gyro - gyro0 - drift * (time.monotonic() - start)
            step = math.hypot(pos[0] - last[0], pos[1] - last[1])
            last = pos
            x += step * math.cos(heading)
            y += step * math.sin(heading)
            return heading

        limit = 3.0 * goal / speed + 10.0
        while x < goal:
            if time.monotonic() - start > limit or not self.alive():
                self.stop()
                raise RuntimeError('straight run aborted: timeout or IMU/odometry lost')
            turn = max(-HEADING_LIMIT, min(HEADING_LIMIT, -HEADING_GAIN * update()))
            self.command(turn, speed if goal - x > 0.3 else min(speed, 0.1))
            time.sleep(1.0 / RATE)
        end = time.monotonic()
        while time.monotonic() - end < SETTLE:
            update()
            self.command(0.0)
            time.sleep(1.0 / RATE)
        heading = update()
        return math.hypot(x, y), math.atan2(y, x), heading, self.angles()[1] - odom0

    def measure_drift(self):
        """Gyro drift [rad/s] while standing still, subtracted from each run."""
        for _ in range(int(0.5 * RATE)):            # settle
            self.command(0.0)
            time.sleep(1.0 / RATE)
        gyro0, t0 = self.angles()[0], time.monotonic()
        while time.monotonic() - t0 < DRIFT_TIME:
            self.command(0.0)
            time.sleep(1.0 / RATE)
        return (self.angles()[0] - gyro0) / (time.monotonic() - t0)

    def stop(self):
        for _ in range(5):
            self.command(0.0)
            time.sleep(0.05)

    def turn(self, direction, goal, speed):
        """Turn until the gyro has counted `goal` rad; return the angles turned."""
        drift = self.measure_drift()
        gyro0, odom0 = self.angles()
        start = time.monotonic()

        def turned():
            return direction * (self.angles()[0] - gyro0 - drift * (time.monotonic() - start))

        limit = 3.0 * goal / speed + 10.0           # safety timeout
        while True:
            done = turned()
            if done >= goal:
                break
            if time.monotonic() - start > limit or not self.alive():
                self.stop()
                raise RuntimeError('turn aborted: timeout or IMU/odometry lost')
            w = speed if goal - done > SLOW_ANGLE else min(speed, SLOW_SPEED)
            self.command(direction * w)
            time.sleep(1.0 / RATE)
        end = time.monotonic()
        # It coasts past the goal (5 deg on the real robot, 2026-12-19, which
        # put the way back 40 cm off the line): settle, then turn back slowly.
        for _ in range(6):
            t0 = time.monotonic()
            while time.monotonic() - t0 < SETTLE:
                self.command(0.0)
                time.sleep(1.0 / RATE)
            error = goal - turned()
            if abs(error) < TURN_TOL:
                break
            sign = math.copysign(1.0, error)
            t0 = time.monotonic()
            # timed, not watched: a late gyro reading would overshoot again
            while time.monotonic() - t0 < abs(error) / SLOW_SPEED and self.alive():
                self.command(direction * sign * SLOW_SPEED)
                time.sleep(1.0 / RATE)
        else:
            self.stop()
            raise RuntimeError(f'turn aborted: still {math.degrees(goal - turned()):+.1f} deg '
                               'off after 6 corrections, not driving on')
        return turned(), direction * (self.angles()[1] - odom0), end - start


def ask_number(prompt):
    while True:
        text = input(prompt).strip()
        if not text:
            return None
        try:
            return float(text)
        except ValueError:
            print('  a number, please')


def wait_enter(prompt):
    input(f'\n{prompt}, hands off, then press Enter ...')


def main():
    speed = float(os.environ.get('SPEED', '1.0'))
    distance = float(os.environ.get('DISTANCE', '4.5'))
    straight_speed = float(os.environ.get('STRAIGHT_SPEED', '0.3'))
    track = hw_param('md02_driver', 'effective_track')
    radius = hw_param('md02_driver', 'wheel_radius')
    scale = hw_param('mpu6050_driver', 'gyro_scale')
    yaw_slip_now = hw_param('md02_driver', 'yaw_slip')     # already corrected by the driver
    side_slip_now = hw_param('/**', 'side_slip')

    rclpy.init()
    node = FloorCalibration()
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()
    lines = [time.strftime('%Y-%m-%d %H:%M:%S'),
             f'{distance:g} m out and back at {straight_speed:g} m/s, turns at '
             f'{speed:g} rad/s, wheel_radius {radius}, effective_track {track}, '
             f'gyro_scale {scale}']

    def report(row):
        print('  ' + row)
        lines.append(row)

    print(f'Floor calibration: {distance:g} m out, 180 deg left, {distance:g} m back, '
          '180 deg right.  Ctrl+C stops the robot.')
    print(f'Current wheel_radius {radius} m, effective_track {track} m, '
          f'gyro_scale {scale}.')
    print('Measure everything at the robot CENTRE, halfway between the axles.')
    print('Waiting for IMU and odometry ...')
    try:
        while not node.alive():
            time.sleep(0.2)
        def where(name):
            """Measured centre (along, left) from A in m, or None."""
            along = ask_number(f'  {name}: along the line from A in cm '
                               '(- = behind A; Enter = skip): ')
            if along is None:
                return None
            left = ask_number(f'  {name}: sideways from the line in cm '
                              '(+ = left, - = right, seen from A; Enter = 0): ')
            return along / 100.0, (left or 0.0) / 100.0

        wait_enter(f'1. OUT: robot centre on mark A, along the line, {distance + 0.5:g} m '
                   'free ahead')
        out, out_dir, out_end, out_odom = node.straight(distance, straight_speed)
        report(f'OUT: odometry {out * 100:.1f} cm, heading by gyro '
               f'{math.degrees(out_end):+.1f} deg, by encoders {math.degrees(out_odom):+.1f} deg')
        b = where('Stop B')

        wait_enter('2. TURN LEFT AND BACK: 0.3 m free around the robot')
        gyro_l, odom_l, _ = node.turn(1, math.pi, speed)
        back, back_dir, back_end, back_odom = node.straight(distance, straight_speed)
        report(f'LEFT: gyro {math.degrees(gyro_l):.1f} deg, odometry '
               f'{math.degrees(odom_l):.1f} deg')
        report(f'BACK: odometry {back * 100:.1f} cm, heading by gyro '
               f'{math.degrees(back_end):+.1f} deg, by encoders {math.degrees(back_odom):+.1f} deg')
        c = where('Stop near A') if b is not None else None

        wait_enter('3. TURN RIGHT: 0.3 m free around the robot')
        gyro_r, odom_r, _ = node.turn(-1, math.pi, speed)
        report(f'RIGHT: gyro {math.degrees(gyro_r):.1f} deg, odometry '
               f'{math.degrees(odom_r):.1f} deg')

        summary = []
        ratio = gyro_ratio = 1.0
        if b is not None:
            report('measured [cm]: B ' + ', '.join(f'{v * 100:+.1f}' for v in b)
                   + ('' if c is None else
                      '; near A ' + ', '.join(f'{v * 100:+.1f}' for v in c)))
            ratios = [math.hypot(*b) / out]
            if c is not None and c[0] > b[0] - 0.5 * back:
                summary.append('the stop near A does not fit the way back: check the '
                               'numbers and signs; not used')
                c = None
            if c is not None:
                way = (c[0] - b[0], c[1] - b[1])
                ratios.append(math.hypot(*way) / back)
                # angle on the floor from the way out to the way back (near pi)
                true = (math.atan2(way[1], way[0]) - math.atan2(b[1], b[0])) % (2.0 * math.pi)
                gyro_ratio = true / (out_end - out_dir + gyro_l + back_dir)
            ratio = sum(ratios) / len(ratios)
            summary.append(f'wheel_radius: {radius * ratio:.4f} m (now {radius}; '
                           + ', '.join(f'{n} {radius * r:.4f}'
                                       for n, r in zip(('out', 'back'), ratios)) + ')')
            if max(ratios) - min(ratios) > 0.02:
                summary.append('out and back differ by more than 2 %: measure again')
            slip = math.atan2(b[1], b[0]) - out_dir
            summary.append(f'side_slip: {math.tan(slip):+.3f} m per m, + = left (now '
                           f'{side_slip_now}; includes the aim at A, 1 deg = 0.017)')
            if c is not None:
                summary.append(f'gyro_scale: {scale * gyro_ratio:.4f} (now {scale}); '
                               'change it only if off by more than 2 %')
        yaw_slip = [yaw_slip_now + (g * gyro_ratio - o * ratio) / (d * ratio)
                    for g, o, d in ((out_end, out_odom, out), (back_end, back_odom, back))]
        summary.append(f'yaw_slip: {sum(yaw_slip) / 2:+.4f} rad per m, + = left '
                       f'(out {yaw_slip[0]:+.4f}, back {yaw_slip[1]:+.4f}; now {yaw_slip_now})')
        tracks = [track * odom * ratio / (gyro * gyro_ratio)
                  for gyro, odom in ((gyro_l, odom_l), (gyro_r, odom_r))]
        summary.append(f'effective_track: {sum(tracks) / 2:.4f} m '
                       f'(left {tracks[0]:.4f}, right {tracks[1]:.4f}; now {track})')
        if abs(tracks[0] - tracks[1]) > 0.05 * track:
            summary.append('left and right differ by more than 5 %: check the wheels '
                           'and roller contact before using the mean')
        print('\nResult (config/robot_hw.yaml; wheel_radius and effective_track also '
              'into pure_pursuit_controller.py):')
        for row in summary:
            print('  ' + row)
        lines += summary
    except (KeyboardInterrupt, EOFError):
        print('\naborted')
        lines.append('aborted')
    except RuntimeError as e:
        print(f'\n{e}')
        lines.append(str(e))
    finally:
        node.stop()
        os.makedirs('log', exist_ok=True)
        with open('log/floor_calibration.txt', 'a') as f:
            f.write('\n'.join(lines) + '\n\n')
        print('logged to log/floor_calibration.txt')
        executor.shutdown()
        spinner.join(timeout=2.0)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
