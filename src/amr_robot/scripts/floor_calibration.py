#!/usr/bin/env python3
"""Floor calibration (docs/SIM2REAL.md 3.2, 3.3), real robot, in 5 m.

Run with ./robot.sh calibrate (drivers without the keyboard).  Out and back:

  1. Put the robot's CENTRE (halfway between the axles) on a start mark A,
     with 5 m free ahead, press Enter.  It drives straight `DISTANCE` m by
     odometry, holding its heading with the wheel encoders, and stops.
     (Not the gyro: its zero shifts when the robot moves.  On 2026-12-19
     that bent a 4.5 m run 23 cm to the right; the encoders saw it.)
  2. Mark the floor under its centre (B), measure A to B.
  3. Enter: it turns 180 deg left on the spot (by the gyro) and drives
     `DISTANCE` m back towards A.
  4. Measure where its centre stopped relative to A: short of / past it, and
     left / right of the line A-B.
  5. Enter: it turns 180 deg right, so it faces the start direction again.

What each measurement gives:
  - A to B and the way back: two values of wheel_radius.  (The stop near A
    alone says nothing about it: an error cancels out and back.)
      new wheel_radius = old * measured distance / odometry distance
  - the sideways miss at A: the angle really turned.  1 deg of error is 8 cm
    after 4.5 m, so this checks the gyro without measuring an angle.
      new gyro_scale = old * true angle / gyro angle
  - both turns, gyro (corrected) against odometry (corrected radius):
      new effective_track = old * odometry angle / true angle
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
        """Drive `goal` m by odometry, heading held with the wheel encoders.

        Returns (distance, direction of the line from start to end, heading at
        the end, gyro drift while driving [rad/s]); angles by odometry,
        relative to the heading at the start.
        """
        drift = self.measure_drift()
        with self.lock:
            (x0, y0), yaw0, odom0, gyro0 = self.pos, self.odom_yaw, self.odom, self.gyro
        c, s = math.cos(yaw0), math.sin(yaw0)
        start = time.monotonic()

        def moved():
            with self.lock:
                dx, dy, heading = self.pos[0] - x0, self.pos[1] - y0, self.odom - odom0
            return c * dx + s * dy, -s * dx + c * dy, heading

        limit = 3.0 * goal / speed + 10.0
        while True:
            along, _, heading = moved()
            if along >= goal:
                break
            if time.monotonic() - start > limit or not self.alive():
                self.stop()
                raise RuntimeError('straight run aborted: timeout or IMU/odometry lost')
            turn = max(-HEADING_LIMIT, min(HEADING_LIMIT, -HEADING_GAIN * heading))
            self.command(turn, speed if goal - along > 0.3 else min(speed, 0.1))
            time.sleep(1.0 / RATE)
        end = time.monotonic()
        while time.monotonic() - end < SETTLE:
            self.command(0.0)
            time.sleep(1.0 / RATE)
        x, y, heading = moved()
        shift = (self.angles()[0] - gyro0 - heading) / (time.monotonic() - start) - drift
        return math.hypot(x, y), math.atan2(y, x), heading, shift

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
        while time.monotonic() - end < SETTLE:      # stop and settle
            self.command(0.0)
            time.sleep(1.0 / RATE)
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
        wait_enter(f'1. OUT: robot centre on mark A, {distance + 0.5:g} m free ahead')
        out, out_dir, out_end, shift = node.straight(distance, straight_speed)
        report(f'OUT: odometry {out * 100:.1f} cm, sideways {out * math.sin(out_dir) * 100:+.1f} cm, '
               f'gyro zero shift while driving {math.degrees(shift):+.2f} deg/s')
        print('  Mark the floor under the robot centre: B.')
        ab = ask_number('  Distance A to B in cm (Enter = skip): ')

        wait_enter('2. TURN LEFT AND BACK: 0.3 m free around the robot')
        gyro_l, odom_l, _ = node.turn(1, math.pi, speed)
        back, back_dir, _, _ = node.straight(distance, straight_speed)
        report(f'LEFT: gyro {math.degrees(gyro_l):.1f} deg, odometry '
               f'{math.degrees(odom_l):.1f} deg')
        report(f'BACK: odometry {back * 100:.1f} cm')
        short = side = None
        if ab is not None:
            print('  Look from A towards B:')
            short = ask_number('  Centre stopped how far from A in cm, along the line '
                               '(+ = before reaching A, - = past A; Enter = skip): ')
        if short is not None:
            side = ask_number('  Sideways from the line A-B in cm '
                              '(+ = left, - = right, seen from A to B; Enter = skip): ')

        wait_enter('3. TURN RIGHT: 0.3 m free around the robot')
        gyro_r, odom_r, _ = node.turn(-1, math.pi, speed)
        report(f'RIGHT: gyro {math.degrees(gyro_r):.1f} deg, odometry '
               f'{math.degrees(odom_r):.1f} deg')

        summary = []
        ratio = gyro_ratio = 1.0
        if ab is not None:
            report(f'measured: A-B {ab:.1f} cm, short of A {short} cm, side {side} cm')
            ratios = [ab / 100.0 / out]
            if short is not None:
                ratios.append(math.hypot(ab - short, side or 0.0) / 100.0 / back)
            ratio = sum(ratios) / len(ratios)
            summary.append(f'wheel_radius: {radius * ratio:.4f} m (now {radius}; '
                           + ', '.join(f'{n} {radius * r:.4f}'
                                       for n, r in zip(('out', 'back'), ratios)) + ')')
            if max(ratios) - min(ratios) > 0.02:
                summary.append('out and back differ by more than 2 %: measure again')
        if side is not None:
            # direction A->B to direction of the way back: pi if it ends on the line
            true = math.pi - math.atan2(side, ab - short)
            gyro_ratio = true / (out_end - out_dir + gyro_l + back_dir)
            summary.append(f'gyro_scale: {scale * gyro_ratio:.4f} (now {scale}); '
                           'change it only if off by more than 2 %')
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
