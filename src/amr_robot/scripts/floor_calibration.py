#!/usr/bin/env python3
"""Floor calibration (docs/SIM2REAL.md 3.2, 3.3), real robot.

Run with ./robot.sh calibrate (drivers without the keyboard).

First, wheel radius (the turn result depends on it):
  1. Put the robot behind a start mark, press Enter.
  2. It drives straight at `STRAIGHT_SPEED` until the odometry counts
     `DISTANCE` m, slowing down at the end, and settles.
  3. You measure the distance really driven in cm (same point on the robot
     at start and end) and how far it drifted sideways (cm, + = left).
  new wheel_radius = old * measured distance / odometry distance

Then the turns, for each direction (left, then right):

  1. You align the robot with a marker line on the floor and press Enter.
     It stands still for 3 s first (gyro drift is measured and removed).
  2. The robot turns on the spot at `speed` rad/s until the gyro has
     counted `turns` full turns, slowing down for the last 30 degrees,
     and settles.
  3. You measure how far the robot's heading ended from the marker, in
     degrees: positive = turned PAST the marker, negative = short of it
     (Enter alone = no marker measurement, the gyro is taken as true).

It prints and logs (log/floor_calibration.txt):
  - gyro angle, odometry angle, true angle (turns x 360 + your miss)
  - new effective_track = old * odometry angle (with the new radius) / true angle
        -> config/robot_hw.yaml (md02_driver) and EFFECTIVE_TRACK in
           scripts/pure_pursuit_controller.py
  - new gyro_scale = old * true angle / gyro angle (only with a marker)
        -> config/robot_hw.yaml (mpu6050_driver)
The robot must stand still at the start of ./robot.sh (gyro bias).

Environment: TURNS (default 2), SPEED (default 1.0 rad/s), DISTANCE
(default 2.0 m), STRAIGHT_SPEED (default 0.3 m/s).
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
        """Drive `goal` m by odometry; return (along, sideways) m, gyro angle."""
        drift = self.measure_drift()
        t_start = time.monotonic()
        with self.lock:
            (x0, y0), yaw0, gyro0 = self.pos, self.odom_yaw, self.gyro
        c, s = math.cos(yaw0), math.sin(yaw0)

        def moved():
            with self.lock:
                dx, dy = self.pos[0] - x0, self.pos[1] - y0
            return c * dx + s * dy, -s * dx + c * dy

        start = time.monotonic()
        limit = 3.0 * goal / speed + 10.0
        while moved()[0] < goal:
            if time.monotonic() - start > limit or not self.alive():
                self.stop()
                raise RuntimeError('straight run aborted: timeout or IMU/odometry lost')
            left = goal - moved()[0]
            self.command(0.0, speed if left > 0.15 else min(speed, 0.1))
            time.sleep(1.0 / RATE)
        end = time.monotonic()
        while time.monotonic() - end < SETTLE:
            self.command(0.0)
            time.sleep(1.0 / RATE)
        along, side = moved()
        return along, side, self.angles()[0] - gyro0 - drift * (time.monotonic() - t_start)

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


def ask_miss():
    while True:
        text = input('  Miss from the marker in degrees (+ past it, - short of it; '
                     'Enter = none): ').strip()
        if not text:
            return None
        try:
            return float(text)
        except ValueError:
            print('  a number, please')


def main():
    turns = float(os.environ.get('TURNS', '2'))
    speed = float(os.environ.get('SPEED', '1.0'))
    distance = float(os.environ.get('DISTANCE', '2.0'))
    straight_speed = float(os.environ.get('STRAIGHT_SPEED', '0.3'))
    track = hw_param('md02_driver', 'effective_track')
    radius = hw_param('md02_driver', 'wheel_radius')
    scale = hw_param('mpu6050_driver', 'gyro_scale')
    goal = turns * 2.0 * math.pi

    rclpy.init()
    node = FloorCalibration()
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()
    lines = [time.strftime('%Y-%m-%d %H:%M:%S'),
             f'distance {distance:g} m at {straight_speed:g} m/s, turns {turns:g} at '
             f'{speed:g} rad/s, wheel_radius {radius}, effective_track {track}, '
             f'gyro_scale {scale}']
    print(f'Floor calibration: {distance:g} m straight, then {turns:g} turns each way.')
    print(f'Current wheel_radius {radius} m, effective_track {track} m, '
          f'gyro_scale {scale}.')
    print('Waiting for IMU and odometry ...')
    try:
        while not node.alive():
            time.sleep(0.2)
        # 1. wheel radius
        input(f'\nSTRAIGHT: put the robot behind a start mark with {distance + 0.5:g} m '
              'free ahead, hands off, then press Enter ...')
        along, side, drift = node.straight(distance, straight_speed)
        print(f'  odometry: {along * 100:.1f} cm ahead, {side * 100:+.1f} cm sideways, '
              f'gyro heading change {math.degrees(drift):+.1f} deg')
        measured = ask_number('  Distance really driven in cm (Enter = skip): ')
        sideways = ask_number('  Sideways drift in cm, + = to the left (Enter = skip): ')
        ratio = 1.0 if measured is None else measured / 100.0 / along
        new_radius = radius * ratio
        row = (f'STRAIGHT: odometry {along * 100:.1f} cm, sideways {side * 100:+.1f} cm, '
               f'gyro {math.degrees(drift):+.1f} deg')
        if measured is not None:
            row += f', measured {measured:.1f} cm -> wheel_radius {new_radius:.4f} m'
        if sideways is not None:
            row += f', measured drift {sideways:+.1f} cm'
        print('  ' + row)
        lines.append(row)

        # 2. turns (odometry angles corrected with the new radius)
        results = []
        for direction, name in ((1, 'LEFT (counter-clockwise)'),
                                (-1, 'RIGHT (clockwise)')):
            input(f'\nAlign the robot with the marker for the {name} turn, '
                  'hands off, then press Enter ...')
            gyro, odom, seconds = node.turn(direction, goal, speed)
            odom *= ratio
            miss = ask_miss()
            true = gyro if miss is None else goal + math.radians(miss)
            new_track = track * odom / true
            row = (f'{name}: gyro {math.degrees(gyro):7.1f} deg, odometry '
                   f'{math.degrees(odom):7.1f} deg, true {math.degrees(true):7.1f} deg'
                   + ('' if miss is None else f' (miss {miss:+.1f})')
                   + f', {seconds:.1f} s -> effective_track {new_track:.4f} m')
            if miss is not None:
                row += f', gyro_scale {scale * true / gyro:.4f}'
            print('  ' + row)
            lines.append(row)
            results.append((gyro, odom, true, miss))

        tracks = [track * odom / true for _, odom, true, _ in results]
        summary = []
        if measured is not None:
            summary.append(f'wheel_radius: {new_radius:.4f} m (now {radius})')
        if sideways is not None and abs(sideways) > 0.02 * distance * 100:
            summary.append(f'sideways drift {sideways:+.1f} cm over {distance:g} m: '
                           'unequal motors or roller contact, fix before tuning')
        summary += [f'effective_track: {sum(tracks) / len(tracks):.4f} m '
                   f'(left {tracks[0]:.4f}, right {tracks[1]:.4f}; now {track})']
        scales = [scale * true / gyro for gyro, _, true, miss in results if miss is not None]
        if scales:
            summary.append(f'gyro_scale: {sum(scales) / len(scales):.4f} (now {scale}); '
                           'change it only if off by more than 2 %')
        print('\nResult (put into config/robot_hw.yaml; wheel_radius and effective_track '
              'also into WHEEL_RADIUS / EFFECTIVE_TRACK in pure_pursuit_controller.py):')
        for row in summary:
            print('  ' + row)
        if abs(tracks[0] - tracks[1]) > 0.05 * track:
            note = ('left and right differ by more than 5 %: check the wheels '
                    'and roller contact before using the mean')
            print('  ' + note)
            summary.append(note)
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
