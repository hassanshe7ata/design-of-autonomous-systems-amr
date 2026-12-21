#!/usr/bin/env python3
"""Hiwonder MD02 four-channel encoder motor board over I2C (real robot).

Replaces the simulation's diff_drive_controller: the same topics, so the
keyboard, pure pursuit, the filter and the lane manager run unchanged.

    /amr/diff_drive_base_controller/cmd_vel  geometry_msgs/TwistStamped (in)
    /amr/diff_drive_base_controller/odom     nav_msgs/Odometry, from encoders
    /amr/wheel_counts   std_msgs/Int32MultiArray, raw encoder totals of board
                        channels M1..M4 (board order and signs, for wiring checks)

Registers (from the old ESP32 firmware, docs/SIM2REAL.md section 1):
    0x14 motor type (3), 0x15 encoder polarity (0),
    0x33 closed-loop speed, 4 x int8, encoder pulses per 10 ms,
    0x3C encoder totals, 4 x int32 little endian (write zeros to reset).
Motor order M1..M4 = front left, front right, back left, back right.

Safety: the motors stop when no command arrives for cmd_timeout, on
shutdown, and with `md02_driver.py --stop` (used by robot.sh).  The board
keeps the last speed if this process is killed hard (kill -9, power loss
of the Pi) or the I2C bus hangs: keep a hand near the power switch.

I2C errors do not end the node: after `reconnect_after` failed cycles in a
row it sets the board up again (once a second) until the board answers.

Parameters: config/robot_hw.yaml.
"""

import math
import struct
import sys
import time

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu
from std_msgs.msg import Int32MultiArray

from i2c_device import I2CDevice

REG_MOTOR_TYPE = 0x14
REG_POLARITY = 0x15
REG_SPEED = 0x33
REG_ENCODERS = 0x3C
SPEED_SMOOTHING = 0.1       # s, low-pass of the odometry speed
BAD_READS_RESTART = 5   # implausible encoder reads in a row before counting from them
ASKED_LAG = 0.25        # s, wheel speed + its smoothing behind the command
TOP_MARGIN = 0.01       # m/s asked above what is reached
LEARN_AFTER = 0.3       # s after the launch ramp
YAW_LAG = 0.12          # s, motors + gyro filter behind the command
TRIM_LIMIT = 0.8        # rad/s the gyro may add


def stop_motors(board: I2CDevice) -> None:
    for _ in range(3):
        board.write(REG_SPEED, struct.pack('<4b', 0, 0, 0, 0))
        time.sleep(0.01)


class MD02Driver(Node):
    def __init__(self):
        super().__init__('md02_driver')
        p = self.declare_parameter
        bus = p('i2c_bus', 1).value
        address = p('address', 0x34).value
        self.motor_type = p('motor_type', 3).value
        self.polarity = p('encoder_polarity', 0).value
        self.reconnect_after = p('reconnect_after', 10).value   # failed cycles
        self.radius = p('wheel_radius', 0.0394).value          # m
        self.track = p('effective_track', 0.5025).value       # m, turning
        # What the encoders cannot see, per metre driven, + = left (measured
        # with ./robot.sh calibrate): turning [rad/m] with equal wheel speeds,
        # sliding sideways [m/m] with the body straight.
        self.yaw_slip = p('yaw_slip', 0.0).value
        self.side_slip = p('side_slip', 0.0).value
        # Gyro yaw control while driving: trims the wheels until the body turns
        # as asked.  With the motors at their top speed this slows the inner
        # side by just what the turn needs.  0 = off.
        self.yaw_kp = p('yaw_kp', 0.0).value
        self.yaw_ki = p('yaw_ki', 0.0).value                  # 1/s
        # Learn the speed the motors really reach (battery, floor) and ask for
        # just that: wheels at their limit answer steering 0.3 s late.
        self.top_rate = p('top_speed_rate', 0.0).value        # 1/s, 0 = off
        self.asked, self.side_speed = [0.0, 0.0], [0.0, 0.0]   # left, right m/s
        self.behind = [0.0, 0.0]            # m/s, left and right, averaged
        self.cruise_time = 0.0
        self.gyro, self.gyro_time = 0.0, -1e9
        self.w_expected = self.trim = 0.0
        self.ticks = p('ticks_per_rev', 1980.0).value         # per wheel turn
        self.max_wheel = p('max_wheel_speed', 16.5).value     # rad/s
        # first guess of the speed the motors reach, learned from there
        self.top_start = min(p('top_speed_start', 10.0).value, self.max_wheel * self.radius)
        self.top_rise = p('top_speed_rise', 0.03).value       # m/s^2
        self.top = self.top_start                             # m/s
        self.accel = p('max_acceleration', 1.0).value         # m/s^2
        self.alpha = p('max_angular_acceleration', 10.0).value  # rad/s^2
        self.timeout = p('cmd_timeout', 0.5).value            # s
        # board channel (1..4) of each wheel, in the order FL FR BL BR
        self.channels = [c - 1 for c in p('wheel_channels', [1, 2, 3, 4]).value]
        if sorted(self.channels) != [0, 1, 2, 3]:
            raise ValueError(f'wheel_channels must use 1..4 once each: {self.channels}')
        self.motor_signs = list(p('motor_signs', [1, -1, -1, 1]).value)
        self.encoder_signs = list(p('encoder_signs', [1, -1, -1, 1]).value)
        rate = p('rate', 50.0).value

        self.board = I2CDevice(bus, address)
        self.ready = False                  # board set up
        self.last_setup = -1e9
        self.failed = 0                     # failed cycles in a row

        # register value per rad/s: pulses per 10 ms
        self.per_rad_s = self.ticks / (2.0 * math.pi * 100.0)
        self.m_per_tick = 2.0 * math.pi * self.radius / self.ticks

        self.target = (0.0, 0.0)            # commanded v, w
        self.cmd_time = None
        self.v = self.w = 0.0               # ramped command
        self.last_counts = None
        self.last_read = 0.0
        self.bad_reads = 0                 # implausible encoder reads in a row
        self.v_meas = 0.0                  # odometry speed, smoothed
        self.w_meas = 0.0
        self.last_time = time.monotonic()
        self.x = self.y = self.yaw = 0.0
        self.errors = 0

        # BEST_EFFORT accepts both the keyboard (best effort) and pure
        # pursuit (reliable).
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(
            TwistStamped, '/amr/diff_drive_base_controller/cmd_vel', self.on_cmd, qos)
        if self.yaw_kp or self.yaw_ki:
            self.create_subscription(Imu, '/amr/imu', self.on_imu, qos)
        self.odom_pub = self.create_publisher(
            Odometry, '/amr/diff_drive_base_controller/odom', 10)
        self.counts_pub = self.create_publisher(Int32MultiArray, '/amr/wheel_counts', 10)
        self.create_timer(1.0 / rate, self.on_timer)
        self.get_logger().info(
            f'MD02 on i2c-{bus} 0x{address:02x}: {self.ticks:.0f} ticks/rev, '
            f'r={self.radius} m, track={self.track} m, max {self.max_wheel} rad/s')
        self.setup()

    def setup(self) -> None:
        """Motor type, polarity, encoders to zero, motors stopped."""
        self.last_setup = time.monotonic()
        try:
            self.board.write(REG_MOTOR_TYPE, bytes([self.motor_type]))
            time.sleep(0.01)
            self.board.write(REG_POLARITY, bytes([self.polarity]))
            time.sleep(0.01)
            self.board.write(REG_ENCODERS, bytes(16))
            stop_motors(self.board)
        except OSError as e:
            self.get_logger().error(f'I2C: board not answering ({e}); retrying',
                                    throttle_duration_sec=5.0)
            return
        if self.errors:
            self.get_logger().warn(f'board set up again after {self.errors} I2C errors')
        self.ready = True
        self.failed = 0
        self.last_counts = None             # counts restart at zero
        self.v = self.w = 0.0               # ramp up again from standstill

    def on_cmd(self, msg: TwistStamped) -> None:
        self.target = (msg.twist.linear.x, msg.twist.angular.z)
        self.cmd_time = time.monotonic()

    def on_imu(self, msg: Imu) -> None:
        self.gyro += 0.3 * (msg.angular_velocity.z - self.gyro)   # ~30 ms
        self.gyro_time = time.monotonic()

    def yaw_control(self, now, dt) -> float:
        """Extra turn rate [rad/s] for the wheels, from the gyro."""
        if now - self.gyro_time > 0.1 or self.v < 0.15:    # no gyro / not driving
            self.trim, self.w_expected = 0.0, self.w
            return 0.0
        # what the body should be doing now: the command after the motor lag
        self.w_expected += min(1.0, dt / YAW_LAG) * (self.w - self.w_expected)
        error = self.w_expected - self.gyro
        self.trim = max(-TRIM_LIMIT, min(TRIM_LIMIT, self.trim + self.yaw_ki * error * dt))
        return max(-TRIM_LIMIT, min(TRIM_LIMIT, self.trim + self.yaw_kp * error))

    def learn_top_speed(self, v_goal, left, right, dt) -> None:
        """Lower self.top while the faster side stays behind its command."""
        k = min(1.0, dt / ASKED_LAG)
        self.asked[0] += k * (left - self.asked[0])
        self.asked[1] += k * (right - self.asked[1])
        if not self.top_rate:
            return
        limit = self.max_wheel * self.radius
        if v_goal < 0.3:                               # stopping: start afresh
            self.top, self.cruise_time = self.top_start, 0.0
            self.behind = [0.0, 0.0]
            return
        # launching: the wheels are behind because they accelerate
        self.cruise_time = self.cruise_time + dt if self.v > 0.95 * min(v_goal, self.top) else 0.0
        if self.cruise_time > LEARN_AFTER:
            # averaged, so that shaking does not look like weak motors
            for i in (0, 1):
                self.behind[i] += min(1.0, dt / 0.3) * (
                    self.asked[i] - self.side_speed[i] - self.behind[i])
            short = max(self.behind) - TOP_MARGIN
            self.top += dt * (-self.top_rate * short if short > 0.0 else self.top_rise)
            self.top = max(0.75 * self.top_start, min(limit, self.top))

    def on_timer(self) -> None:
        now = time.monotonic()
        dt = max(1e-3, now - self.last_time)
        self.last_time = now
        if not self.ready:
            if now - self.last_setup > 1.0:
                self.setup()
            return

        v_goal, w_goal = self.target
        if self.cmd_time is None or now - self.cmd_time > self.timeout:
            v_goal = w_goal = 0.0
        self.v += max(-self.accel * dt, min(self.accel * dt, v_goal - self.v))
        self.w += max(-self.alpha * dt, min(self.alpha * dt, w_goal - self.w))

        if v_goal > 0.3:
            self.v = min(self.v, self.top)
        half = self.track / 2.0
        w = self.w - self.yaw_slip * self.v + self.yaw_control(now, dt)
        left = (self.v - w * half) / self.radius           # rad/s
        right = (self.v + w * half) / self.radius
        limit = min(self.max_wheel, self.top / self.radius)
        peak = max(abs(left), abs(right))
        if peak > limit:                                   # steering first: slow both sides
            turn = min(abs(right - left) / 2.0, limit)
            middle = math.copysign(limit - turn, left + right)
            turn = math.copysign(turn, right - left)
            left, right = middle - turn, middle + turn
        self.learn_top_speed(v_goal, left * self.radius, right * self.radius, dt)
        wheels = (left, right, left, right)                # FL FR BL BR
        values = [0, 0, 0, 0]                              # board channels
        for speed, sign, ch in zip(wheels, self.motor_signs, self.channels):
            values[ch] = max(-127, min(127, round(speed * sign * self.per_rad_s)))
        try:
            self.board.write(REG_SPEED, struct.pack('<4b', *values))
            counts = struct.unpack('<4i', self.board.read(REG_ENCODERS, 16))
            read_time = time.monotonic()
        except OSError as e:
            self.errors += 1
            self.failed += 1
            self.get_logger().error(f'I2C: {e} ({self.errors} errors)',
                                    throttle_duration_sec=1.0)
            if self.failed >= self.reconnect_after:
                self.ready = False
            return
        self.failed = 0
        self.publish_odom(counts, read_time)

    def publish_odom(self, counts, read_time) -> None:
        self.counts_pub.publish(Int32MultiArray(data=list(counts)))
        if self.last_counts is None:
            self.last_counts, self.last_read = counts, read_time
            return
        # speed over the time between the two encoder reads (a skipped
        # cycle or timer jitter then does not show up as a speed spike)
        dt = max(1e-3, read_time - self.last_read)
        # A corrupted I2C read (seen 2026-12-21: one step of 4 million
        # pulses = 524 m) is dropped; the next good read counts from the
        # last good one.  Several in a row: the counts really changed.
        limit = 3.0 * self.max_wheel * self.ticks / (2.0 * math.pi) * dt + 100
        if any(abs(a - b) > limit for a, b in zip(counts, self.last_counts)):
            self.bad_reads += 1
            self.get_logger().warn(f'encoder jump ignored ({self.bad_reads} in a row)',
                                   throttle_duration_sec=1.0)
            if self.bad_reads >= BAD_READS_RESTART:
                self.last_counts, self.last_read, self.bad_reads = counts, read_time, 0
            return
        self.bad_reads = 0
        self.last_read = read_time
        moved = [(counts[ch] - self.last_counts[ch]) * sign * self.m_per_tick
                 for ch, sign in zip(self.channels, self.encoder_signs)]   # FL FR BL BR
        self.last_counts = counts
        left = (moved[0] + moved[2]) / 2.0
        right = (moved[1] + moved[3]) / 2.0
        distance = (left + right) / 2.0
        turn = (right - left) / self.track + self.yaw_slip * distance
        side = self.side_slip * distance
        heading = self.yaw + turn / 2.0
        self.x += distance * math.cos(heading) - side * math.sin(heading)
        self.y += distance * math.sin(heading) + side * math.cos(heading)
        self.yaw = math.atan2(math.sin(self.yaw + turn), math.cos(self.yaw + turn))

        odom = Odometry()
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'chassis'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = math.sin(self.yaw / 2.0)
        odom.pose.pose.orientation.w = math.cos(self.yaw / 2.0)
        k = min(1.0, dt / SPEED_SMOOTHING)       # ~0.1 s low-pass
        self.v_meas += k * (distance / dt - self.v_meas)
        self.side_speed[0] += k * (left / dt - self.side_speed[0])
        self.side_speed[1] += k * (right / dt - self.side_speed[1])
        self.w_meas += k * (turn / dt - self.w_meas)
        odom.twist.twist.linear.x = self.v_meas
        odom.twist.twist.angular.z = self.w_meas
        self.odom_pub.publish(odom)

    def stop(self) -> None:
        try:
            stop_motors(self.board)
        except OSError as e:
            print(f'md02_driver: could not stop the motors: {e}', file=sys.stderr)


def main():
    if '--stop' in sys.argv:                # robot.sh: motors to zero, no ROS
        try:
            board = I2CDevice(1, 0x34)
            stop_motors(board)
            board.close()
        except OSError as e:
            print(f'md02_driver: motor board not answering ({e}): '
                  'switch off the motor power if wheels are turning')
            sys.exit(1)
        print('md02_driver: motors stopped')
        return
    rclpy.init()
    node = MD02Driver()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
