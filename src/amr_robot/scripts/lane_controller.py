#!/usr/bin/env python3
"""Lane controller: camera lane estimate + IMU heading -> cmd_vel (Task 1).

Subscribes:
    /amr/lane    std_msgs/Float32MultiArray  [offset_m, heading_rad] (NaN = lost)
    /amr/imu     sensor_msgs/Imu             (yaw from orientation)
    /amr/diff_drive_base_controller/odom  nav_msgs/Odometry (wheel encoders)
Publishes:
    /amr/diff_drive_base_controller/cmd_vel  geometry_msgs/TwistStamped

Model (unicycle relative to a straight lane):
    y'   = v * sin(psi)       y   = lateral offset (+ = left of center)
    psi' = omega              psi = heading relative to lane (+ = CCW)

Heading stabilization (camera + IMU complementary filter):
    The lane is straight, so its direction in the IMU yaw frame is a
    constant.  Every camera frame gives a measurement of it:
        lane_yaw_meas = imu_yaw - psi_camera
    which is low-pass filtered into lane_yaw.  The heading used by the
    controller is then  psi = imu_yaw - lane_yaw : fast (100 Hz IMU),
    smooth, and still valid when the camera briefly misses the lane.

Lateral control (state feedback, i.e. a PD on the lateral offset):
    omega = -(K_Y * y + K_PSI * psi)
    closed loop: s^2 + K_PSI s + K_Y v = 0  ->  K_Y = wn^2 / v,
                 K_PSI = 2 zeta wn

Speed control: ramps up to CRUISE_SPEED, slows down with the heading
error, measured speed comes from the wheel-encoder odometry.

Mission logic: WAIT (until IMU + lane are seen) -> DRIVE -> DONE when the
lane has been lost for LOST_TIMEOUT s (end of the tape).
"""

import math

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32MultiArray

CRUISE_SPEED = 0.9      # m/s (diff-drive max is 1.0)
MIN_SPEED = 0.3         # m/s, lowest speed while driving
SLOW_PER_RAD = 3.0      # speed reduction factor per rad of heading error
ACCEL = 1.2             # m/s^2 ramp for the speed reference

WN = 3.0                # rad/s, closed-loop natural frequency
ZETA = 0.9              # damping
OMEGA_LIMIT = 2.0       # rad/s

LANE_YAW_ALPHA = 0.05   # complementary filter weight per camera frame
OFFSET_ALPHA = 0.5      # low-pass on the camera offset
LOST_TIMEOUT = 0.4      # s without lane -> mission finished / stop
RATE = 50.0             # Hz


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def quat_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class LaneController(Node):
    def __init__(self):
        super().__init__('lane_controller')
        self.imu_yaw = None
        self.lane_yaw = None
        self.y = 0.0
        self.last_lane_time = None
        self.v_ref = 0.0
        self.v_meas = 0.0
        self.dist = 0.0
        self.state = 'WAIT'
        self.t_start = None
        self.max_abs_y = 0.0

        self.create_subscription(Float32MultiArray, '/amr/lane', self.on_lane, 10)
        self.create_subscription(Imu, '/amr/imu', self.on_imu, 50)
        self.create_subscription(Odometry, '/amr/diff_drive_base_controller/odom',
                                 self.on_odom, 10)
        self.cmd_pub = self.create_publisher(
            TwistStamped, '/amr/diff_drive_base_controller/cmd_vel', 10)
        self.create_timer(1.0 / RATE, self.on_timer)
        self.get_logger().info(f'Lane controller started (v={CRUISE_SPEED} m/s, wn={WN})')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_imu(self, msg: Imu):
        self.imu_yaw = quat_yaw(msg.orientation)

    def on_odom(self, msg: Odometry):
        self.v_meas = msg.twist.twist.linear.x

    def on_lane(self, msg: Float32MultiArray):
        offset, heading = msg.data[0], msg.data[1]
        if not (math.isfinite(offset) and math.isfinite(heading)) or self.imu_yaw is None:
            return
        self.last_lane_time = self.now()
        meas = wrap(self.imu_yaw - heading)
        if self.lane_yaw is None:
            self.lane_yaw = meas
            self.y = offset
        else:
            self.lane_yaw = wrap(self.lane_yaw + LANE_YAW_ALPHA * wrap(meas - self.lane_yaw))
            self.y += OFFSET_ALPHA * (offset - self.y)

    def publish(self, v, w):
        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = 'chassis'
        cmd.twist.linear.x = float(v)
        cmd.twist.angular.z = float(w)
        self.cmd_pub.publish(cmd)

    def on_timer(self):
        t = self.now()
        dt = 1.0 / RATE
        lane_ok = self.last_lane_time is not None and t - self.last_lane_time < LOST_TIMEOUT

        if self.state == 'WAIT':
            if lane_ok and self.lane_yaw is not None:
                self.state = 'DRIVE'
                self.t_start = t
                self.get_logger().info('Lane acquired -> DRIVE')
            self.publish(0.0, 0.0)
            return

        if self.state == 'DONE':
            self.publish(0.0, 0.0)
            return

        if not lane_ok:
            self.state = 'DONE'
            self.publish(0.0, 0.0)
            self.get_logger().info(
                f'Lane ended -> DONE: time {t - self.t_start:.2f} s, '
                f'odom distance {self.dist:.2f} m, max |offset| {self.max_abs_y * 100:.1f} cm')
            return

        psi = wrap(self.imu_yaw - self.lane_yaw)
        # Propagate the offset between camera frames with the kinematic model
        self.y += self.v_meas * math.sin(psi) * dt
        self.dist += abs(self.v_meas) * dt
        self.max_abs_y = max(self.max_abs_y, abs(self.y))

        v_target = max(MIN_SPEED, CRUISE_SPEED * (1.0 - SLOW_PER_RAD * abs(psi)))
        self.v_ref = min(v_target, self.v_ref + ACCEL * dt) if v_target > self.v_ref else v_target

        k_y = WN ** 2 / max(self.v_ref, MIN_SPEED)
        k_psi = 2.0 * ZETA * WN
        w = -(k_y * self.y + k_psi * psi)
        w = max(-OMEGA_LIMIT, min(OMEGA_LIMIT, w))
        self.publish(self.v_ref, w)


def main():
    rclpy.init()
    node = LaneController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish(0.0, 0.0)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
