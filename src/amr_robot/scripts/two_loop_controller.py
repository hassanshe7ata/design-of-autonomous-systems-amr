#!/usr/bin/env python3
"""Two-loop (cascade) lane controller: lateral PID -> heading PID.

Subscribes:
    /amr/lane_error  std_msgs/Float32  (-1..1, >0 = lane RIGHT of image
                                        centre, NaN = lane lost)
    /amr/imu         sensor_msgs/Imu   (yaw and yaw rate)
Publishes:
    /amr/diff_drive_base_controller/cmd_vel  geometry_msgs/TwistStamped

Outer loop (lateral shift):  theta_ref = -(KP_Y * e + KI_Y * integral(e))
    The IMU yaw is zero at start-up, which is only the lane direction if
    the robot was placed perfectly straight.  The integral term learns
    the lane direction in the IMU frame (e -> 0 only when theta_ref
    equals it).
Inner loop (heading theta):  omega = KP_TH * (theta_ref - theta) - KD_TH * yaw_rate
    The D term uses the gyro directly, so there is no numerical derivative.
"""

import math
import time

from geometry_msgs.msg import TwistStamped
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32

# outer (lateral) loop
KP_Y = 0.6              # rad of heading per unit lane error
KI_Y = 0.6              # rad/s per unit lane error
THETA_LIMIT = 0.5       # rad, clamp on theta_ref
# inner (heading) loop
KP_TH = 5.0             # 1/s
KD_TH = 0.2             # -
STEER_LIMIT = 1.0       # rad/s

FORWARD_SPEED = 0.9634  # m/s, same as the other controllers
SLOWDOWN = 0.5
WARMUP_TIME = 1.0       # s
CONTROL_RATE = 50.0     # Hz
STALE_TIMEOUT = 0.5     # s


def clamp(x, limit):
    return max(-limit, min(limit, x))


class TwoLoopController(Node):
    def __init__(self):
        super().__init__('two_loop_controller')
        self.error = 0.0
        self.error_time = None
        self.theta = None
        self.rate = 0.0
        self.integral = 0.0     # already scaled by KI_Y [rad]
        self.prev_time = None
        self.start_time = time.monotonic()
        self.create_subscription(Float32, '/amr/lane_error', self.on_error, 10)
        self.create_subscription(Imu, '/amr/imu', self.on_imu, 50)
        self.cmd_pub = self.create_publisher(
            TwistStamped, '/amr/diff_drive_base_controller/cmd_vel', 10)
        self.create_timer(1.0 / CONTROL_RATE, self.on_timer)
        self.get_logger().info(
            f'Two-loop controller started (Kp_y={KP_Y}, Ki_y={KI_Y}, '
            f'Kp_th={KP_TH}, Kd_th={KD_TH})')

    def on_error(self, msg: Float32) -> None:
        self.error = float(msg.data)
        self.error_time = time.monotonic()

    def on_imu(self, msg: Imu) -> None:
        q = msg.orientation
        self.theta = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.rate = msg.angular_velocity.z

    def on_timer(self) -> None:
        now = time.monotonic()
        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = 'chassis'

        ready = (now - self.start_time >= WARMUP_TIME
                 and self.theta is not None
                 and self.error_time is not None
                 and now - self.error_time <= STALE_TIMEOUT
                 and math.isfinite(self.error))
        if not ready:
            # Keep the integral: it holds the learned lane direction.
            self.prev_time = None
            self.cmd_pub.publish(cmd)
            return

        dt = 1.0 / CONTROL_RATE
        if self.prev_time is not None:
            dt = min(now - self.prev_time, 2.0 / CONTROL_RATE)
        self.prev_time = now

        # outer loop: lateral shift -> heading reference
        self.integral = clamp(self.integral + KI_Y * self.error * dt, THETA_LIMIT)
        theta_ref = clamp(-(KP_Y * self.error + self.integral), THETA_LIMIT)

        # inner loop: heading -> yaw rate
        err = math.atan2(math.sin(theta_ref - self.theta),
                         math.cos(theta_ref - self.theta))
        omega = clamp(KP_TH * err - KD_TH * self.rate, STEER_LIMIT)

        cmd.twist.linear.x = float(max(0.0, FORWARD_SPEED * (1.0 - SLOWDOWN * abs(self.error))))
        cmd.twist.angular.z = float(omega)
        self.cmd_pub.publish(cmd)


def main():
    rclpy.init()
    node = TwoLoopController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
