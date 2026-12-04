#!/usr/bin/env python3
"""State estimator: place for the Kalman filter (not written yet).

Enable with  estimator:=true ; pure pursuit then reads
/amr/lane_error_filtered instead of /amr/lane_error.

State (self.x), straight lane:
    x[0]  d      robot offset from the lane center [m, + left]
    x[1]  theta  robot heading relative to the lane [rad, + CCW]
    x[2]  b      IMU gyro bias [rad/s]

Suggested model:
    d'     = v * sin(theta)
    theta' = gyro_z - b
    b'     = 0

Measurements:
    /amr/lane_pose  (camera, ~30 Hz, stamped at image time)
        theta = -vector.y
        d     = -vector.x * cos(vector.y)   (vector.x = lane center, + left)
        vector.z = tapes used; trust 1 less than 2
    /amr/imu        (100 Hz) angular_velocity.z = gyro_z; orientation yaw is
                    noisy, drifts, and is relative to the start, not the lane
    /amr/diff_drive_base_controller/odom  (50 Hz) twist.linear.x = v

Until predict()/update_*() are written, the lane error passes through
unchanged.  To use the estimate, publish in publish_error() the error of the
lane point one lookahead ahead (formula in lane_detector.py).
"""

import math

from geometry_msgs.msg import Vector3Stamped
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32


class StateEstimator(Node):
    def __init__(self):
        super().__init__('state_estimator')
        self.x = np.zeros(3)          # [d, theta, b]
        self.P = np.eye(3)
        self.v = 0.0
        self.last_imu_t = None
        self.error_pub = self.create_publisher(
            Float32, '/amr/lane_error_filtered', 10)
        self.create_subscription(Float32, '/amr/lane_error', self.publish_error, 10)
        self.create_subscription(Vector3Stamped, '/amr/lane_pose', self.on_lane, 10)
        self.create_subscription(Imu, '/amr/imu', self.on_imu, 10)
        self.create_subscription(
            Odometry, '/amr/diff_drive_base_controller/odom', self.on_odom, 10)
        self.get_logger().info('State estimator: no filter yet, passing through')

    # --- filter (to be written) --------------------------------------------
    def predict(self, dt, v, gyro_z):
        """Propagate self.x and self.P over dt."""

    def update_lane(self, d, theta, tapes):
        """Correct with the camera measurement."""

    def update_imu_yaw(self, yaw):
        """Optional: correct with the IMU heading (mind the drift)."""

    # --- wiring --------------------------------------------------------------
    def on_odom(self, msg: Odometry) -> None:
        self.v = msg.twist.twist.linear.x

    def on_imu(self, msg: Imu) -> None:
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.last_imu_t is not None and t > self.last_imu_t:
            self.predict(t - self.last_imu_t, self.v, msg.angular_velocity.z)
        self.last_imu_t = t
        q = msg.orientation
        self.update_imu_yaw(math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                       1.0 - 2.0 * (q.y * q.y + q.z * q.z)))

    def on_lane(self, msg: Vector3Stamped) -> None:
        lane_y, lane_angle = msg.vector.x, msg.vector.y
        self.update_lane(-lane_y * math.cos(lane_angle), -lane_angle,
                         int(msg.vector.z))

    def publish_error(self, msg: Float32) -> None:
        self.error_pub.publish(msg)


def main():
    rclpy.init()
    node = StateEstimator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
