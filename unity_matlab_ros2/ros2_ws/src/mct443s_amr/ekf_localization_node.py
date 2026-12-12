#!/usr/bin/env python3
"""
MCT443s 6-State Extended Kalman Filter (EKF) ROS2 Localization Node
State vector: x = [x, y, theta, v, omega, b_g]^T
  - Prediction (100 Hz): RK2 midpoint unicycle kinematics
  - Update 1   (100 Hz): /imu/data (sensor_msgs/Imu, gyro Z = omega + b_g)
  - Update 2    (50 Hz): /wheel_encoders (std_msgs/Float64MultiArray) + NIS wheel-slip gating
  - Publishes  (100 Hz): /ekf/odom (nav_msgs/Odometry) & /ekf/gyro_bias (std_msgs/Float64)

Defaults match Car_1.SLDASM CAD URDF (r_wheel = 0.0461 m, b_track = 0.210 m).
Override via --ros-args -p r_wheel:=0.04 -p b_track:=0.28 for Project/robot_params.m.
"""

import math
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64, Float64MultiArray
from nav_msgs.msg import Odometry


def wrap_to_pi(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


class EkfLocalizationNode(Node):
    def __init__(self):
        super().__init__('ekf_localization_node')

        # Configurable robot parameters (default = measured Car_1.SLDASM CAD URDF)
        self.declare_parameter('r_wheel', 0.0461)
        self.declare_parameter('b_track', 0.210)
        self.r_wheel = float(self.get_parameter('r_wheel').value)
        self.b_track = float(self.get_parameter('b_track').value)
        self.dt = 0.01

        # State x = [x, y, theta, v, omega, bg]
        self.x = np.zeros(6, dtype=np.float64)
        self.P = np.diag([
            0.01**2,
            0.01**2,
            math.radians(1.0)**2,
            0.1**2,
            math.radians(5.0)**2,
            math.radians(2.0)**2,
        ])
        self.I6 = np.eye(6)

        # Noise standard deviations (MPU-6050 + CPR=1980 encoders)
        self.sigma_a = 1.2
        self.sigma_alpha = 2.0
        self.sigma_bg_rw = math.radians(0.003)
        self.sigma_pos_q = 1e-4
        self.sigma_th_q = math.radians(0.01)

        self.sigma_gyro = math.radians(0.04)
        self.sigma_v_enc = 0.015
        self.sigma_w_enc = 0.050

        self.last_imu_time = None

        self.create_subscription(Imu, '/imu/data', self.on_imu, 20)
        self.create_subscription(Float64MultiArray, '/wheel_encoders', self.on_encoders, 20)
        self.odom_pub = self.create_publisher(Odometry, '/ekf/odom', 20)
        self.bias_pub = self.create_publisher(Float64, '/ekf/gyro_bias', 10)

        self.get_logger().info(
            f'6-State EKF Node ready (r={self.r_wheel:.4f} m, B={self.b_track:.3f} m) -> /ekf/odom'
        )

    def predict(self, dt: float, w_gyro: float = None):
        th, v, w = self.x[2], self.x[3], self.x[4]
        w_step = 0.5 * (w + w_gyro) if w_gyro is not None else w
        th_mid = th + 0.5 * w_step * dt
        c_m = math.cos(th_mid)
        s_m = math.sin(th_mid)

        self.x[0] += v * c_m * dt
        self.x[1] += v * s_m * dt
        self.x[2] = wrap_to_pi(th + w_step * dt)

        F = np.eye(6)
        F[0, 2] = -v * s_m * dt
        F[0, 3] = c_m * dt
        F[0, 4] = -0.5 * v * s_m * dt * dt
        F[1, 2] = v * c_m * dt
        F[1, 3] = s_m * dt
        F[1, 4] = 0.5 * v * c_m * dt * dt
        F[2, 4] = dt

        G = np.array([
            [0.5 * c_m * dt * dt, 0.0,            0.0],
            [0.5 * s_m * dt * dt, 0.0,            0.0],
            [0.0,                 0.5 * dt * dt,  0.0],
            [dt,                  0.0,            0.0],
            [0.0,                 dt,             0.0],
            [0.0,                 0.0,            math.sqrt(dt)],
        ])
        Qc = np.diag([self.sigma_a**2, self.sigma_alpha**2, self.sigma_bg_rw**2])
        Q_reg = np.diag([self.sigma_pos_q**2, self.sigma_pos_q**2, self.sigma_th_q**2, 0.0, 0.0, 0.0])
        self.P = F @ self.P @ F.T + G @ Qc @ G.T + Q_reg

    def reset_filter(self):
        self.x = np.zeros(6, dtype=np.float64)
        self.P = np.diag([
            0.01**2,
            0.01**2,
            math.radians(1.0)**2,
            0.1**2,
            math.radians(5.0)**2,
            math.radians(2.0)**2,
        ])

    def on_imu(self, msg: Imu):
        now = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.last_imu_time is not None and now < self.last_imu_time - 0.1:
            self.reset_filter()
            self.get_logger().info('Detected simulation time restart -> EKF reset to origin')
            dt = self.dt
        elif self.last_imu_time is None or now <= self.last_imu_time:
            dt = self.dt
        else:
            dt = max(1e-4, min(0.1, now - self.last_imu_time))
        self.last_imu_time = now

        gyro_z = msg.angular_velocity.z
        w_gyro = gyro_z - self.x[5]
        self.predict(dt, w_gyro)

        H = np.array([[0.0, 0.0, 0.0, 0.0, 1.0, 1.0]])
        R = np.array([[self.sigma_gyro**2]])
        y = np.array([gyro_z - (self.x[4] + self.x[5])])
        S = H @ self.P @ H.T + R
        K = (self.P @ H.T) @ np.linalg.inv(S)
        if abs(w_gyro) > 0.08:
            K[5, 0] = 0.0

        self.x = self.x + (K @ y).ravel()
        self.x[2] = wrap_to_pi(self.x[2])
        IKH = self.I6 - K @ H
        self.P = IKH @ self.P @ IKH.T + K @ R @ K.T
        self.P = 0.5 * (self.P + self.P.T)

        self.publish_odom(msg.header.stamp)

    def on_encoders(self, msg: Float64MultiArray):
        if len(msg.data) < 4:
            return
        rpm_l = msg.data[2]
        rpm_r = msg.data[3]

        v_l = rpm_l * (2.0 * math.pi / 60.0) * self.r_wheel
        v_r = rpm_r * (2.0 * math.pi / 60.0) * self.r_wheel
        v_enc = 0.5 * (v_r + v_l)
        w_enc = (v_r - v_l) / self.b_track

        H = np.array([
            [0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
        ])
        y = np.array([v_enc - self.x[3], w_enc - self.x[4]])

        # Turn-slip gate: 4WD wheels scrub during turns, so only update yaw bias on straight motion
        r_w_eff = self.sigma_w_enc**2
        nis_w = (y[1]**2) / (self.P[4, 4] + r_w_eff)
        if abs(self.x[4]) > 0.04 or abs(w_enc) > 0.04 or nis_w > 3.0:
            r_w_eff = 100.0
        R = np.diag([self.sigma_v_enc**2, r_w_eff])

        S = H @ self.P @ H.T + R
        K = (self.P @ H.T) @ np.linalg.inv(S)
        if r_w_eff > 1.0:
            K[5, :] = 0.0

        self.x = self.x + (K @ y).ravel()
        self.x[2] = wrap_to_pi(self.x[2])
        IKH = self.I6 - K @ H
        self.P = IKH @ self.P @ IKH.T + K @ R @ K.T
        self.P = 0.5 * (self.P + self.P.T)

    def publish_odom(self, stamp):
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'

        odom.pose.pose.position.x = float(self.x[0])
        odom.pose.pose.position.y = float(self.x[1])
        odom.pose.pose.orientation.z = math.sin(0.5 * self.x[2])
        odom.pose.pose.orientation.w = math.cos(0.5 * self.x[2])

        odom.twist.twist.linear.x = float(self.x[3])
        odom.twist.twist.angular.z = float(self.x[4])

        odom.pose.covariance[0] = float(self.P[0, 0])
        odom.pose.covariance[7] = float(self.P[1, 1])
        odom.pose.covariance[35] = float(self.P[2, 2])
        odom.twist.covariance[0] = float(self.P[3, 3])
        odom.twist.covariance[35] = float(self.P[4, 4])

        self.odom_pub.publish(odom)
        b_msg = Float64()
        b_msg.data = float(math.degrees(self.x[5]))
        self.bias_pub.publish(b_msg)


def main(args=None):
    rclpy.init(args=args)
    node = EkfLocalizationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
