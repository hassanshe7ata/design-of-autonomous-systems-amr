#!/usr/bin/env python3
"""
MCT443s Pure Pursuit / PID Lane-Following & Lane-Switching Motion Controller
Direct ROS2 port of Lane_Controller from Full_AMR_Simulation.slx (Project/line_controller.m).
  Subscribes: /ekf/odom (nav_msgs/Odometry)
              /avoidance/lane (std_msgs/Int32: 1=Right y=0.0m, 2=Left y=+0.40m)
              /avoidance/steer_cmd (std_msgs/Int32)
  Publishes : /cmd_vel (geometry_msgs/Twist) at 50 Hz
"""

import math
import time
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64, Int32
from geometry_msgs.msg import Twist


def wrap_to_pi(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


class MotionControllerNode(Node):
    def __init__(self):
        super().__init__('motion_controller_node')

        self.declare_parameter('road_length_m', 9.770)
        self.declare_parameter('v_ref', 0.93)
        self.declare_parameter('lookahead_m', 0.45)
        self.declare_parameter('w_max', 10.5)

        self.L_road = float(self.get_parameter('road_length_m').value)
        self.v_ref = float(self.get_parameter('v_ref').value)
        self.Ld = float(self.get_parameter('lookahead_m').value)
        self.w_max = float(self.get_parameter('w_max').value)

        self.dt_ctrl = 0.02
        self.a_acc = 4.00
        self.a_dec = 4.00
        self.k_stop = 7.50
        self.stop_tol = 0.015

        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.v = 0.0
        self.w = 0.0
        self.have_odom = False

        self.lane = 1
        self.steer_cmd = 0
        self.lane_err = 0.0
        self.last_lane_err_t = -10.0
        self.prev_vcmd = 0.0
        self.goal_reached = False

        self.create_subscription(Odometry, '/ekf/odom', self.on_odom, 20)
        self.create_subscription(Int32, '/avoidance/lane', self.on_lane, 10)
        self.create_subscription(Int32, '/avoidance/steer_cmd', self.on_steer, 10)
        self.create_subscription(Float64, '/lane/lateral_error', self.on_lane_err, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 20)

        self.create_timer(self.dt_ctrl, self.control_loop)
        self.get_logger().info('Pure Pursuit Motion Controller ready (50 Hz) -> /cmd_vel')

    def on_odom(self, msg: Odometry):
        new_x = msg.pose.pose.position.x
        if new_x < 0.05 and self.x > 0.5:
            self.prev_vcmd = 0.0
            self.goal_reached = False
            self.lane_err = 0.0
            self.last_lane_err_t = -10.0
        self.x = new_x
        self.y = msg.pose.pose.position.y
        qz = msg.pose.pose.orientation.z
        qw = msg.pose.pose.orientation.w
        self.theta = 2.0 * math.atan2(qz, qw)
        self.v = msg.twist.twist.linear.x
        self.w = msg.twist.twist.angular.z
        self.have_odom = True

    def on_lane(self, msg: Int32):
        self.lane = int(msg.data)

    def on_steer(self, msg: Int32):
        self.steer_cmd = int(msg.data)

    def on_lane_err(self, msg: Float64):
        val = float(msg.data)
        if math.isfinite(val):
            self.lane_err = val
            self.last_lane_err_t = time.monotonic()

    def control_loop(self):
        twist = Twist()
        if not self.have_odom:
            return

        y_ref = 0.40 if (self.lane >= 2 or self.steer_cmd == 1) else 0.00
        # Gentle camera centering trim strictly when centered straight in-lane
        if self.steer_cmd == 0 and abs(self.w) < 0.05 and abs(self.y - y_ref) < 0.06 and (time.monotonic() - self.last_lane_err_t) <= 0.4 and abs(self.lane_err) < 0.35:
            y_ref += max(-0.025, min(0.025, 0.15 * self.lane_err))
        togo = self.L_road - self.x

        if togo <= self.stop_tol:
            v_tgt = 0.0
            if not self.goal_reached:
                self.goal_reached = True
                self.get_logger().info(f'Goal reached at x={self.x:.3f} m, y={self.y:.3f} m!')
        else:
            v_tgt = min(self.v_ref, math.sqrt(2.0 * self.a_dec * max(togo, 0.0)), self.k_stop * togo)

        v_cmd = max(0.0, min(v_tgt, self.prev_vcmd + self.a_acc * self.dt_ctrl))
        self.prev_vcmd = v_cmd

        e_raw = y_ref - self.y
        ae = abs(e_raw)
        l_damp = 0.21 * (1.0 - ae / 0.25) if ae < 0.25 else 0.0
        y_pred = self.y + l_damp * math.sin(self.theta)
        e_pred = y_ref - y_pred
        ld_eff = max(0.12, min(self.Ld, self.Ld - 1.30 * ae))
        max_th = 0.92 if ae > 0.20 else 0.78
        des_th = max(-max_th, min(max_th, math.atan2(e_pred, ld_eff)))
        alpha = wrap_to_pi(des_th - self.theta)

        w_cmd = (11.5 * alpha) if v_cmd > 0.0 else 0.0
        w_cmd = max(-self.w_max, min(self.w_max, w_cmd))

        twist.linear.x = float(v_cmd)
        twist.angular.z = float(w_cmd)
        self.cmd_pub.publish(twist)


def main(args=None):
    rclpy.init(args=args)
    node = MotionControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
