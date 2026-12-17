#!/usr/bin/env python3
"""
End-to-End Automated Verification of Native Windows ROS2 Humble + Unity Bridge + MCT443s Nodes.
Tests real ROS2 DDS pub/sub across:
  - ros_tcp_endpoint.TcpServer binding cleanly on 0.0.0.0:10050
  - EkfLocalizationNode (/imu/data + /wheel_encoders -> /ekf/odom, /ekf/gyro_bias)
  - ObstacleAvoidanceNode (/ultrasonic/range -> /avoidance/lane, /avoidance/steer_cmd)
  - MotionControllerNode (/ekf/odom + /avoidance/* -> /cmd_vel)
  - OpenCV LaneDetectionNode import check
"""

import math
import socket
import sys
import time
import threading

sys.path.insert(0, 'src/ROS-TCP-Endpoint')
sys.path.insert(0, 'src/mct443s_amr')

import cv2
import numpy as np
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import Imu, Range
from std_msgs.msg import Float64, Float64MultiArray, Int32
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist

from ros_tcp_endpoint import TcpServer
from ekf_localization_node import EkfLocalizationNode
from obstacle_avoidance_node import ObstacleAvoidanceNode
from motion_controller_node import MotionControllerNode
from lane_detection_node import LaneDetectionNode


class VerificationHarness(Node):
    def __init__(self):
        super().__init__('verification_harness')
        self.imu_pub = self.create_publisher(Imu, '/imu/data', 20)
        self.enc_pub = self.create_publisher(Float64MultiArray, '/wheel_encoders', 20)
        self.us_pub = self.create_publisher(Range, '/ultrasonic/range', 10)

        self.last_odom = None
        self.last_bias = None
        self.last_lane = None
        self.last_cmd = None

        self.create_subscription(Odometry, '/ekf/odom', self._on_odom, 20)
        self.create_subscription(Float64, '/ekf/gyro_bias', self._on_bias, 10)
        self.create_subscription(Int32, '/avoidance/lane', self._on_lane, 10)
        self.create_subscription(Twist, '/cmd_vel', self._on_cmd, 20)

    def _on_odom(self, m): self.last_odom = m
    def _on_bias(self, m): self.last_bias = m.data
    def _on_lane(self, m): self.last_lane = m.data
    def _on_cmd(self, m): self.last_cmd = m


def main():
    print('=== 1. Imports verified: rclpy, cv2', cv2.__version__, 'numpy', np.__version__, '===')
    rclpy.init()

    # Check TcpServer on port 10050 (avoids Grafana on port 10000)
    tcp_server = TcpServer('UnityEndpointTest', tcp_ip='127.0.0.1', tcp_port=10050)
    tcp_server.start()
    time.sleep(0.3)

    # Probe port 10050 is listening
    with socket.create_connection(('127.0.0.1', 10050), timeout=2.0) as s:
        print('=== 2. Unity ROS-TCP-Endpoint bound & accepting TCP on 127.0.0.1:10050! ===')

    ekf = EkfLocalizationNode()
    avoid = ObstacleAvoidanceNode()
    ctrl = MotionControllerNode()
    lane = LaneDetectionNode()
    harness = VerificationHarness()

    executor = MultiThreadedExecutor()
    for n in (ekf, avoid, ctrl, lane, harness):
        executor.add_node(n)

    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    time.sleep(0.3)

    # Drive 100 steps (1.0 s simulated @ 100 Hz): straight at 0.40 m/s with 1.0 deg/s gyro bias
    r = ekf.r_wheel
    rpm_true = (0.40 / r) * (60.0 / (2.0 * math.pi))
    for k in range(100):
        t = k * 0.01
        imu = Imu()
        imu.header.stamp.sec = int(t)
        imu.header.stamp.nanosec = int((t - int(t)) * 1e9)
        imu.angular_velocity.z = math.radians(1.0)  # Pure 1.0 deg/s bias, 0 true turn rate
        harness.imu_pub.publish(imu)

        if k % 2 == 0:
            enc = Float64MultiArray()
            enc.data = [float(k * 10), float(k * 10), rpm_true, rpm_true, 0.0, 0.0]
            harness.enc_pub.publish(enc)

        # At step 60, drop ultrasonic range to 0.80 m (<= 0.90 m trigger -> lane should switch 1 -> 2!)
        rng = Range()
        rng.range = 2.50 if k < 60 else 0.80
        harness.us_pub.publish(rng)
        time.sleep(0.01)

    time.sleep(0.3)

    assert harness.last_odom is not None, 'FAIL: No /ekf/odom received!'
    assert harness.last_bias is not None, 'FAIL: No /ekf/gyro_bias received!'
    assert harness.last_lane == 2, f'FAIL: Expected lane=2 after 80 cm trigger, got {harness.last_lane}'
    assert harness.last_cmd is not None and harness.last_cmd.linear.x > 0.1 and harness.last_cmd.angular.z > 0.1, \
        f'FAIL: Expected positive v and left-steering w on /cmd_vel, got {harness.last_cmd}'

    print('=== 3. Live ROS2 DDS Verification PASSED! ===')
    print(f'  /ekf/odom     : x={harness.last_odom.pose.pose.position.x:.3f} m, '
          f'y={harness.last_odom.pose.pose.position.y:.3f} m, '
          f'v={harness.last_odom.twist.twist.linear.x:.3f} m/s')
    print(f'  /ekf/gyro_bias: {harness.last_bias:.3f} deg/s (true = 1.000 deg/s after 1 s)')
    print(f'  /avoidance/lane: {harness.last_lane} (switched Right=1 -> Left=2 on 80 cm obstacle!)')
    print(f'  /cmd_vel      : v={harness.last_cmd.linear.x:.3f} m/s, w={harness.last_cmd.angular.z:.3f} rad/s (steering left!)')

    executor.shutdown()
    tcp_server.destroy_nodes()
    for n in (ekf, avoid, ctrl, lane, harness):
        n.destroy_node()
    rclpy.shutdown()
    print('=== ALL NATIVE WINDOWS ROS2 HUMBLE CHECKS PASSED ===')


if __name__ == '__main__':
    main()
