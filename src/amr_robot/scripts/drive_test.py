#!/usr/bin/env python3
"""Manual cmd_vel drive test helper (M1 kinematics).

Publishes geometry_msgs/TwistStamped on the diff-drive cmd_vel topic
with a LIVE sim-time stamp on every message.  Plain `ros2 topic pub`
is not usable for this: a static stamp goes stale immediately and the
controller drops the command ("Velocity command timed out. Braking."),
and single-argument `type: yaml` forms are rejected by the CLI.

Waits until /clock is non-zero (use_sim_time starts at 0) before
timing the run, then always stops cleanly.

Usage (PID must be OFF so it does not fight for cmd_vel):
    ros2 launch amr_robot mission1.launch.py enable_pid:=false
    ros2 run amr_robot drive_test.py --ros-args -p use_sim_time:=true

Optional parameters: duration (s), speed (m/s).
"""

import time

from geometry_msgs.msg import TwistStamped
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy

DEFAULT_DURATION = 6.0
DEFAULT_SPEED = 0.1


class DriveTest(Node):
    def __init__(self):
        super().__init__(
            'drive_test',
            parameter_overrides=[
                Parameter('use_sim_time', Parameter.Type.BOOL, True),
            ],
        )
        self.declare_parameter('duration', DEFAULT_DURATION)
        self.declare_parameter('speed', DEFAULT_SPEED)

        # BEST_EFFORT matches the diff-drive controller subscription.
        qos = QoSProfile(
            depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.pub = self.create_publisher(
            TwistStamped, '/amr/diff_drive_base_controller/cmd_vel', qos)

    def spin_until_clock(self, timeout_s: float = 10.0) -> bool:
        """Pump the node until /clock publishes a non-zero stamp."""
        deadline = time.time() + timeout_s
        while time.time() < deadline:
            if self.get_clock().now().nanoseconds != 0:
                return True
            rclpy.spin_once(self, timeout_sec=0.1)
        return False

    def now(self):
        return self.get_clock().now()

    def publish(self, speed: float) -> None:
        msg = TwistStamped()
        msg.header.stamp = self.now().to_msg()
        msg.header.frame_id = 'odom'
        msg.twist.linear.x = float(speed)
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = DriveTest()
    duration = float(node.get_parameter('duration').value)
    speed = float(node.get_parameter('speed').value)

    if not node.spin_until_clock():
        node.get_logger().error(
            '/clock never became non-zero — is Gazebo running?')
        node.destroy_node()
        rclpy.shutdown()
        return

    t0 = node.now()
    node.get_logger().info(f'driving {duration}s @ {speed} m/s')
    try:
        while (node.now() - t0).nanoseconds < int(duration * 1e9):
            node.publish(speed)
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        # Burst of zero commands so the stop sticks even if we are
        # interrupted mid-run.
        for _ in range(5):
            node.publish(0.0)
            rclpy.spin_once(node, timeout_sec=0.05)
        node.get_logger().info('done, stopped')
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
