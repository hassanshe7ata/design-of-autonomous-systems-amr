#!/usr/bin/env python3
"""Run evaluation from simulator ground truth (for the report).

Listens to /amr/ground_truth (true robot pose from Gazebo) for
`duration` seconds of wall time and prints:
  - max |lateral offset| from the lane center (y = 0)
  - tape-touch events: a wheel's outer edge crossing a tape inner edge
    (wheel outer faces at +-0.136 m from the robot center, tape inner
    edges at +-0.20 m) -> the penalty rule in the project description
  - drive time (sim time from first motion to stop)

Usage (start it together with the launch file):
    ros2 run amr_robot evaluate_run.py --ros-args -p duration:=40.0
"""

import math
import time

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node

WHEEL_X = (0.14, -0.14)  # front and rear axle in the robot frame [m]
WHEEL_OUTER_Y = 0.136    # wheel outer face [m]
TAPE_INNER_Y = 0.20      # tape inner edge [m]


def quat_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class EvaluateRun(Node):
    def __init__(self):
        super().__init__('evaluate_run')
        self.declare_parameter('duration', 40.0)
        self.samples = []  # (t, x, y, yaw)
        self.create_subscription(Odometry, '/amr/ground_truth', self.on_gt, 10)

    def on_gt(self, msg):
        p = msg.pose.pose
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.samples.append((t, p.position.x, p.position.y, quat_yaw(p.orientation)))

    def report(self):
        s = self.samples
        if not s:
            print('No ground truth received (is the simulation running?)')
            return
        touches, touching, max_y = 0, False, 0.0
        for _, _, y, yaw in s:
            max_y = max(max_y, abs(y))
            worst = max(abs(y + wx * math.sin(yaw) + side * math.cos(yaw))
                        for wx in WHEEL_X for side in (WHEEL_OUTER_Y, -WHEEL_OUTER_Y))
            now = worst > TAPE_INNER_Y
            touches += now and not touching
            touching = now
        x0 = s[0][1]
        t_move = next((t for t, x, _, _ in s if x - x0 > 0.02), None)
        t_stop = next((s[i][0] for i in range(len(s) - 1, 0, -1)
                       if abs(s[i][1] - s[i - 1][1]) > 1e-4), None)
        print(f'start (x, y, yaw) = ({s[0][1]:.2f}, {s[0][2]:.3f}, {s[0][3]:.3f})')
        print(f'end   (x, y, yaw) = ({s[-1][1]:.2f}, {s[-1][2]:.3f}, {s[-1][3]:.3f})')
        print(f'distance along lane: {s[-1][1] - x0:.2f} m')
        print(f'max |lateral offset|: {max_y * 100:.1f} cm')
        print(f'tape-touch events: {touches}')
        t_first = next((t for t, x, _, _ in s if x - s[0][1] > 0.02), None)
        # recovery: where the robot gets and stays within 3 cm of the center
        outside = [i for i, p in enumerate(s) if abs(p[2]) > 0.03]
        if not outside:
            print('within 3 cm of center for the whole run')
        elif outside[-1] < len(s) - 1:
            took = s[outside[-1]][0] - t_first if t_first else float('nan')
            print(f'settled within 3 cm after {s[outside[-1]][1] - x0:.2f} m, {took:.2f} s')
        else:
            print('never settled within 3 cm')
        y0 = s[0][2]
        if abs(y0) > 0.01:
            over = max(0.0, max(-p[2] * math.copysign(1.0, y0) for p in s))
            print(f'overshoot past center: {over * 100:.1f} cm')
        if t_move is not None and t_stop is not None:
            print(f'drive time: {t_stop - t_move:.2f} s (sim)')


def main():
    rclpy.init()
    node = EvaluateRun()
    end = time.monotonic() + node.get_parameter('duration').value
    try:
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    node.report()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
