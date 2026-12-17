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

Mission 2 (two lanes + obstacles; give the same obstacle distances as the
launch file):
    ros2 run amr_robot evaluate_run.py --ros-args -p mission:=2 -p duration:=30.0
Reports collisions, closest approach, outer tape touches, lane changes
(middle tape crossings), final lane and finish time.
"""

import math
import time

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node

WHEEL_X = (0.14, -0.14)  # front and rear axle in the robot frame [m]
WHEEL_OUTER_Y = 0.136    # wheel outer face [m]
TAPE_INNER_Y = 0.20      # tape inner edge [m]
ROBOT_HALF = (0.186, 0.136)         # footprint half length, half width [m]
OUTER_EDGES = (-0.20, 0.65)         # two-lane road, inner edges of outer tapes
MIDDLE_Y = 0.225                    # two-lane road, middle tape center
START_LINE_X, FINISH_X = -5.0, 5.22     # robot centre: start -5.22 + 10.44 m (rear ends at 5.03)
OBSTACLE_HALF = (0.075, 0.10)       # box half length, half width [m]
OBSTACLE_Y = (0.0, 0.45)            # right lane, left lane


def rectangle(x, y, yaw, half):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * a - s * b, y + s * a + c * b)
            for a, b in ((half[0], half[1]), (half[0], -half[1]),
                         (-half[0], -half[1]), (-half[0], half[1]))]


def gap(p, q):
    """Distance between two convex quadrilaterals, 0 if they overlap."""
    best, apart = math.inf, False
    for a, b in ((p, q), (q, p)):
        for i in range(4):
            (x1, y1), (x2, y2) = a[i], a[(i + 1) % 4]
            nx, ny = y2 - y1, x1 - x2
            own = [nx * x + ny * y for x, y in a]
            other = [nx * x + ny * y for x, y in b]
            apart |= max(own) < min(other) or max(other) < min(own)
            for px, py in b:
                t = max(0.0, min(1.0, ((px - x1) * (x2 - x1) + (py - y1) * (y2 - y1))
                                 / ((x2 - x1) ** 2 + (y2 - y1) ** 2)))
                best = min(best, math.hypot(px - x1 - t * (x2 - x1), py - y1 - t * (y2 - y1)))
    return best if apart else 0.0


def quat_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class EvaluateRun(Node):
    def __init__(self):
        super().__init__('evaluate_run')
        self.declare_parameter('duration', 40.0)
        self.mission = self.declare_parameter('mission', 1).value
        self.obstacles = [
            self.declare_parameter('obstacle1_distance', 4.0).value,
            self.declare_parameter('obstacle2_distance', 8.0).value]
        self.samples = []  # (t, x, y, yaw)
        self.create_subscription(Odometry, '/amr/ground_truth', self.on_gt, 10)

    def on_gt(self, msg):
        p = msg.pose.pose
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.samples.append((t, p.position.x, p.position.y, quat_yaw(p.orientation)))

    def mission2(self):
        """Dictionary of Mission 2 results."""
        s = self.samples
        boxes = [rectangle(START_LINE_X + d + OBSTACLE_HALF[0], y, 0.0, OBSTACLE_HALF)
                 for d, y in zip(self.obstacles, OBSTACLE_Y) if d >= 0]
        closest, touches, touching = math.inf, 0, False
        lane, changes = 0, 0
        for _, x, y, yaw in s:
            robot = rectangle(x, y, yaw, ROBOT_HALF)
            for box in boxes:
                if abs(box[0][0] - x) < 1.0:
                    closest = min(closest, gap(robot, box))
            wheels = [y + wx * math.sin(yaw) + side * math.cos(yaw)
                      for wx in WHEEL_X for side in (WHEEL_OUTER_Y, -WHEEL_OUTER_Y)]
            now = min(wheels) < OUTER_EDGES[0] or max(wheels) > OUTER_EDGES[1]
            touches += now and not touching
            touching = now
            if (y > MIDDLE_Y) != bool(lane):
                lane = 1 - lane
                changes += 1
        moved = [t for t, x, _, _ in s if x - s[0][1] > 0.02]
        finish = next((t for t, x, _, _ in s if x >= FINISH_X), None)
        return {
            'finished': finish is not None,
            'time': finish - moved[0] if finish and moved else math.nan,
            'collision': closest <= 0.0,
            'closest': closest,
            'outer_touches': touches,
            'lane_changes': changes,
            'final_lane': 'left' if lane else 'right',
            'end': s[-1][1:3],
        }

    def report(self):
        s = self.samples
        if s and self.mission == 2:
            r = self.mission2()
            print(f"finished: {r['finished']} (end x, y = {r['end'][0]:.2f}, {r['end'][1]:.2f})")
            print(f"time to x = {FINISH_X}: {r['time']:.2f} s (sim)")
            print(f"collision: {r['collision']}, closest approach {r['closest'] * 100:.1f} cm")
            print(f"outer tape touches: {r['outer_touches']}")
            print(f"lane changes: {r['lane_changes']}, final lane: {r['final_lane']}")
            return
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
