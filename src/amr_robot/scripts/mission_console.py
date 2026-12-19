#!/usr/bin/env python3
"""Mission start console for the real robot (run by ./robot.sh mission1|2).

Shows which inputs are alive, says READY when the lane is found, and
starts the run on Enter by publishing /amr/go (latched); pure pursuit
(wait_for_go:=true) holds the robot still until then.  The robot must stand
still before the start anyway: the IMU measures its gyro bias.

Keys:  Enter  go (also: continue after a hold)
       s, space  hold (stop where it is)
       q  quit: ends robot.sh, the launch and the motors
"""

import math
import select
import sys
import termios
import threading
import time
import tty

from geometry_msgs.msg import Vector3Stamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Float32

FRESH = 1.0          # s: an input counts as alive if seen this recently


class MissionConsole(Node):
    def __init__(self):
        super().__init__('mission_console')
        self.seen = {}                       # name -> monotonic time
        self.tapes = 0
        self.travel = 0.0
        self.obstacle = math.inf
        self.lane_ok = {'raw': False, 'filtered': False}
        self.go = False
        self.started_at = None
        self.go_pub = self.create_publisher(Bool, '/amr/go', QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.publish_go(False)
        self.create_subscription(
            Odometry, '/amr/diff_drive_base_controller/odom', self.on_odom, 10)
        # distance as the controller counts it (along the lane, from go)
        self.create_subscription(Float32, '/amr/progress', self.on_progress, 10)
        self.create_subscription(Imu, '/amr/imu', lambda m: self.mark('imu'), 10)
        self.create_subscription(Vector3Stamped, '/amr/lane_pose', self.on_pose, 10)
        self.create_subscription(Float32, '/amr/lane_error',
                                 lambda m: self.on_error('raw', m), 10)
        self.create_subscription(Float32, '/amr/lane_error_filtered',
                                 lambda m: self.on_error('filtered', m), 10)
        self.create_subscription(Float32, '/amr/obstacle_distance', self.on_obstacle, 10)

    def mark(self, name):
        self.seen[name] = time.monotonic()

    def alive(self, name):
        return time.monotonic() - self.seen.get(name, -1e9) < FRESH

    def on_odom(self, msg):
        self.mark('odom')

    def on_progress(self, msg):
        self.travel = msg.data

    def on_pose(self, msg):
        self.mark('camera')
        self.tapes = int(msg.vector.z)

    def on_error(self, kind, msg):
        self.mark(kind)
        self.lane_ok[kind] = math.isfinite(msg.data)

    def on_obstacle(self, msg):
        self.mark('ultrasonic')
        self.obstacle = msg.data

    def ready(self):
        # the controller follows the filtered error when the filter runs
        kind = 'filtered' if self.alive('filtered') else 'raw'
        return self.alive('odom') and self.alive(kind) and self.lane_ok[kind]

    def publish_go(self, go):
        self.go = go
        self.go_pub.publish(Bool(data=go))

    def status(self):
        def mark(name):
            return f'{name} {"ok" if self.alive(name) else "--"}'
        parts = [mark('odom'), mark('imu'), mark('camera') + f' ({self.tapes} tapes)']
        if self.alive('ultrasonic'):
            parts.append(f'obstacle {self.obstacle:.2f} m')
        if self.go:
            state = f'RUNNING {self.travel:5.2f} m {time.monotonic() - self.started_at:5.1f} s'
        elif self.ready():
            state = 'READY: Enter = go'
        else:
            state = 'waiting'
        return f'\r{state:<34} | ' + '  '.join(parts) + '   '

    def key(self, k):
        """Apply one key; False = quit."""
        if k in ('\n', '\r') and not self.go:
            if not self.ready():
                print('\nnot ready: lane or odometry missing (go anyway: g)')
                return True
            self.start()
        elif k == 'g' and not self.go:
            self.start()
        elif k in ('s', ' ') and self.go:
            self.publish_go(False)
            print('\nhold (Enter = continue)')
        elif k in ('q', '\x03'):
            return False
        return True

    def start(self):
        if self.started_at is None:
            self.started_at = time.monotonic()
        self.publish_go(True)
        print('\nGO')


def main():
    if not sys.stdin.isatty():
        print('mission_console.py needs a terminal')
        return
    rclpy.init()
    node = MissionConsole()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    settings = termios.tcgetattr(sys.stdin)
    print(__doc__.split('Keys:')[1].rstrip())
    try:
        tty.setcbreak(sys.stdin.fileno())
        running = True
        last_print = 0.0
        while running and rclpy.ok():
            ready, _, _ = select.select([sys.stdin], [], [], 0.05)
            if ready:
                running = node.key(sys.stdin.read(1).lower())
            if time.monotonic() - last_print > 0.2:
                print(node.status(), end='', flush=True)
                last_print = time.monotonic()
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        node.publish_go(False)
        time.sleep(0.1)
        print('\nquit')
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
