#!/usr/bin/env python3
"""Drive the robot with the keyboard (manual tests).

Started by ./drive.sh (simulation, with use_sim_time:=true) and by
./robot.sh drive (real robot), which launch the drivers or the world without
the lane controller and run this node in the same terminal.

Parameter max_speed [m/s] limits the forward/backward command.

Keys (each press changes the command, it is held until changed):
    w / x    faster forward / backward  (steps of 0.1 m/s)
    a / d    turn more left / right     (steps of 0.3 rad/s)
    s, space stop
    q        quit (stops the robot)

Publishes geometry_msgs/TwistStamped on the diff-drive cmd_vel topic at
20 Hz with a live stamp: in the simulation (use_sim_time:=true) a fixed
stamp goes stale and the controller brakes ("Velocity command timed out").
"""

import select
import sys
import termios
import tty

from geometry_msgs.msg import TwistStamped
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

SPEED_STEP = 0.1        # m/s
TURN_STEP = 0.3         # rad/s
MAX_SPEED = 0.65        # m/s default, 16.5 rad/s wheel limit (pure_pursuit_controller.py)
MAX_TURN = 2.0          # rad/s
RATE = 20.0             # Hz

HELP = ('w/x: faster fwd/back   a/d: turn left/right   '
        's or space: stop   q: quit')


class KeyboardDrive(Node):
    def __init__(self):
        super().__init__('keyboard_drive')
        self.max_speed = self.declare_parameter('max_speed', MAX_SPEED).value
        # BEST_EFFORT matches the diff-drive controller subscription.
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.pub = self.create_publisher(
            TwistStamped, '/amr/diff_drive_base_controller/cmd_vel', qos)
        self.speed = 0.0
        self.turn = 0.0

    def key(self, k: str) -> bool:
        """Apply one key; False = quit."""
        if k == 'w':
            self.speed += SPEED_STEP
        elif k == 'x':
            self.speed -= SPEED_STEP
        elif k == 'a':
            self.turn += TURN_STEP
        elif k == 'd':
            self.turn -= TURN_STEP
        elif k in ('s', ' '):
            self.speed = self.turn = 0.0
        elif k in ('q', '\x03'):            # q or Ctrl+C
            return False
        else:
            return True
        self.speed = round(max(-self.max_speed, min(self.max_speed, self.speed)), 2)
        self.turn = round(max(-MAX_TURN, min(MAX_TURN, self.turn)), 2)
        print(f'\rspeed {self.speed:+.2f} m/s   turn {self.turn:+.2f} rad/s   ',
              end='', flush=True)
        return True

    def publish(self):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'odom'
        msg.twist.linear.x = float(self.speed)
        msg.twist.angular.z = float(self.turn)
        self.pub.publish(msg)


def main():
    if not sys.stdin.isatty():
        print('keyboard_drive.py needs a terminal (run it with ros2 run, not in a launch file)')
        return
    rclpy.init()
    node = KeyboardDrive()
    settings = termios.tcgetattr(sys.stdin)
    print(HELP + f'   (max {node.max_speed} m/s)')
    try:
        tty.setcbreak(sys.stdin.fileno())
        running = True
        while running and rclpy.ok():
            ready, _, _ = select.select([sys.stdin], [], [], 1.0 / RATE)
            if ready:
                running = node.key(sys.stdin.read(1).lower())
            rclpy.spin_once(node, timeout_sec=0.0)
            node.publish()
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        node.speed = node.turn = 0.0
        for _ in range(5):                  # make the stop stick
            node.publish()
            rclpy.spin_once(node, timeout_sec=0.05)
        print('\nstopped')
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
