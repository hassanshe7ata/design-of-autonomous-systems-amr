#!/usr/bin/env python3
"""
MCT443s Obstacle Avoidance State-Machine Node
Direct ROS2 port of State_Flow_R2024b.slx + ultrasonic_R2024b.slx:
  States: RIGHT_LANE -> STEER_LEFT -> LEFT_LANE -> STEER_RIGHT -> RIGHT_LANE
  Subscribes: /ultrasonic/range (sensor_msgs/Range)
  Publishes : /avoidance/lane (Int32: 1=Right, 2=Left)
              /avoidance/steer_cmd (Int32: 0=Hold, 1=SteerLeft, 2=SteerRight)
              /ultrasonic/status (Int32: 0=Clear, 1=Approaching, 2=Triggered)
"""

import math
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Range
from std_msgs.msg import Int32


class ObstacleAvoidanceNode(Node):
    def __init__(self):
        super().__init__('obstacle_avoidance_node')

        self.declare_parameter('threshold_cm', 180.0)
        self.declare_parameter('steer_distance_cm', 30.0)
        self.declare_parameter('lane_switch_hold_sec', 2.0)

        self.threshold_cm = float(self.get_parameter('threshold_cm').value)
        self.steer_cm = float(self.get_parameter('steer_distance_cm').value)
        self.hold_sec = float(self.get_parameter('lane_switch_hold_sec').value)

        self.state = 'RIGHT_LANE'
        self.lane = 1
        self.steer_cmd = 0
        self.state_enter_time = time.monotonic()
        self.last_stamp = None

        self.create_subscription(Range, '/ultrasonic/range', self.on_range, 10)
        self.lane_pub = self.create_publisher(Int32, '/avoidance/lane', 10)
        self.steer_pub = self.create_publisher(Int32, '/avoidance/steer_cmd', 10)
        self.status_pub = self.create_publisher(Int32, '/ultrasonic/status', 10)

        self.get_logger().info(
            f'Obstacle Avoidance Node ready (trigger <= {self.steer_cm:.0f} cm, hold {self.hold_sec:.1f} s)'
        )

    def on_range(self, msg: Range):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        now = time.monotonic()
        if self.last_stamp is not None and stamp < self.last_stamp - 0.1:
            self.state = 'RIGHT_LANE'
            self.lane = 1
            self.steer_cmd = 0
            self.state_enter_time = now
            self.get_logger().info('Detected simulation time restart -> Obstacle Avoidance FSM reset to RIGHT_LANE')
        self.last_stamp = stamp

        dist_cm = float(msg.range) * 100.0 if math.isfinite(msg.range) else -1.0

        # Ultrasonic distanceLogic (from ultrasonic.slx)
        if dist_cm <= 0.0 or dist_cm >= self.threshold_cm:
            status = 0
        elif dist_cm > self.steer_cm:
            status = 1
        else:
            status = 2

        # 4-State Finite State Machine (from State_Flow.slx)
        prev_state = self.state
        if self.state == 'RIGHT_LANE':
            if 0.0 < dist_cm <= self.steer_cm:
                self.state = 'STEER_LEFT'
                self.lane = 2
                self.steer_cmd = 1
                self.state_enter_time = now
        elif self.state == 'STEER_LEFT':
            if (now - self.state_enter_time) >= self.hold_sec:
                self.state = 'LEFT_LANE'
                self.lane = 2
                self.steer_cmd = 0
                self.state_enter_time = now
        elif self.state == 'LEFT_LANE':
            if 0.0 < dist_cm <= self.steer_cm:
                self.state = 'STEER_RIGHT'
                self.lane = 1
                self.steer_cmd = 2
                self.state_enter_time = now
        elif self.state == 'STEER_RIGHT':
            if (now - self.state_enter_time) >= self.hold_sec:
                self.state = 'RIGHT_LANE'
                self.lane = 1
                self.steer_cmd = 0
                self.state_enter_time = now

        if self.state != prev_state:
            self.get_logger().info(
                f'State transition: {prev_state} -> {self.state} (dist={dist_cm:.1f} cm, lane={self.lane})'
            )

        self.lane_pub.publish(Int32(data=self.lane))
        self.steer_pub.publish(Int32(data=self.steer_cmd))
        self.status_pub.publish(Int32(data=status))


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleAvoidanceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
