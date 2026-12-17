#!/usr/bin/env python3
"""Supervisor: collects the robot data for a UI (works in sim and on the robot).

Subscribes (only existing topics, nothing new is computed):
    /amr/lane_error_filtered                Kalman-filtered lateral error, -1..1 (NaN = lost)
    /amr/lane_pose                          camera lane pose (lateral, angle, tapes seen)
    /amr/state                              filtered heading state (d, theta, gyro bias)
    /amr/diff_drive_base_controller/odom    pose from the start of the run (dead reckoning)
    /amr/camera                             camera image

Publishes (for rosbridge -> UI):
    /amr/supervisor/data     std_msgs/String, one JSON object at `rate` Hz
    /amr/supervisor/camera   sensor_msgs/CompressedImage, small JPEG at `camera_rate` Hz

The odometry pose is relative to the start and drifts: it is for display only,
the controller works in the lane frame.  The raw IMU is deliberately not sent.
"""

import json
import math

import cv2
import numpy as np
from geometry_msgs.msg import Vector3Stamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import Float32, String

STALE = 1.0     # s: a signal older than this is sent as null


def num(value):
    """JSON has no NaN: send null instead."""
    return float(value) if math.isfinite(value) else None


class Supervisor(Node):
    def __init__(self):
        super().__init__('supervisor')
        p = self.declare_parameter
        rate = p('rate', 10.0).value
        self.camera_period = 1.0 / p('camera_rate', 5.0).value
        self.width = p('camera_width', 320).value
        self.quality = p('jpeg_quality', 60).value
        self.last_camera = -1e9
        self.values = {}                        # name -> (time, value)

        self.create_subscription(Float32, '/amr/lane_error_filtered',
                                 lambda m: self.keep('lane_error_filtered', num(m.data)), 10)
        self.create_subscription(Vector3Stamped, '/amr/lane_pose', self.on_lane, 10)
        self.create_subscription(Vector3Stamped, '/amr/state', self.on_state, 10)
        self.create_subscription(
            Odometry, '/amr/diff_drive_base_controller/odom', self.on_odom, 10)
        self.create_subscription(Image, '/amr/camera', self.on_image, QoSProfile(
            depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.data_pub = self.create_publisher(String, '/amr/supervisor/data', 10)
        self.camera_pub = self.create_publisher(
            CompressedImage, '/amr/supervisor/camera', 1)
        self.create_timer(1.0 / rate, self.publish_data)
        self.get_logger().info('supervisor started')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def keep(self, name, value):
        self.values[name] = (self.now(), value)

    def on_lane(self, msg):
        self.keep('lane_pose', {'lateral': num(msg.vector.x),
                                'angle': num(msg.vector.y),
                                'tapes': int(msg.vector.z)})

    def on_state(self, msg):
        self.keep('filtered_imu', {'d': num(msg.vector.x),
                                   'theta': num(msg.vector.y),
                                   'gyro_bias': num(msg.vector.z)})

    def on_odom(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.keep('odom', {'x': num(msg.pose.pose.position.x),
                           'y': num(msg.pose.pose.position.y),
                           'yaw': num(yaw),
                           'speed': num(msg.twist.twist.linear.x)})

    def publish_data(self):
        now = self.now()
        out = {'t': round(now, 2)}
        for name in ('lane_error_filtered', 'lane_pose', 'filtered_imu', 'odom'):
            stamp, value = self.values.get(name, (-1e9, None))
            out[name] = value if now - stamp < STALE else None
        self.data_pub.publish(String(data=json.dumps(out)))

    def on_image(self, msg):
        now = self.now()
        if now - self.last_camera < self.camera_period:
            return
        self.last_camera = now
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, -1)
        if msg.encoding == 'rgb8':
            img = img[:, :, ::-1]
        height = msg.height * self.width // msg.width
        img = cv2.resize(np.ascontiguousarray(img), (self.width, height))
        ok, jpeg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
        if ok:
            out = CompressedImage()
            out.header = msg.header
            out.format = 'jpeg'
            out.data = jpeg.tobytes()
            self.camera_pub.publish(out)


def main():
    rclpy.init()
    node = Supervisor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
