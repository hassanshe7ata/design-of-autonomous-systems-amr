#!/usr/bin/env python3
"""
MCT443s Camera-Based Black-Tape Lane Detection Node (OpenCV + ROS2)
Subscribes: /camera/image_raw/compressed (sensor_msgs/CompressedImage)
Publishes : /lane/lateral_error (std_msgs/Float64, normalized error in [-1, +1])
"""

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Float64


class LaneDetectionNode(Node):
    def __init__(self):
        super().__init__('lane_detection_node')
        self.declare_parameter('dark_threshold', 70)
        self.dark_thresh = int(self.get_parameter('dark_threshold').value)

        self.create_subscription(CompressedImage, '/camera/image_raw/compressed', self.on_image, 5)
        self.err_pub = self.create_publisher(Float64, '/lane/lateral_error', 10)
        self.get_logger().info('Camera Lane Detection Node ready -> /lane/lateral_error')

    def on_image(self, msg: CompressedImage):
        buf = np.frombuffer(msg.data, dtype=np.uint8)
        frame = cv2.imdecode(buf, cv2.IMREAD_COLOR)
        if frame is None:
            return

        h, w = frame.shape[:2]
        # Bottom 40% ROI looking at the road surface ahead of the robot
        roi = frame[int(h * 0.55):int(h * 0.95), :]
        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
        # Black electrical tape -> dark pixels below threshold; exclude horizontal bars (Start/Finish) & wide shadows
        mask = (gray < self.dark_thresh).astype(np.uint8)
        valid_rows = np.sum(mask, axis=1) < int(w * 0.40)
        if not np.any(valid_rows):
            return
        col_hist = np.sum(mask[valid_rows, :], axis=0)

        mid = w // 2
        left_x = None
        for col in range(mid - 15, 5, -1):
            if col_hist[col] > 5:
                left_x = col
                break
        right_x = None
        for col in range(mid + 15, w - 6):
            if col_hist[col] > 5:
                right_x = col
                break

        if left_x is None or right_x is None:
            return
        span = right_x - left_x
        if span < int(w * 0.22) or span > int(w * 0.85):
            return

        lane_center = 0.5 * (left_x + right_x)
        # Positive error = lane center is to the left of image center (steer left)
        norm_err = float((mid - lane_center) / max(1.0, mid))
        self.err_pub.publish(Float64(data=norm_err))


def main(args=None):
    rclpy.init(args=args)
    node = LaneDetectionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
