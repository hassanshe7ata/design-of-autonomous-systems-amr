#!/usr/bin/env python3
"""Lane detector: camera image -> lateral lane error (M2 perception).

Subscribes:
    /amr/camera      sensor_msgs/Image  (rgb8, 640x480, 30 Hz)
Publishes:
    /amr/lane_error  std_msgs/Float32   (normalized, see below)
    /amr/camera_debug sensor_msgs/Image (annotated copy for tuning)

Error convention (normalized to [-1, 1] by half image width):
    error < 0  -> lane center is LEFT  of the image center
                  (robot is too far RIGHT of the lane)  -> steer left
    error > 0  -> lane center is RIGHT of the image center
                  (robot is too far LEFT of the lane)   -> steer right
    error = 0  -> robot centered in the lane

Algorithm:
    1. Crop the ROI = lower 60 % of the image (the floor area).  Wide
       enough that BOTH tapes stay inside the ROI even when the robot
       starts ~15 cm off center (the far tape then sits higher in the
       frame).
    2. Black-tape mask: max(R, G, B) < threshold.  The floor is dark
       red (bright), the tape is black, so a simple brightness test works.
    3. Per-column dark-pixel counts -> keep columns with enough hits
       (drops speckle noise) -> split the remaining column indices at
       the LARGEST GAP (the empty strip between the two tapes).  This
       does NOT assume one line on each side of the image center, so it
       still works when the robot is spawned off-center.
    4. lane_center = (left_x + right_x) / 2
       error = (lane_center - cx) / cx
    5. If we cannot find two well-separated groups the last valid
       error is held for a few frames (INVALID_HOLD_FRAMES); after
       that the lane is declared LOST and NaN is published so the PID
       stops.
"""

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32

# Dark pixels a column must contain to count as "tape" (ROI is
# ~192 px tall; a 5 cm tape crossing it at a shallow angle still
# leaves dozens of hits per column).
MIN_DARK_PER_COLUMN = 8
# Minimum columns in a group for that group to count as a tape line
MIN_GROUP_COLUMNS = 4
# Tape is black: max channel below this counts as tape
BRIGHTNESS_THRESHOLD = 60
# Fraction of the image height used as region of interest (floor).
# 0.40 -> ROI covers the lower 60 % so the far tape remains visible
# when the robot is spawned up to ~15 cm off the lane center.
ROI_TOP_FRACTION = 0.40
# Consecutive invalid frames bridged by the last good error before we
# declare the lane LOST (publish NaN -> PID stops).  ~5 frames at 30 Hz
# ≈ 0.17 s, enough to absorb single-frame flicker but short enough to
# stop promptly at the end of the lane or if the robot leaves the floor.
INVALID_HOLD_FRAMES = 5


class LaneDetector(Node):
    def __init__(self):
        super().__init__('lane_detector')

        self.last_error = 0.0
        self.invalid_count = 0
        self.debug_enabled = True

        self.create_subscription(Image, '/amr/camera', self.on_image, 10)
        self.error_pub = self.create_publisher(Float32, '/amr/lane_error', 10)
        self.debug_pub = self.create_publisher(Image, '/amr/camera_debug', 10)

        self.get_logger().info('Lane detector started (waiting for images)')

    def on_image(self, msg: Image) -> None:
        # --- decode ------------------------------------------------------
        if msg.encoding not in ('rgb8', 'bgr8'):
            self.get_logger().warn(f'unexpected encoding {msg.encoding}',
                                   throttle_duration_sec=5.0)
            return
        img = np.frombuffer(msg.data, dtype=np.uint8).reshape(
            msg.height, msg.width, 3)
        if msg.encoding == 'rgb8':
            # OpenCV convention is BGR; flip once here so debug images work
            img = img[:, :, ::-1]

        h, w = img.shape[:2]
        cx = w / 2.0
        roi = img[int(h * ROI_TOP_FRACTION):, :, :]

        # --- black tape mask --------------------------------------------
        # max over channels: floor (dark red) is bright, tape is near 0
        mask = roi.max(axis=2) < BRIGHTNESS_THRESHOLD

        # Per-column hit counts; keep only columns with real support.
        col_counts = mask.sum(axis=0)
        cols = np.nonzero(col_counts >= MIN_DARK_PER_COLUMN)[0]

        # Split the supported columns at the LARGEST GAP -> two groups
        # (left tape / right tape).  Works even when both lines sit on
        # the same side of the image center (robot spawned off-center).
        left_x = right_x = None
        if cols.size >= 2 * MIN_GROUP_COLUMNS:
            gaps = np.diff(cols)
            split = int(np.argmax(gaps))
            left_cols = cols[:split + 1]
            right_cols = cols[split + 1:]
            # Prefer the largest gap that still leaves two real groups;
            # if the biggest gap is tiny the "lines" are one blob.
            if (gaps[split] >= 3
                    and left_cols.size >= MIN_GROUP_COLUMNS
                    and right_cols.size >= MIN_GROUP_COLUMNS):
                # Weight each column by its dark-pixel count (median of
                # the column indices is fine; use mean of the group for
                # a stable center).
                left_x = float(np.mean(left_cols))
                right_x = float(np.mean(right_cols))
                if left_x > right_x:
                    left_x, right_x = right_x, left_x

        valid = left_x is not None and right_x is not None

        if valid:
            self.invalid_count = 0
            lane_center = (left_x + right_x) / 2.0
            error = (lane_center - cx) / cx  # normalized [-1, 1]
            self.last_error = float(np.clip(error, -1.0, 1.0))
            self.publish_error(msg, left_x, right_x, cx, self.last_error)
        else:
            # Lane not (fully) visible: bridge a few flicker frames with
            # the last good error, then declare LOST -> NaN -> PID stops.
            self.invalid_count += 1
            if self.invalid_count > INVALID_HOLD_FRAMES:
                value = float('nan')
            else:
                value = self.last_error
            self.publish_error(msg, None, None, cx, value)

    def publish_error(self, msg: Image, left_x, right_x, cx,
                      value: float) -> None:
        out = Float32()
        out.data = float(value)
        self.error_pub.publish(out)

        if not self.debug_enabled:
            return
        # Annotated image: ROI line, detected tape centers, lane center.
        # Decode exactly like on_image so colors match the bgr8 output.
        img = np.frombuffer(msg.data, dtype=np.uint8).reshape(
            msg.height, msg.width, 3).copy()
        if msg.encoding == 'rgb8':
            img = img[:, :, ::-1]
        roi_row = int(msg.height * ROI_TOP_FRACTION)
        img[roi_row:roi_row + 2, :] = (0, 255, 0)  # green ROI boundary
        if left_x is not None:
            lane_center = int((left_x + right_x) / 2)
            for x, color in ((int(left_x), (255, 0, 0)),
                             (int(right_x), (255, 0, 0)),
                             (lane_center, (0, 255, 255))):
                y = msg.height - 30
                img[y - 8:y + 8, max(0, x - 2):x + 3] = color
            img[roi_row:, max(0, lane_center - 1):lane_center + 2] = (0, 255, 255)
        img[:, int(cx) - 1:int(cx) + 2, :] = (255, 255, 255)  # image center
        if value != value:  # NaN: lane lost marker
            img[0:24, 0:220] = (0, 0, 255)
            img[6:18, 8:212] = (255, 255, 255)

        out_msg = Image()
        out_msg.header = msg.header
        out_msg.height = msg.height
        out_msg.width = msg.width
        out_msg.encoding = 'bgr8'
        out_msg.is_bigendian = 0
        out_msg.step = msg.width * 3
        out_msg.data = img.tobytes()
        self.debug_pub.publish(out_msg)


def main():
    rclpy.init()
    node = LaneDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
