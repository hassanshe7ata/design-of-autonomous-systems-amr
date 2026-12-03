#!/usr/bin/env python3
"""Lane detector: camera image -> lane offset + heading (perception).

Subscribes:
    /amr/camera        sensor_msgs/Image  (rgb8, 640x480)
Publishes:
    /amr/lane          std_msgs/Float32MultiArray  [offset_m, heading_rad]
                       NaN, NaN when no lane is visible.
    /amr/camera_debug  sensor_msgs/Image  (annotated copy for tuning)

Conventions (robot frame: x forward, y left, chassis origin on the floor):
    offset  > 0  -> robot is LEFT of the lane center  [m]
    heading > 0  -> robot points LEFT (CCW) of the lane direction [rad]

Algorithm (simple, works the same on hardware once the camera pose and
field of view below match the real camera):
    1. Ground-plane lookup table: for every pixel, intersect its viewing
       ray with the floor (z = 0) using the known camera pose -> (X, Y)
       in metres in the robot frame.  Computed once at start-up.
    2. Black-tape mask: max(R, G, B) < BRIGHTNESS_THRESHOLD.
    3. For each sampled image row (= a fixed distance ahead): split the
       dark pixels into runs (tape crossings), convert run centers to
       ground Y and pick the pair of tapes whose spacing matches the
       lane width.  Their midpoint is one lane-center sample (X, Yc).
    4. Least-squares line through the samples: Yc = a + b*X.
         offset  = -a * cos(atan b)     (distance of robot from center)
         heading = -atan(b)
"""

import math

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray

# --- camera model (must match urdf/amr_robot.urdf) ------------------------
CAM_X = 0.14            # m, camera ahead of chassis origin
CAM_Z = 0.21            # m, camera height above the floor
CAM_PITCH = 0.5         # rad, tilted down
CAM_HFOV = 1.396        # rad

# --- lane model ------------------------------------------------------------
TAPE_SPACING = 0.45     # m, center-to-center of the two tapes (40 cm lane + 5 cm tape)
SPACING_TOL = 0.10      # m, accepted deviation of the measured spacing
MIN_X, MAX_X = 0.25, 1.30   # m, ground distance band used for fitting
ROW_STEP = 3            # use every 3rd image row
MIN_ROWS = 8            # rows with a valid tape pair needed for a fit

BRIGHTNESS_THRESHOLD = 60   # max channel below this = black tape
MIN_RUN_PX = 2              # ignore dark runs narrower than this (noise)


def ground_lut(width, height):
    """Per-pixel ground coordinates (X forward, Y left); NaN above horizon."""
    f = (width / 2.0) / math.tan(CAM_HFOV / 2.0)
    u, v = np.meshgrid(np.arange(width) + 0.5, np.arange(height) + 0.5)
    # Ray in camera frame (x forward, y left, z up)
    dx = np.ones_like(u)
    dy = -(u - width / 2.0) / f
    dz = -(v - height / 2.0) / f
    # Rotate by the pitch (positive pitch = nose down)
    c, s = math.cos(CAM_PITCH), math.sin(CAM_PITCH)
    rx = c * dx + s * dz
    rz = -s * dx + c * dz
    with np.errstate(divide='ignore', invalid='ignore'):
        t = np.where(rz < -1e-6, CAM_Z / -rz, np.nan)
    return CAM_X + t * rx, t * dy


class LaneDetector(Node):
    def __init__(self):
        super().__init__('lane_detector')
        self.lut = None
        self.rows = None
        self.prev_center = 0.0   # last lane-center Y near the robot (pair selection)
        self.create_subscription(Image, '/amr/camera', self.on_image, 10)
        self.lane_pub = self.create_publisher(Float32MultiArray, '/amr/lane', 10)
        self.debug_pub = self.create_publisher(Image, '/amr/camera_debug', 10)
        self.get_logger().info('Lane detector started (waiting for images)')

    def setup(self, w, h):
        self.lut = ground_lut(w, h)
        gx = self.lut[0][:, w // 2]
        self.rows = [r for r in range(0, h, ROW_STEP)
                     if np.isfinite(gx[r]) and MIN_X <= gx[r] <= MAX_X]
        self.get_logger().info(
            f'Ground LUT ready: {len(self.rows)} rows cover X={MIN_X}..{MAX_X} m')

    def on_image(self, msg: Image) -> None:
        if msg.encoding not in ('rgb8', 'bgr8'):
            return
        img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
        if self.lut is None:
            self.setup(msg.width, msg.height)
        gx, gy = self.lut
        mask = img.max(axis=2) < BRIGHTNESS_THRESHOLD

        xs, ycs, marks = [], [], []
        for r in self.rows:
            cols = np.flatnonzero(mask[r])
            if cols.size < 2 * MIN_RUN_PX:
                continue
            # Split dark columns into runs; each run = one tape crossing
            breaks = np.flatnonzero(np.diff(cols) > 2)
            starts = np.r_[cols[0], cols[breaks + 1]]
            ends = np.r_[cols[breaks], cols[-1]]
            keep = (ends - starts + 1) >= MIN_RUN_PX
            centers = ((starts + ends) // 2)[keep]
            if centers.size < 2:
                continue
            ys = gy[r, centers]
            # Best pair: spacing closest to the lane width, center closest
            # to the previous lane center.
            best = None
            for i in range(len(ys)):
                for j in range(i + 1, len(ys)):
                    gap = abs(ys[i] - ys[j])
                    if abs(gap - TAPE_SPACING) > SPACING_TOL:
                        continue
                    yc = 0.5 * (ys[i] + ys[j])
                    cost = abs(gap - TAPE_SPACING) + abs(yc - self.prev_center)
                    if best is None or cost < best[0]:
                        best = (cost, yc, centers[i], centers[j])
            if best is None:
                continue
            xs.append(gx[r, best[2]])
            ycs.append(best[1])
            marks.append((r, best[2], best[3]))

        offset = heading = float('nan')
        if len(xs) >= MIN_ROWS:
            b, a = np.polyfit(np.array(xs), np.array(ycs), 1)
            heading = -math.atan(b)
            offset = -a * math.cos(heading)
            self.prev_center = float(a + b * MIN_X)

        out = Float32MultiArray()
        out.data = [float(offset), float(heading)]
        self.lane_pub.publish(out)
        if self.debug_pub.get_subscription_count() > 0:
            self.publish_debug(msg, img, marks, offset, heading)

    def publish_debug(self, msg, img, marks, offset, heading):
        dbg = img[:, :, ::-1].copy() if msg.encoding == 'rgb8' else img.copy()
        w = msg.width
        dbg[:, w // 2 - 1:w // 2 + 1] = (255, 255, 255)
        for r, cl, cr in marks:
            dbg[r, max(0, cl - 3):cl + 4] = (255, 0, 0)
            dbg[r, max(0, cr - 3):cr + 4] = (255, 0, 0)
            m = (cl + cr) // 2
            dbg[r, max(0, m - 3):m + 4] = (0, 255, 255)
        if not math.isfinite(offset):
            dbg[0:20, 0:200] = (0, 0, 255)     # red bar = lane lost
        else:
            # green bar length/side shows the offset (1 px per mm)
            x0 = w // 2
            x1 = int(np.clip(x0 - offset * 1000, 0, w - 1))
            dbg[0:12, min(x0, x1):max(x0, x1) + 1] = (0, 255, 0)
        out = Image()
        out.header = msg.header
        out.height, out.width = msg.height, msg.width
        out.encoding = 'bgr8'
        out.step = msg.width * 3
        out.data = dbg.tobytes()
        self.debug_pub.publish(out)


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
