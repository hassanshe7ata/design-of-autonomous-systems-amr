#!/usr/bin/env python3
"""Lane detector: camera image -> lane error (perception).

Subscribes:
    /amr/camera       sensor_msgs/Image  (rgb8, 640x480, 30 Hz)
Publishes:
    /amr/lane_error   std_msgs/Float32   (-1..1, NaN = lane LOST)
    /amr/lane_pose    geometry_msgs/Vector3Stamped, only for fresh detections
                      x = lane center Y beside the robot origin [m, + left]
          (two-lane road: target minus lane_shift, i.e. the RIGHT lane)
                      y = lane direction relative to the robot [rad, + CCW]
                      z = tapes used (2, or 1 = less reliable)
    /amr/camera_debug sensor_msgs/Image  (annotated copy for tuning)

Two-lane road (parameter two_lane, Mission 2): the three tapes are tracked,
starting from the assumption that the robot is in the right lane.
/amr/lane_shift (std_msgs/Float32 from lane_manager.py, 0 = right lane,
0.45 = left lane) selects the target and blends between the two lanes during
a change.  Each lane center is the middle of ITS OWN two tapes as measured,
and the tape spacing is learned from the image, so an imperfect camera
calibration does not offset the target after a lane change.

Error convention:
    The lane center point LOOKAHEAD metres ahead of the robot is
    expressed as the image column it would have, normalized by half the
    image width:  error = -(Y / LOOKAHEAD) * focal_px / (width / 2)
    error > 0 -> lane is to the RIGHT -> steer right.
    The pure pursuit controller inverts this exactly into the bearing of
    that point.

Algorithm (works with the robot up to ~40 cm off the lane center):
    1. Tape mask.  tape_color 'black': max(R, G, B) < brightness_threshold.
       'green': G - max(R, B) > green_margin (colour, not darkness: floor
       veins, grout lines, shadows and reflections are grey and ignored).
    2. Each connected dark blob is a tape candidate.  Its pixels are
       projected onto the floor using the known camera pose, giving
       points (X forward, Y left) in metres.
    3. Fit a straight line Y = a + b*X to every blob; keep only thin,
       long, straight ones (rejects walls and other dark objects).
    4. Pick two parallel lines spaced like the lane tapes -> the lane
       center is their mean.  If only one tape is visible, offset it by
       half the spacing towards the side of the last known center.
"""

import math

import cv2
from geometry_msgs.msg import Vector3Stamped
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float32

# Camera pose and field of view: parameters from config/camera.yaml
# (camera_hfov, camera_x, camera_z, camera_pitch).

# --- lane model -----------------------------------------------------------
TAPE_SPACING = 0.45     # m, lane_manager's lane shift (40 cm lane + 5 cm tape);
                        # the detector uses lane_width + tape_width (parameters)
SPACING_TOL = 0.08      # m
ANGLE_TOL = 0.2         # rad, max angle between the two tape lines
LOOKAHEAD = 0.45        # m, default of the 'lookahead' parameter

# --- detection ------------------------------------------------------------
BRIGHTNESS_THRESHOLD = 100   # default of 'brightness_threshold' (camera.yaml):
                            # max channel below this = black tape
MAX_BLOBS = 200             # more dark blobs (>= 30 px) than this: threshold too high
MIN_X, MAX_X = 0.20, 2.80   # m, floor distance band that is searched
                            # (MAX_X = default of 'max_distance')
MIN_LENGTH = 0.20           # m, shortest tape accepted (pieces joined)
MIN_PIECE = 0.08            # m, shortest piece of tape (glare splits tapes)
JOIN_DISTANCE = 0.025       # m, pieces this close to one line are one tape
MAX_WIDTH = 0.20            # m, widest dark run accepted (tape is 5 cm)
MAX_RESIDUAL = 0.02         # m, RMS distance from the fitted line
INVALID_HOLD_FRAMES = 5     # frames bridged before declaring the lane lost
TRACK_GATE = 0.18           # m, two-lane: largest believable jump per update
REACQUIRE_FRAMES = 30       # two-lane: after this long lost, take the nearest


def area_big(stat):
    """Count a short blob only if it is big enough to matter (not speckle)."""
    return int(stat[cv2.CC_STAT_AREA] >= 300)


class LaneDetector(Node):
    def __init__(self):
        super().__init__('lane_detector')
        # shared with pure pursuit through config/tuning_*.yaml
        self.lookahead = self.declare_parameter('lookahead', LOOKAHEAD).value
        # camera pose and lens: config/camera.yaml (defaults = same values)
        self.cam_hfov = self.declare_parameter('camera_hfov', 0.934).value
        self.cam_x = self.declare_parameter('camera_x', 0.12).value
        self.cam_z = self.declare_parameter('camera_z', 0.30).value
        self.cam_pitch = self.declare_parameter('camera_pitch', 0.45).value
        # farthest floor distance searched: near the horizon walls, boxes and
        # people join both tapes into one blob, which is then rejected
        self.max_x = self.declare_parameter('max_distance', MAX_X).value
        # tape vs floor, set for the real light (docs/SIM2REAL.md 3.7)
        self.threshold = self.declare_parameter(
            'brightness_threshold', BRIGHTNESS_THRESHOLD).value
        # > 0: black-tape threshold = this x floor brightness (median), which
        # follows the light; 0: fixed brightness_threshold
        self.brightness_ratio = self.declare_parameter('brightness_ratio', 0.0).value
        self.floor_level = float('nan')
        # > 0: compare each pixel with the floor within this many pixels
        # (glossy floor with light reflections); 0: the whole image
        self.floor_window = int(self.declare_parameter('floor_window', 0).value)
        self.mask = None
        # > 1: close gaps up to this many pixels in the tape mask (glare)
        self.mask_close = int(self.declare_parameter('mask_close', 0).value)
        self.close_kernel = cv2.getStructuringElement(
            cv2.MORPH_ELLIPSE, (max(self.mask_close, 1),) * 2)
        self.why = ''                # why the last frame found no lane
        self.blob_warn_time = -1e9
        self.rejects = {}
        # pair check (defaults = sim-validated values)
        self.spacing_tol = self.declare_parameter('spacing_tol', SPACING_TOL).value
        self.angle_tol = self.declare_parameter('angle_tol', ANGLE_TOL).value
        self.tape_color = self.declare_parameter('tape_color', 'black').value
        self.green_margin = self.declare_parameter('green_margin', 20).value
        self.two_lane = self.declare_parameter('two_lane', False).value
        self.shift = 0.0             # two-lane: target offset from right lane
        self.road = 0.0              # two-lane: right lane center Y, tracked
        # nominal tape spacing (centre to centre) = lane width + tape width;
        # pairs must be within spacing_tol of it.  The actual spacing is
        # learned from two-tape frames (judges / human error) and used for
        # the one-tape case.
        self.nominal = (self.declare_parameter('lane_width', 0.40).value
                        + self.declare_parameter('tape_width', 0.05).value)
        self.spacing = self.nominal  # tape spacing as measured
        # two-lane: during a lane change and after losing the lane, match
        # the tapes to where the state estimator (IMU + encoders) puts the
        # road, not to where the camera saw it last (stale after a turn)
        self.estimate = None         # (right lane center Y, time) from /amr/state
        self.changing = False
        # simulation test only: no lane while the tapes are turned more than
        # this [deg] (the real camera loses them at 30-45 deg); 0 = off
        self.blind_above = math.radians(self.declare_parameter('blind_above', 0.0).value)
        if self.two_lane:
            self.create_subscription(Float32, '/amr/lane_shift', self.on_shift, 10)
            self.create_subscription(Vector3Stamped, '/amr/state', self.on_state, 10)
            self.create_subscription(Bool, '/amr/lane_changing', lambda m:
                                     setattr(self, 'changing', m.data), 10)
        self.gx = None               # per-pixel floor coordinates
        self.gy = None
        self.top = 0                 # first image row searched
        self.focal = 1.0
        self.prev_center = None      # last lane center Y at lookahead
        self.last_error = 0.0
        self.invalid_count = INVALID_HOLD_FRAMES + 1
        # newest frame only (no backlog = no added delay); best effort
        # accepts reliable and best-effort camera drivers
        self.create_subscription(Image, '/amr/camera', self.on_image, QoSProfile(
            depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.error_pub = self.create_publisher(Float32, '/amr/lane_error', 10)
        self.pose_pub = self.create_publisher(
            Vector3Stamped, '/amr/lane_pose', 10)
        self.debug_pub = self.create_publisher(Image, '/amr/camera_debug', 10)
        self.get_logger().info('Lane detector started (waiting for images)')

    def build_ground_map(self, width, height):
        """Floor point (X, Y) seen by every pixel of the searched rows."""
        self.focal = (width / 2.0) / math.tan(self.cam_hfov / 2.0)
        u, v = np.meshgrid(np.arange(width) + 0.5, np.arange(height) + 0.5)
        dy = -(u - width / 2.0) / self.focal
        dz = -(v - height / 2.0) / self.focal
        c, s = math.cos(self.cam_pitch), math.sin(self.cam_pitch)
        rx, rz = c + s * dz, -s + c * dz     # pitch the ray down
        with np.errstate(divide='ignore', invalid='ignore'):
            t = np.where(rz < -1e-6, self.cam_z / -rz, np.nan)
        gx, gy = self.cam_x + t * rx, t * dy
        col = gx[:, width // 2]
        rows = np.flatnonzero((col >= MIN_X) & (col <= self.max_x))
        self.top = int(rows[0])
        self.gx, self.gy = gx[self.top:], gy[self.top:]

    def tape_mask(self, img, encoding):
        """True where a pixel looks like tape."""
        if self.tape_color == 'green':
            r, g, b = (0, 1, 2) if encoding == 'rgb8' else (2, 1, 0)
            img = img.astype(np.int16)
            return (img[:, :, g] - np.maximum(img[:, :, r], img[:, :, b])
                    > self.green_margin)
        # brightest channel; same as img.max(axis=2), 10x faster on the Pi
        c0, c1, c2 = cv2.split(img)
        value = cv2.max(cv2.max(c0, c1), c2)
        if self.brightness_ratio > 0:
            # relative to the floor: the median of the searched area is floor
            # (the tapes cover a small part), so light and exposure changes
            # move the threshold with them
            floor = float(np.median(value[::4, ::4]))
            self.floor_level = (floor if not math.isfinite(self.floor_level)
                                else self.floor_level + 0.2 * (floor - self.floor_level))
            self.threshold = int(np.clip(self.brightness_ratio * self.floor_level,
                                         15, 220))
            if self.floor_window > 0:
                # local floor: median over floor_window px around each pixel
                # (on an 8x smaller image; the tape is under half the window),
                # so light reflections and shadows move the threshold locally
                h, w = value.shape
                small = cv2.resize(value, (w // 8, h // 8),
                                   interpolation=cv2.INTER_AREA)
                k = max(3, (self.floor_window // 8) | 1)
                local = cv2.resize(cv2.medianBlur(small, k), (w, h),
                                   interpolation=cv2.INTER_LINEAR)
                limit = np.clip(self.brightness_ratio * local.astype(np.float32),
                                15, 220)
                return value < limit
        return value < self.threshold

    def find_lines(self, mask):
        """Return [(a, b, length, rows, cols)] for every tape-like blob."""
        _, labels, stats, _ = cv2.connectedComponentsWithStats(
            mask.astype(np.uint8))
        # blobs worth a look (granite grains under 30 px are ignored)
        big = np.flatnonzero(stats[1:, cv2.CC_STAT_AREA] >= 30) + 1
        now = self.get_clock().now().nanoseconds * 1e-9
        if big.size > MAX_BLOBS and now - self.blob_warn_time > 5.0:
            # own throttle: a throttled logger call still costs ~4 ms
            self.blob_warn_time = now
            self.get_logger().warn(
                f'{big.size} tape-coloured blobs: brightness_threshold / '
                'green_margin does not fit this floor and light '
                '(docs/SIM2REAL.md 3.7)')
        pieces = []
        self.rejects = {'short': 0, 'wide': 0, 'bent': 0}
        for label in big:
            # pixels of this blob, searched only inside its bounding box
            x0, y0, w, h = stats[label, :4]
            rows, cols = np.nonzero(labels[y0:y0 + h, x0:x0 + w] == label)
            rows += y0
            cols += x0
            # one center point per image row of the blob
            urows, inverse = np.unique(rows, return_inverse=True)
            n = np.bincount(inverse)
            center = np.round(np.bincount(inverse, weights=cols) / n).astype(int)
            x = self.gx[urows, center]
            y = self.gy[urows, center]
            # floor width of the dark run in each row
            width = n * (x - self.cam_x) / self.focal
            # drop partial rows (cut by the image border, or the slanted
            # tip where the tape ends): their center is biased
            first = np.full(urows.size, mask.shape[1])
            last = np.zeros(urows.size, dtype=int)
            np.minimum.at(first, inverse, cols)
            np.maximum.at(last, inverse, cols)
            ok = (np.isfinite(x) & np.isfinite(y) & (first > 0)
                  & (last < mask.shape[1] - 1))
            if ok.any():
                ok &= width > 0.7 * np.median(width[ok])
            x, y, urows, center, width = x[ok], y[ok], urows[ok], center[ok], width[ok]
            if x.size < 8 or np.ptp(x) < MIN_PIECE:
                self.rejects['short'] += area_big(stats[label])
                continue
            if np.median(width) > MAX_WIDTH:
                self.rejects['wide'] += 1
                continue
            b, a = np.polyfit(x, y, 1)
            residual = np.sqrt(np.mean((y - a - b * x) ** 2)) / math.hypot(1.0, b)
            if residual > MAX_RESIDUAL:
                self.rejects['bent'] += 1
                continue
            pieces.append([x, y, urows, center, a, b])
        # glare on the glossy tape breaks it into pieces: join the pieces
        # that lie on one straight line (longest first), then the joined tape
        # must be MIN_LENGTH long
        pieces.sort(key=lambda p: -np.ptp(p[0]))
        tapes = []
        for x, y, urows, center, a, b in pieces:
            for tape in tapes:
                ta, tb = tape[4], tape[5]
                gap = np.abs(y - ta - tb * x).mean() / math.hypot(1.0, tb)
                if gap < JOIN_DISTANCE:
                    for k, more in enumerate((x, y, urows, center)):
                        tape[k] = np.concatenate((tape[k], more))
                    tape[5], tape[4] = np.polyfit(tape[0], tape[1], 1)
                    break
            else:
                tapes.append([x, y, urows, center, a, b])
        lines = []
        for x, y, urows, center, a, b in tapes:
            if np.ptp(x) < MIN_LENGTH:
                self.rejects['short'] += 1
                continue
            residual = np.sqrt(np.mean((y - a - b * x) ** 2)) / math.hypot(1.0, b)
            if residual > MAX_RESIDUAL:
                self.rejects['bent'] += 1
                continue
            lines.append((float(a), float(b), float(np.ptp(x)), urows, center))
        return lines

    def parallel(self, lines):
        """Only the lines parallel to the longest one: the lane tapes are
        parallel, and the longest line is the surest tape (short dark
        streaks, e.g. on the wall skirting, point elsewhere)."""
        if len(lines) < 2:
            return lines
        ref = math.atan(max(lines, key=lambda line: line[2])[1])
        return [line for line in lines
                if abs(math.atan(line[1]) - ref) <= self.angle_tol]

    def lane_center(self, lines):
        """(center Y at the lookahead distance, slope, tapes used), or None."""
        lines = self.parallel(lines)
        ys = [a + b * self.lookahead for a, b, *_ in lines]
        pairs = []
        self.why = (f'{len(lines)} tape lines; rejected blobs: '
                    + ', '.join(f'{n} {k}' for k, n in self.rejects.items() if n)
                    if len(lines) < 2 else '')
        for i in range(len(lines)):
            for j in range(i + 1, len(lines)):
                h1, h2 = math.atan(lines[i][1]), math.atan(lines[j][1])
                spacing = abs(ys[i] - ys[j]) * math.cos(0.5 * (h1 + h2))
                if abs(h1 - h2) > self.angle_tol:
                    continue
                if abs(spacing - self.nominal) <= self.spacing_tol:
                    # the robot's own lane (a two-lane track has two pairs):
                    # nearest to the last center, or at the start the pair
                    # the robot stands between (Y beside the robot ~ 0)
                    if self.prev_center is None:
                        miss = abs(0.5 * (lines[i][0] + lines[j][0]))
                    else:
                        miss = abs(0.5 * (ys[i] + ys[j]) - self.prev_center)
                    if miss < 0.5 * self.spacing:
                        pairs.append((miss, spacing, 0.5 * (ys[i] + ys[j]),
                                      0.5 * (lines[i][1] + lines[j][1])))
        if pairs:
            self.why = ''
            _, spacing, center, slope = min(pairs)
            self.spacing += 0.1 * (spacing - self.spacing)
            return center, slope, 2
        if len(lines) >= 2:      # explain with the two longest lines
            (a1, b1, *_), (a2, b2, *_) = sorted(lines, key=lambda l: -l[2])[:2]
            h1, h2 = math.atan(b1), math.atan(b2)
            spacing = abs(a1 - a2 + (b1 - b2) * self.lookahead) * math.cos(0.5 * (h1 + h2))
            self.why = (f'pair rejected: spacing {spacing:.2f} m '
                        f'(want {self.nominal:.2f}+-{self.spacing_tol}), angle '
                        f'{math.degrees(abs(h1 - h2)):.0f} deg '
                        f'(max {math.degrees(self.angle_tol):.0f})')
        if not lines:
            return None
        if self.prev_center is None:    # the tape nearest beside the robot
            a, b, *_ = min(lines, key=lambda line: abs(line[0]))
        else:                           # the tape nearest the last center
            a, b, *_ = min(lines, key=lambda line: abs(
                abs(line[0] + line[1] * self.lookahead - self.prev_center)
                - 0.5 * self.spacing))
        half = 0.5 * self.spacing * math.hypot(1.0, b)
        y = a + b * self.lookahead
        if self.prev_center is None:
            # no history (start, or after a loss): assume the robot is inside
            # the lane, so the center is on the robot's side of this tape.
            # a = tape Y beside the robot; perpendicular distance a/hypot.
            if abs(a) / math.hypot(1.0, b) > self.spacing:
                self.why = 'one tape, robot not between the tapes'
                return None
            return (y + half if a < 0 else y - half), b, 1
        center = min((y - half, y + half), key=lambda c: abs(c - self.prev_center))
        if abs(center - self.prev_center) >= 0.15:
            return None
        return center, b, 1

    def road_center(self, lines):
        """Two-lane road: like lane_center(), for the lane chosen by the shift.

        Returns (target center minus the shift, slope, tapes used).
        Lanes are matched by where the tapes are beside the robot (X = 0):
        when the robot is turned, the lookahead point slides sideways
        (20 cm at 20 deg), the position beside the robot does not.
        """
        lines = self.parallel(lines)
        ys = [a for a, *_ in lines]     # tape Y beside the robot
        found = []                      # (jump, right lane center, slope)
        for i in range(len(lines)):
            for j in range(i + 1, len(lines)):
                h1, h2 = math.atan(lines[i][1]), math.atan(lines[j][1])
                if abs(h1 - h2) > self.angle_tol:
                    continue
                heading = 0.5 * (h1 + h2)
                spacing = abs(ys[i] - ys[j]) * math.cos(heading)
                if abs(spacing - self.nominal) > self.spacing_tol:
                    continue
                mid = 0.5 * (ys[i] + ys[j])
                for lane in (0, 1):     # is this pair the right or left lane?
                    road = mid - lane * self.spacing / math.cos(heading)
                    found.append((abs(road - self.road), road,
                                  0.5 * (lines[i][1] + lines[j][1])))
        if not found:                   # a single tape: which of the three?
            for line, y in zip(lines, ys):
                scale = math.hypot(1.0, line[1])
                for k in (-0.5, 0.5, 1.5):
                    road = y - k * self.spacing * scale
                    found.append((abs(road - self.road), road, line[1]))
        if not found:
            return None
        jump, road, slope = min(found)
        if self.blind_above and abs(math.atan(slope)) > self.blind_above:
            return None                 # simulation test: camera blinded
        if jump > TRACK_GATE and self.invalid_count < REACQUIRE_FRAMES:
            return None

        # name the visible tapes: 0 = right, 1 = middle, 2 = left
        scale = math.hypot(1.0, slope)
        step = self.spacing * scale
        tapes = {}                      # name -> (miss, Y)
        for y in ys:
            k = round((y - road) / step + 0.5)
            miss = abs(y - road - (k - 0.5) * step)
            if k in (0, 1, 2) and miss < 0.15 and miss < tapes.get(k, (1.0,))[0]:
                tapes[k] = (miss, y)
        tapes = {k: y for k, (_, y) in tapes.items()}
        for k in (0, 1):                # learn the spacing
            if k in tapes and k + 1 in tapes:
                width = (tapes[k + 1] - tapes[k]) / scale
                if abs(width - self.nominal) <= self.spacing_tol:
                    self.spacing += 0.1 * (width - self.spacing)

        centers, used = [], []
        for lane in (0, 1):             # each lane from its own two tapes
            low, high = tapes.get(lane), tapes.get(lane + 1)
            used.append((low is not None) + (high is not None))
            if used[-1] == 2:
                centers.append(0.5 * (low + high))
            elif low is not None:
                centers.append(low + 0.5 * step)
            elif high is not None:
                centers.append(high - 0.5 * step)
            else:
                centers.append(road + lane * step)
        self.road = centers[0]
        s = min(max(self.shift / TAPE_SPACING, 0.0), 1.0)
        target = (1.0 - s) * centers[0] + s * centers[1]
        return (target + slope * self.lookahead - self.shift * scale, slope,
                max(used[round(s)], 1))

    def on_shift(self, msg: Float32) -> None:
        self.shift = float(msg.data)

    def on_state(self, msg: Vector3Stamped) -> None:
        d, theta = msg.vector.x, msg.vector.y       # robot from the right lane
        self.estimate = (-d / math.cos(theta),
                         msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)

    def on_image(self, msg: Image) -> None:
        if msg.encoding not in ('rgb8', 'bgr8'):
            self.get_logger().warn(f'unexpected encoding {msg.encoding}',
                                   throttle_duration_sec=5.0)
            return
        img = np.frombuffer(msg.data, dtype=np.uint8).reshape(
            msg.height, msg.width, 3)
        if self.gx is None:
            self.build_ground_map(msg.width, msg.height)

        mask = self.tape_mask(img[self.top:], msg.encoding)
        if self.mask_close > 1:
            # join tape pieces split by glare on glossy tape
            mask = cv2.morphologyEx(mask.astype(np.uint8), cv2.MORPH_CLOSE,
                                    self.close_kernel).astype(bool)
        self.mask = mask
        lines = self.find_lines(mask)
        if (self.two_lane and self.estimate is not None
                and (self.changing or self.invalid_count > INVALID_HOLD_FRAMES)):
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            if abs(t - self.estimate[1]) < 0.3:
                self.road = self.estimate[0]
        found = (self.road_center(lines) if self.two_lane
                 else self.lane_center(lines))

        if found is not None:
            center, slope, tapes = found
            pose = Vector3Stamped()
            pose.header.stamp = msg.header.stamp
            pose.header.frame_id = 'chassis'
            pose.vector.x = float(center - slope * self.lookahead)
            pose.vector.y = math.atan(slope)
            pose.vector.z = float(tapes)
            self.pose_pub.publish(pose)
            if self.two_lane:           # aim at the requested lane position
                center += self.shift * math.hypot(1.0, slope)
            self.invalid_count = 0
            self.prev_center = center
            error = -(center / self.lookahead) * self.focal / (msg.width / 2.0)
            self.last_error = value = float(np.clip(error, -1.0, 1.0))
        else:
            self.invalid_count += 1
            if self.invalid_count > INVALID_HOLD_FRAMES:
                value = float('nan')
                self.prev_center = None
            else:
                value = self.last_error
        self.error_pub.publish(Float32(data=value))
        if self.debug_pub.get_subscription_count() > 0:
            self.publish_debug(msg, img, lines, value)

    def publish_debug(self, msg, img, lines, value):
        dbg = img[:, :, ::-1].copy() if msg.encoding == 'rgb8' else img.copy()
        cx = msg.width // 2
        if self.mask is not None and self.mask.shape[0] == msg.height - self.top:
            dbg[self.top:][self.mask] = (255, 0, 255)       # tape-coloured px
        dbg[self.top:self.top + 2] = (0, 255, 0)            # search boundary
        dbg[:, cx - 1:cx + 1] = (255, 255, 255)             # image center
        for *_, rows, cols in lines:                        # accepted tapes
            for r, c in zip(rows, cols):
                dbg[r + self.top, max(0, c - 2):c + 3] = (255, 0, 0)
        if math.isfinite(value):                            # lane target
            x = int(np.clip(cx + value * cx, 3, msg.width - 4))
            dbg[-40:, x - 3:x + 4] = (0, 255, 255)
        else:
            dbg[0:20, 0:200] = (0, 0, 255)                  # lane lost
        if self.tape_color == 'green':
            info = f'green_margin {self.green_margin}'
        else:
            info = (f'threshold {self.threshold}'
                    + (f'  floor {self.floor_level:.0f}' if self.brightness_ratio > 0
                       else ' (fixed)'))
        cv2.putText(dbg, f'{info}  lines {len(lines)}', (210, 15),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1, cv2.LINE_AA)
        if self.why:
            cv2.putText(dbg, self.why, (5, 38), cv2.FONT_HERSHEY_SIMPLEX,
                        0.45, (0, 255, 255), 1, cv2.LINE_AA)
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
