#!/usr/bin/env python3
"""Camera view in a browser + lane status in the terminal.

    ros2 run amr_robot camera_web.py [--ros-args -p topic:=/amr/camera -p port:=8080]
    open  http://<robot-ip>:8080  on the laptop (same network)

The image (default /amr/camera_debug, the lane detector's annotated copy) is
served as an MJPEG stream with the lane result written on it.  The image is
only subscribed while a browser is watching, so the lane detector draws
nothing extra when nobody looks.  The terminal prints the lane result twice a
second whether a browser is open or not (works over plain SSH).

Annotated image legend:
    white vertical line   image center (robot heading)
    blue  dots            pixels of the tapes the detector accepted
    yellow bar (bottom)   lane target the controller steers to
    green line            top of the searched floor area
    red box (top left)    lane LOST
"""
import math
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Vector3Stamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import Float32

MAX_FPS = 10.0


class CameraWeb(Node):
    def __init__(self):
        super().__init__('camera_web')
        self.topic = self.declare_parameter('topic', '/amr/camera_debug').value
        self.port = int(self.declare_parameter('port', 8080).value)
        self.viewers = 0
        self.lock = threading.Condition()
        self.jpeg = None
        self.frame_id = 0
        self.last_encode = 0.0
        self.image_sub = None
        self.images = 0
        self.error = None
        self.error_time = 0.0
        self.pose = None
        self.pose_time = 0.0
        self.create_subscription(Float32, '/amr/lane_error', self.on_error, 10)
        self.create_subscription(Vector3Stamped, '/amr/lane_pose', self.on_pose, 10)
        self.create_timer(0.2, self.manage_subscription)
        self.create_timer(0.5, self.print_status)

    # --- ROS side -----------------------------------------------------------
    def on_error(self, msg):
        self.error, self.error_time = msg.data, time.monotonic()

    def on_pose(self, msg):
        self.pose, self.pose_time = msg.vector, time.monotonic()

    def manage_subscription(self):
        """Subscribe to the image only while a browser is connected."""
        if self.viewers > 0 and self.image_sub is None:
            self.image_sub = self.create_subscription(
                Image, self.topic, self.on_image,
                QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        elif self.viewers == 0 and self.image_sub is not None:
            self.destroy_subscription(self.image_sub)
            self.image_sub = None
        # no image for 2 s: show why instead of a blank page
        if self.viewers > 0 and time.monotonic() - self.last_encode > 2.0:
            img = np.zeros((480, 640, 3), np.uint8)
            for i, line in enumerate([f'NO IMAGES on {self.topic}', '',
                                      *self.status_text().split('  ')]):
                cv2.putText(img, line, (20, 60 + 35 * i), cv2.FONT_HERSHEY_SIMPLEX,
                            0.7, (0, 0, 255), 2, cv2.LINE_AA)
            self.publish_jpeg(img)

    def publish_jpeg(self, img):
        ok, buf = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ok:
            with self.lock:
                self.jpeg = buf.tobytes()
                self.frame_id += 1
                self.lock.notify_all()

    def status_text(self):
        now = time.monotonic()
        if self.error is None or now - self.error_time > 1.0:
            return 'NO LANE DETECTOR (is ./robot.sh running with the camera?)'
        if not math.isfinite(self.error):
            return 'LANE LOST'
        text = f'err {self.error:+.2f}'
        if self.pose is not None and now - self.pose_time < 0.5:
            side = 'left' if self.pose.x > 0 else 'right'
            text += (f'  center {abs(self.pose.x) * 100:.1f} cm {side}'
                     f'  heading {math.degrees(self.pose.y):+.1f} deg'
                     f'  tapes {int(self.pose.z)}')
        else:
            text += '  (holding last value)'
        return text

    def print_status(self):
        extra = f'  [browser: {self.images} img]' if self.viewers else ''
        self.images = 0
        print(self.status_text() + extra, flush=True)

    def on_image(self, msg):
        self.images += 1
        now = time.monotonic()
        if now - self.last_encode < 1.0 / MAX_FPS:
            return
        self.last_encode = now
        img = np.frombuffer(msg.data, np.uint8).reshape(
            msg.height, msg.step)[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        if msg.encoding == 'rgb8':
            img = img[:, :, ::-1]
        img = np.ascontiguousarray(img)
        text = self.status_text()
        color = (0, 0, 255) if 'LOST' in text or 'NO' in text else (0, 255, 0)
        cv2.rectangle(img, (0, msg.height - 22), (msg.width, msg.height), (0, 0, 0), -1)
        cv2.putText(img, text, (5, msg.height - 6), cv2.FONT_HERSHEY_SIMPLEX,
                    0.45, color, 1, cv2.LINE_AA)
        self.publish_jpeg(img)

    # --- HTTP side ----------------------------------------------------------
    def serve(self):
        node = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def do_GET(self):
                if self.path.startswith('/stream'):
                    return self.stream()
                page = (f'<html><body style="margin:0;background:#222;color:#ddd;'
                        f'font-family:sans-serif"><img src="/stream" '
                        f'style="width:100%;max-width:960px;display:block"><p>'
                        f'{node.topic} &mdash; white: image center, blue: tapes, '
                        f'yellow: lane target, red box: lost</p></body></html>')
                self.send_response(200)
                self.send_header('Content-Type', 'text/html')
                self.end_headers()
                self.wfile.write(page.encode())

            def stream(self):
                self.send_response(200)
                self.send_header('Content-Type',
                                 'multipart/x-mixed-replace; boundary=frame')
                self.end_headers()
                node.viewers += 1
                seen = -1
                try:
                    while rclpy.ok():
                        with node.lock:
                            node.lock.wait_for(lambda: node.frame_id != seen, 2.0)
                            jpeg, seen = node.jpeg, node.frame_id
                        if jpeg is None:
                            continue
                        self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\n'
                                         + f'Content-Length: {len(jpeg)}\r\n\r\n'.encode()
                                         + jpeg + b'\r\n')
                except (BrokenPipeError, ConnectionResetError):
                    pass
                finally:
                    node.viewers -= 1

        server = ThreadingHTTPServer(('0.0.0.0', self.port), Handler)
        server.daemon_threads = True
        threading.Thread(target=server.serve_forever, daemon=True).start()
        ips = []
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.connect(('8.8.8.8', 80))
            ips.append(s.getsockname()[0])
            s.close()
        except OSError:
            pass
        where = ips[0] if ips else '<robot-ip>'
        self.get_logger().info(f'Open http://{where}:{self.port} in a browser '
                               f'({self.topic}); lane status below, Ctrl+C to stop')


def main():
    rclpy.init()
    node = CameraWeb()
    node.serve()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
