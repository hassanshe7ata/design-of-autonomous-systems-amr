#!/usr/bin/env python3
"""State estimator: extended Kalman filter fusing camera, IMU and encoders.

State (self.x), straight road:
    x[0]  d      robot offset from the lane center [m, + left]
                 (Mission 2: from the RIGHT lane center)
    x[1]  theta  robot heading relative to the road [rad, + CCW]
    x[2]  b      IMU gyro bias [rad/s]

Prediction (every IMU message):
    d'     = v * (sin(theta) + side_slip * cos(theta))
                                    v from the wheel encoders (odometry)
    theta' = gyro_z - b             gyro from the IMU
    b'     = 0  (random walk)

Corrections:
    camera  /amr/lane_pose -> d and theta, at the time the image was taken:
            the filter goes back to that time and replays the IMU since, so
            camera delay does not make the estimate late
    standing still (encoders at zero) -> the gyro reading is its bias

The IMU's own heading is not used: it drifts and is relative to the start,
not to the road.

    /amr/lane_error_filtered  std_msgs/Float32, same meaning as
                              /amr/lane_error, computed from the estimate;
                              NaN before the first lane detection and after
                              'coast_time' without one
    /amr/state                geometry_msgs/Vector3Stamped (d, theta, bias)

If the IMU stops, the camera's lane error is passed through unchanged.

Mission 2 lane changes (parameter lane_change; /amr/lane_changing from
lane_manager.py is true while one is driven):
    blind   (default) the camera is ignored during the change: the robot
            slides to the other lane on IMU + encoders alone (the target comes
            from /amr/lane_shift, measured from where the camera last put the
            robot).  At 30-45 deg the real camera loses the tapes and relocks
            on the wrong one; blind, that cannot disturb the change.  After it
            the estimate is trusted fully: the robot drives on it until the
            camera is back (no time limit), and camera readings only correct it
            gradually (no outlier gate, no restart from the camera) until the
            next lane change.  The lane detector matches the tapes to the
            estimate, so the camera cannot pull it onto the wrong tape.
    coast   the camera is used, and while changing the estimate carries on
            for up to CHANGE_COAST s without it (instead of coast_time)
    camera  as before: the camera is used, coast_time also while changing
"""

import collections
import math

from geometry_msgs.msg import Vector3Stamped
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Float32


H_LANE = np.array([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])
CHI2_GATE = 13.8        # 99.9 % for 2 measurements
MAX_REJECTS = 10        # outliers in a row before trusting the camera again
HISTORY = 1.0           # s of IMU data kept for delayed images
IMU_TIMEOUT = 0.3       # s
CHANGE_COAST = 1.5      # s without camera while changing, lane_change:=coast


class LaneKalman:
    """The filter itself, free of ROS so that it can be tested alone."""

    def __init__(self, sigma_d=0.02, sigma_theta=0.04, q_d=0.02,
                 q_theta=0.015, q_bias=0.002, side_slip=0.0):
        self.slip = side_slip            # sideways per metre, + = left
        self.r = np.array([sigma_d, sigma_theta])
        self.q = np.array([q_d, q_theta, q_bias])
        self.q_cov = np.diag(self.q ** 2)
        self.x = np.zeros(3)
        self.p = np.diag([0.5, 0.5, 0.03]) ** 2
        self.t = None                    # time of the state
        self.ready = False               # a lane measurement was accepted
        self.last_lane = -math.inf       # time of the last accepted one
        self.rejects = 0
        # (t, v, gyro, x before, p before) for replaying after a late image
        self.steps = collections.deque()

    def _advance(self, dt, v, gyro):
        d, theta, bias = self.x
        self.x = np.array([d + v * (math.sin(theta) + self.slip * math.cos(theta)) * dt,
                           theta + (gyro - bias) * dt, bias])
        f = np.array([[1.0, v * math.cos(theta) * dt, 0.0],
                      [0.0, 1.0, -dt],
                      [0.0, 0.0, 1.0]])
        self.p = f @ self.p @ f.T + self.q_cov * dt
        if abs(v) < 0.005 and abs(gyro) < 0.1:       # standing still
            self._correct(np.array([[0.0, 0.0, 1.0]]),
                          np.array([gyro - self.x[2]]),
                          np.array([[0.02 ** 2]]))

    def _correct(self, h, innovation, r, gate=None):
        s = h @ self.p @ h.T + r
        s_inv = np.linalg.inv(s)
        if gate is not None and innovation @ s_inv @ innovation > gate:
            return False
        k = self.p @ h.T @ s_inv
        self.x = self.x + k @ innovation
        i_kh = np.eye(3) - k @ h
        self.p = i_kh @ self.p @ i_kh.T + k @ r @ k.T
        return True

    def predict(self, t, v, gyro):
        if self.t is not None and 0.0 < t - self.t < IMU_TIMEOUT:
            self.steps.append((t, v, gyro, self.x.copy(), self.p.copy()))
            self._advance(t - self.t, v, gyro)
        else:
            self.steps.clear()
        self.t = t
        while self.steps and self.steps[0][0] < t - HISTORY:
            self.steps.popleft()

    def update_lane(self, t, d, theta, tapes, trust=False):
        """Camera measurement taken at time t (may be in the past).
        trust: always a normal correction (no outlier gate, never a restart
        from the camera): the estimate is the reference."""
        replay = []
        while self.steps and self.steps[-1][0] > t:
            step = self.steps.pop()
            self.x, self.p = step[3], step[4]
            self.t = self.steps[-1][0] if self.steps else step[0]
            replay.append(step)
        z = np.array([d, theta])
        r = np.diag((self.r * (1.0 if tapes >= 2 else 2.0)) ** 2)
        accepted = self.ready and self._correct(
            H_LANE, z - H_LANE @ self.x, r, None if trust else CHI2_GATE)
        if not accepted:
            self.rejects += 1
            if not self.ready or self.rejects > MAX_REJECTS:
                self.x[:2] = z               # (re)start from the camera
                self.p[:2, :] = 0.0
                self.p[:, :2] = 0.0
                self.p[0, 0], self.p[1, 1] = r[0, 0], r[1, 1]
                self.ready = accepted = True
        if accepted:
            self.rejects = 0
            self.last_lane = max(self.last_lane, t)
        for step_t, v, gyro, _, _ in reversed(replay):
            if step_t > (self.t or step_t):
                self.steps.append((step_t, v, gyro, self.x.copy(), self.p.copy()))
                self._advance(step_t - self.t, v, gyro)
                self.t = step_t

    def lane_error(self, lookahead, tan_half_fov, shift=0.0):
        """Same quantity as lane_detector.py: where the lane point appears."""
        d, theta = float(self.x[0]) - shift, float(self.x[1])
        y = -d / math.cos(theta) - lookahead * math.tan(theta)
        return max(-1.0, min(1.0, -(y / lookahead) / tan_half_fov))


class StateEstimator(Node):
    def __init__(self):
        super().__init__('state_estimator')
        p = self.declare_parameter
        self.lookahead = p('lookahead', 0.45).value   # from config/tuning_*.yaml
        self.tan_half_fov = math.tan(p('camera_hfov', 0.934).value / 2.0)  # camera.yaml
        self.coast = p('coast_time', 0.4).value       # s without camera
        self.mode = p('lane_change', 'blind').value   # blind / coast / camera
        if self.mode not in ('blind', 'coast', 'camera'):
            raise ValueError(f'lane_change:={self.mode}: use blind, coast or camera')
        self.changing = False
        self.after_blind = None         # time a blind change ended, until the next
        self.filter = LaneKalman(
            p('sigma_d', 0.02).value, p('sigma_theta', 0.04).value,
            p('q_d', 0.02).value, p('q_theta', 0.015).value,
            p('q_bias', 0.002).value,
            p('side_slip', 0.0).value)          # robot_hw.yaml (real robot)
        self.v = 0.0
        self.shift = 0.0
        self.error_pub = self.create_publisher(
            Float32, '/amr/lane_error_filtered', 10)
        self.state_pub = self.create_publisher(Vector3Stamped, '/amr/state', 10)
        self.create_subscription(Float32, '/amr/lane_error', self.on_raw_error, 10)
        self.create_subscription(Vector3Stamped, '/amr/lane_pose', self.on_lane, 10)
        self.create_subscription(Imu, '/amr/imu', self.on_imu, 50)
        self.create_subscription(Float32, '/amr/lane_shift', self.on_shift, 10)
        self.create_subscription(Bool, '/amr/lane_changing', self.on_changing, 10)
        self.create_subscription(
            Odometry, '/amr/diff_drive_base_controller/odom', self.on_odom, 10)
        self.get_logger().info('Kalman filter started (camera + IMU + encoders), '
                               f'lane change: {self.mode}')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odom(self, msg: Odometry) -> None:
        self.v = msg.twist.twist.linear.x

    def on_shift(self, msg: Float32) -> None:
        self.shift = msg.data

    def on_changing(self, msg: Bool) -> None:
        if self.changing and not msg.data and self.mode == 'blind':
            self.after_blind = self.filter.t or 0.0     # change done
        elif msg.data:
            self.after_blind = None
        self.changing = msg.data

    def on_imu(self, msg: Imu) -> None:
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.filter.predict(t, self.v, msg.angular_velocity.z)
        ready = self.filter.ready
        coast = self.coast
        if self.changing and self.mode == 'blind':
            coast = math.inf                # the camera is not used
        elif self.after_blind is not None and self.filter.last_lane <= self.after_blind:
            coast = math.inf                # after it: on the estimate until the camera is back
        elif self.changing and self.mode == 'coast':
            coast = CHANGE_COAST
        lost = not ready or t - self.filter.last_lane > coast
        error = math.nan if lost else self.filter.lane_error(
            self.lookahead, self.tan_half_fov, self.shift)
        self.error_pub.publish(Float32(data=error))
        if not ready:
            return
        state = Vector3Stamped()
        state.header.stamp = msg.header.stamp
        state.vector.x, state.vector.y, state.vector.z = map(float, self.filter.x)
        self.state_pub.publish(state)

    def on_lane(self, msg: Vector3Stamped) -> None:
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.changing and self.mode == 'blind' and self.filter.ready:
            return                          # blind lane change
        lane_y, lane_angle = msg.vector.x, msg.vector.y
        self.filter.update_lane(t, -lane_y * math.cos(lane_angle), -lane_angle,
                                int(msg.vector.z), trust=self.after_blind is not None)

    def on_raw_error(self, msg: Float32) -> None:
        if self.filter.t is None or self.now() - self.filter.t > IMU_TIMEOUT:
            self.get_logger().warn('no IMU: passing the camera error through',
                                   throttle_duration_sec=2.0)
            self.error_pub.publish(msg)


def main():
    rclpy.init()
    node = StateEstimator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
