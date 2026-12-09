#!/usr/bin/env python3
"""PID lane controller: lane error -> wheel commands (M2 control).

Subscribes:
    /amr/lane_error   std_msgs/Float32  (normalized -1..1, from
                      lane_detector.py: >0 means the lane is to the
                      RIGHT of the image center)
Publishes:
    /amr/diff_drive_base_controller/cmd_vel  geometry_msgs/TwistStamped

Control law (runs at CONTROL_RATE Hz on the node clock):
    steer = -(Kp * e + Ki * integral(e) + Kd * de/dt)
    linear.x = FORWARD_SPEED * (1 - SLOWDOWN * |e|)

    e > 0 (lane right of center)  ->  steer < 0  ->  turn right
    e < 0 (lane left of center)   ->  steer > 0  ->  turn left

dt for the D/I terms is measured from the previous control tick and
clamped to [0.5, 2]x nominal so a delayed timer cannot explode the
derivative.  Any stop path (stale topic, non-finite error) resets the
EMA filter and derivative baseline so the first frame after reacquire
starts clean instead of kicking the steering.

If no lane error arrives for STALE_TIMEOUT seconds the robot stops
(cmd_vel_timeout in the controller is a second safety net).  The
detector publishes NaN when the lane is LOST (tape not visible for
several frames) -> the robot stops as well.
"""

import math
import time

from geometry_msgs.msg import TwistStamped
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32

# --- gains -----------------------------------------------------------
# Plant (small-angle): y' = v*theta, theta' = steer, e ~= 2*y
#   -> omega_n = sqrt(2*Kp*v), zeta = Kd*v/omega_n
# Kp=0.8/Kd=0.2 gave zeta ~ 0.05: oscillation grew until the robot
# left the lane (run 11). These gains give zeta ~ 0.27 (omega_n 0.3).
Kp = 0.63  #0.45   # proportional gain [rad/s per unit normalized error]
Ki = 0.005 #0.004  #0.0     # integral gain (disabled initially to avoid windup)
Kd = 1.20    #0.8     # derivative gain [rad/s per (unit/s)]
FORWARD_SPEED = 0.9634    # m/s cruise speed when centered
SLOWDOWN = 0.5         # reduce speed by up to 50 % at full lane error

# --- signal conditioning --------------------------------------------
# The vision error jumps when tape detection drops out / re-acquires;
# a raw derivative at 20 Hz turns those jumps into violent steer kicks.
ALPHA_P = 0.80        # EMA factor for the error used in the P term
ALPHA_D = 0.80         # EMA factor for the derivative (extra smoothing)
STEER_LIMIT = 1.0  #0.5 # rad/s clamp on angular.z (diff-drive safe) #max should be 24
WARMUP_TIME = 1.0      # s: hold zero cmd while the spawn drop settles

CONTROL_RATE = 20.0    # Hz -> 50 ms control tick (PID loop)
STALE_TIMEOUT = 0.5    # s without an error -> stop


class PidController(Node):
    def __init__(self):
        super().__init__('pid_controller')

        self.error = 0.0
        self.last_error_time = None
        self.integral = 0.0
        # Filtered-error state (see ALPHA_P / ALPHA_D above)
        self.e_f = 0.0
        self.prev_e_f = 0.0
        self.de_f = 0.0
        self.prev_time = None
        self.start_time = time.monotonic()

        self.create_subscription(Float32, '/amr/lane_error', self.on_error, 10) # Subscribe to the lane error topic
        self.cmd_pub = self.create_publisher(
            TwistStamped, '/amr/diff_drive_base_controller/cmd_vel', 10)
        self.create_timer(1.0 / CONTROL_RATE, self.on_timer)

        self.get_logger().info(
            f'PID controller started (Kp={Kp}, Ki={Ki}, Kd={Kd}, '
            f'v={FORWARD_SPEED} m/s)')

    def on_error(self, msg: Float32) -> None:
        self.error = float(msg.data)
        self.last_error_time = time.monotonic()

    def _reset_filter_state(self) -> None:
        """Clear EMA / derivative / integral state after a stop.

        Called on every stop path (warmup is handled separately — it
        never runs the filter).  Without this, the first valid frame
        after a lane-loss gap would differentiate against a stale
        baseline and kick the steering.
        """
        self.e_f = 0.0 # Reset the filtered error to zero
        self.prev_e_f = 0.0 # Reset the previous filtered error to zero
        self.de_f = 0.0 # Reset the derivative to zero
        self.prev_time = None # Reset the previous time to None so that the next dt calculation is nominal
        self.integral = 0.0

    def on_timer(self) -> None:
        now = time.monotonic() # Get the current time in seconds since an arbitrary point (monotonic clock)
        cmd = TwistStamped() # Create a new TwistStamped message for the command
        cmd.header.stamp = self.get_clock().now().to_msg() # Set the timestamp of the command to the current time
        cmd.header.frame_id = 'odom' # Set the frame of reference for the command to 'odom' (odometry frame)

        # Warmup: stay quiet while the robot settles after the spawn drop
        if now - self.start_time < WARMUP_TIME:
            self.cmd_pub.publish(cmd)
            return

        # Safety: no fresh lane error -> publish zero velocity
        if (self.last_error_time is None
                or now - self.last_error_time > STALE_TIMEOUT):
            self._reset_filter_state()
            self.cmd_pub.publish(cmd)
            return

        # Lane LOST / bad sample (NaN or ±inf) -> stop immediately.
        # math.isfinite rejects both NaN and inf; the detector only
        # emits NaN today but this is cheap defence in depth.
        if not math.isfinite(self.error):
            self._reset_filter_state()
            self.cmd_pub.publish(cmd)
            return

        # Measured dt from the previous control tick.  Clamp to
        # [0.5, 2]x nominal: a delayed/missed timer tick must not turn
        # the derivative into a kick, and a tiny dt must not blow it up.
        nominal_dt = 1.0 / CONTROL_RATE
        if self.prev_time is None:
            dt = nominal_dt
        else:
            dt = now - self.prev_time
            dt = max(0.5 * nominal_dt, min(2.0 * nominal_dt, dt))

        # P path: low-pass the raw error (reduces quantization jitter)
        self.e_f += ALPHA_P * (self.error - self.e_f)

        # D path: derivative of the FILTERED error, then low-pass again
        # so a single bad detection cannot kick the steering.
        if self.prev_time is None:
            de = 0.0
        else:
            de = (self.e_f - self.prev_e_f) / dt
        self.de_f += ALPHA_D * (de - self.de_f)
        self.prev_e_f = self.e_f
        self.prev_time = now

        # Integral with simple anti-windup (clamp)
        if Ki > 0.0:
            self.integral = max(-2.0, min(2.0, self.integral + self.e_f * dt))
        else:
            self.integral = 0.0

        # Calculate the steering command
        steer = -(Kp * self.e_f + Ki * self.integral + Kd * self.de_f)
        steer = max(-STEER_LIMIT, min(STEER_LIMIT, steer))

        speed = FORWARD_SPEED * (1.0 - SLOWDOWN * abs(self.e_f))

        cmd.twist.linear.x = float(max(0.0, speed))
        cmd.twist.angular.z = float(steer)
        self.cmd_pub.publish(cmd)


def main():
    rclpy.init()
    node = PidController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
