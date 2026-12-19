# Pure pursuit tuning (2026-12-04)

Default: `config/tuning_robust.yaml` (select another file with `tuning:=<name>`).

## 2026-12-05: motors GA25-370, 210 rpm (current)

URDF limits 22.0 rad/s and 0.44 N m; `max_wheel_speed` 16.5 rad/s (0.65 m/s; runs below were made with the CAD radius 0.046 m, 0.76 m/s).
Tuning unchanged. Gazebo through the launch files:

| Run | Result |
|---|---|
| Mission 1 centred | max 0.1 cm, 13.2 s drive |
| +/-40 cm | within 3 cm after 1.44 s / 0.65 m, overshoot 0.7 cm |
| +45 / +50 cm | 1.62 / 1.78 s, overshoot 0.7 cm or less |
| +40 cm, 0.15 rad away | 1.54 s, overshoot 0.8 cm |
| Mission 2 default / moved / black boxes | 13.7 to 13.8 s, closest 19.1 to 22.0 cm, no outer tape touch |

Test harness, +40 cm and Mission 2: 100 ms camera delay, camera tilt +/-0.03
rad, wheel limit 14 rad/s: 8 of 8 pass (closest approach 15 cm with the tilt
error in Mission 2).

## 2026-12-05: Pi camera, 30 cm mount, Kalman filter (230 rpm values)

Camera 0.12 m ahead, 0.30 m high, 0.45 rad down; floor searched to 2.8 m;
`slowdown` 1.0 -> 0.65. With 1.0 the forward speed was zero while the lane
error was saturated, so from more than about 42 cm the robot turned on the
spot until it lost the tapes. The sections below this one were measured with
the earlier 80 deg camera at 0.26 m.

| Gazebo run through the launch file | Result |
|---|---|
| centred | max 0.1 cm |
| +/-40 cm | within 3 cm after 1.44 s / 0.66 m, overshoot 0.7 cm |
| +/-45 cm | 1.60 s, overshoot 0.7 cm |
| +50 cm | 1.76 s, overshoot 0.6 cm |
| +40 cm, 0.15 rad away | 1.54 s, overshoot 0.7 cm |
| Mission 2, default boxes | 13.24 s, closest 19.1 cm, no outer tape touch |
| Mission 2, `obstacle1_distance:=3.5 obstacle2_distance:=7.5` | 13.22 s, 21.9 cm |
| Mission 2, black boxes | 13.22 s, 19.8 cm |

Kalman filter against camera only (measured with the earlier camera pose):
at 100 ms camera delay both pass; the filter keeps Mission 1 settle time at
the no-delay value (1.48 s against 1.62 s) and Mission 2 at 13.7 s against
14.2 s. Its offset estimate was within a few mm of ground truth.

## Mission 2: lane change

Defaults: `trigger_distance` 1.3 m, `change_length` 0.7 m, pure pursuit
`robust`.

Through `mission2.launch.py`: default (twice), black boxes, boxes at 3 and
7 m, boxes at 4 and 5.8 m all finished in 13.2 s, 19.9 to 20.1 cm closest
approach, no collision, no outer tape touch.

17 further cases at trigger 1.3 m all passed (worst approach 16 cm): moved
boxes, start offset +/-5 cm and +/-0.1 rad, range noise 3 cm with 20 % missed
echoes, turn rate 80 / 120 %, camera pitch +/-0.03 rad, cruise 0.65 m/s,
empty road.

| trigger / change length [m] | closest approach, default road |
|---|---|
| 0.65 / 0.5, 0.8 / 0.5, 0.8 / 0.7 | collision |
| 1.0 / 0.9 | 3 cm |
| 1.0 / 0.7 | 6 cm |
| 1.0 / 0.5 | 16 cm |
| 1.2 / 0.7 | 19 cm (17 of 17 cases, worst 14 cm) |
| 1.3 / 0.7 | 20 cm (**default**) |
| 1.4 / 0.9 | 20 cm |

## Earlier: mecanum wheels as a differential robot, 12 V 230 rpm motors

| Parameter | robust (default) |
|---|---|
| lookahead [m] (detector + pure pursuit) | 0.45 |
| forward_speed [m/s] | 0.8 |
| slowdown | 1.0 |
| steer_limit [rad/s] | 2.0 |
| max_wheel_speed [rad/s] | 18 (code default) |

Drive limits: 1.0 m/s, 1.0 m/s^2, 2.0 rad/s, 10 rad/s^2;
`wheel_separation_multiplier` 2.258. If a command needs more than
`max_wheel_speed`, speed and turn rate are scaled together.

### Results through the normal launch (Gazebo ground truth)

| Start | Settled within 3 cm | Overshoot |
|---|---|---|
| centred | stays at 0 cm | - |
| y +0.4 (run twice) | 1.30 s, 0.59 m | 0.5 cm |
| y -0.4 | 1.30 s, 0.59 m | 0.5 cm |
| y +0.5 | 1.50 s, 0.57 m | 0.5 cm |
| y +0.4, yaw -0.4 (toward the lane) | 1.28 s, 0.59 m | 0.5 cm |
| y +0.4, yaw +0.2 (away) | 1.28 s, 0.58 m | 0.5 cm |
| yaw -0.3 | max 1.0 cm | - |

Full lane (about 9.8 m): 12.0 to 12.6 s.

**Fails:** heading 0.4 rad away from the lane (tested at y = +0.4 and +0.2).
The robot does not get going.

### Stress test (20 runs each, all passed)

Cases y +0.45; y +0.4 yaw -0.4; yaw -0.3; y +0.4 yaw +0.2, each with: turn
rate 80 % and 120 % of commanded, camera pitch +/-0.03 rad, wheel speed
limit lowered to 14 rad/s. Run with a harness that resets the robot inside one
simulation.

| lookahead / speed / slowdown / steer | mean settle | worst overshoot or drift |
|---|---|---|
| 0.45 / 0.80 / 1.0 / 2.0 (**robust**) | 1.03 s | 1.6 cm |
| 0.45 / 0.65 / 1.0 / 1.5 | 1.16 s | 2.2 cm |
| 0.60 / 0.80 / 1.0 / 2.0 | 1.23 s | 2.7 cm |

(Means include the yaw-only case, which never leaves the 3 cm band.)
Lookahead 0.35 m loses the lane from y = +0.5. A separate `fast` profile was
dropped: nothing tried was meaningfully quicker.
