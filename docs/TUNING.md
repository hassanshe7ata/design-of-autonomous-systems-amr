# Pure pursuit tuning (2026-12-04)

Default: `config/tuning_robust.yaml` (select another file with `tuning:=<name>`).

## Current model: mecanum wheels as a differential robot, 12 V 230 rpm motors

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

## Older models

The skid-steer model's `fast` / `smooth` tunings are in git commit fee21f4.
They assumed plain wheels and speeds these motors cannot reach.

## Previous robot (dummy 2-wheel + caster), kept for reference

These values no longer match the model. The old URDF is in git history
(commit 2d45bd1).

| Parameter | smooth (no overshoot) | fast (default) |
|---|---|---|
| lookahead [m] (detector + pure pursuit) | 0.60 | 0.45 |
| steer_limit [rad/s] | 1.0 | 1.5 |
| forward_speed [m/s] | 0.9634 | 0.9634 |
| slowdown | 0.5 | 0.5 |

Fixed in both: error EMA 0.8, control 20 Hz, warm-up 1.0 s,
diff-drive limits 1.0 m/s, 1.0 m/s^2, 2.0 rad/s, 5 rad/s^2.
The angular velocity limit was raised from 1.0 to 2.0 rad/s for `fast`;
`smooth` clamps itself at 1.0.

### Results (Gazebo ground truth)

The `fast` matrix was run twice; settle times agreed within 0.1 s.
`smooth` was run once on this matrix.

Settled = time and distance after first motion until the robot stays within
3 cm of the lane center. "away"/"toward" = initial yaw of 0.2 rad relative
to the lane.

| Start | smooth: settled / overshoot / lane time | fast: settled / overshoot / lane time |
|---|---|---|
| centred | - / 0 / 11.04 s | - / 0 / 11.06 s |
| y +0.1 | 0.84 s, 0.54 m / 0 / 11.10 s | 0.68 s, 0.40 m / 0 / 11.04 s |
| y +0.4 | 1.48 s, 1.04 m / 0 / 11.20 s | 0.92 s, 0.40 m / 0 / 11.40 s |
| y -0.4 | 1.48 s, 1.04 m / 0 / 11.20 s | 1.02 s, 0.49 m / 0 / 11.34 s |
| y +0.4 away | 1.56 s, 1.11 m / 0 / 11.20 s | 0.94 s, 0.45 m / 0.6 cm / 11.42 s |
| y +0.4 toward | 1.44 s, 1.00 m / 0 / 11.18 s | 1.02 s, 0.46 m / 0 / 11.38 s |
| y -0.4 away | 1.56 s, 1.11 m / 0 / 11.20 s | 0.98 s, 0.50 m / 0 / 11.34 s |
| y -0.4 toward | 1.44 s, 1.01 m / 0 / 11.22 s | 1.00 s, 0.46 m / 0 / 11.32 s |
| y +0.5 | 1.64 s, 1.12 m / 0 / 11.30 s | 0.98 s, 0.39 m / 1.1 cm / 11.60 s |
| yaw -0.3 | within 3 cm (max 1.3 cm) | within 3 cm (max 2.0 cm) |

`fast` settles sooner but, from a large offset, takes about 0.2 s longer to
finish the lane because it slows more while turning harder.

### Other candidates tried (lookahead / slowdown / steer limit)

| Values | Outcome from y = +/-0.4 |
|---|---|
| 0.50 / 0.0 / 1.0 | 1.06-1.10 s, <= 0.6 cm, lane time 11.14 s |
| 0.50 / 0.5 / 1.5 | 1.30-1.34 s, 0 cm |
| 0.45 / 0.5 / 1.7 | 0.88-1.66 s, <= 0.5 cm |
| 0.45 / 0.3 / 1.5 | 0.82-1.66 s, up to 6 cm |
| 0.45 / 0.3 / 2.0 | 1.68-2.04 s, up to 5 cm |
| 0.40 / 0.5 / 1.5 | 1.40-2.02 s, up to 4 cm |
| 0.40 / 0.5 / 2.0 | loses the lane and stops in 2 of 3 cases |
| 0.35 / 0.5 / 2.0 | loses the lane and stops |
