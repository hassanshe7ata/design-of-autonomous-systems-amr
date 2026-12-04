# Pure pursuit tuning (2026-12-04)

Select with `tuning:=fast` (default) or `tuning:=smooth`.
Files: `src/amr_robot/config/tuning_<name>.yaml`.

## Current robot (smolGlitch, 4-wheel skid steer)

| Parameter | smooth (lower overshoot) | fast (default) |
|---|---|---|
| lookahead [m] (detector + pure pursuit) | 0.75 | 0.45 |
| slowdown | 1.0 | 1.0 |
| steer_limit [rad/s] | 1.5 | 2.0 |
| forward_speed [m/s] | 0.9634 | 0.9634 |

Drive limits: 1.0 m/s, 1.0 m/s^2, 2.0 rad/s, 20 rad/s^2 (was 5).

### Results (Gazebo ground truth, one run per case)

Settled = time and distance after first motion until the robot stays within
3 cm of the lane center. "away"/"toward" = initial yaw of 0.2 rad.

| Start | fast: settled / overshoot | smooth: settled / overshoot |
|---|---|---|
| centred | stays at 0 cm | stays at 0 cm |
| y +0.4 | 1.68 s, 0.96 m / 4.4 cm | 2.56 s, 1.90 m / 3.7 cm |
| y -0.4 | 1.68 s, 0.96 m / 4.5 cm | 2.58 s, 1.92 m / 3.7 cm |
| y +0.4 away | 1.68 s, 0.96 m / 4.4 cm | 2.66 s, 1.99 m / 3.8 cm |
| y +0.4 toward | 1.70 s, 0.99 m / 4.4 cm | 2.50 s, 1.84 m / 3.7 cm |
| yaw -0.3 | max 1.8 cm | max 3.7 cm |

Lane time (about 9.9 m) is 11.0 to 11.5 s.

A zero-overshoot setting was not found on this robot. Overshoot stayed at
about 3 cm even at lookahead 1.2-1.3 m, and those settings drifted 7 cm
(tape touch) from a 0.3 rad heading error.

Limits (fast): y = +0.4 with yaw -0.4 (toward) recovers in 1.66 s.
y = +0.4 with yaw +0.4 (away) does not start. y = +/-0.45 recovers (1.74 s).
y = +0.5 fails with `fast` (the robot turns sharply and stops after 0.14 m);
`smooth` recovers from +0.5 (2.76 s, 4.1 cm) and +0.45 (2.66 s).

Other controllers (not retuned for this robot), from y = +0.4:
`pid` settles in 4.6 s with 1.3 cm overshoot; `two_loop` in 5.5 s with
16 cm overshoot.

### Candidates tried (lookahead / slowdown / steer limit), from y = +0.4

| Values | Settled / overshoot |
|---|---|
| 0.35 / 0.8-1.0 / 2.0 | loses the lane and stops |
| 0.40 / 0.9 / 2.0 | 1.66-1.80 s / 4.7 cm |
| 0.45 / 0.8 / 2.0 | 1.74-1.86 s / 5.1 cm |
| 0.45 / 1.0 / 2.0 | 1.68 s / 4.4 cm (fast) |
| 0.45 / 0.5 / 1.5 | 1.78-1.90 s / 6.7-7.5 cm |
| 0.60 / 0.5 / 1.5 | 2.16-2.26 s / 5.6 cm |
| 0.60 / 1.0 / 1.5 | 2.10-2.18 s / 4.1 cm |
| 0.75 / 1.0 / 1.5 | 2.50-2.66 s / 3.7 cm (smooth) |
| 0.90 / 1.0 / 1.5 | 2.98-3.10 s / 3.4 cm |
| 1.20 / 1.0 / 1.5 | 2.22-3.56 s / 3.0 cm; 7 cm from yaw -0.3 |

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
