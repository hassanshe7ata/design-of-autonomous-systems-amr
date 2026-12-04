# Pure pursuit tuning (2026-12-04)

Select with `tuning:=fast` (default) or `tuning:=smooth`.
Files: `src/amr_robot/config/tuning_<name>.yaml`.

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

## Results (Gazebo ground truth)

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

## Other candidates tried (lookahead / slowdown / steer limit)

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
