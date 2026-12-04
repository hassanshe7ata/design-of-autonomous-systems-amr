# AMR Project — Status (2026-12-04)

## Task 1 (lane following): working in simulation

| Start condition | pure_pursuit | two_loop | pid |
|---|---|---|---|
| centred | 0.2 cm | 0.3 cm | 0.2 cm |
| yaw +0.1 rad | 0.6 cm | 3.4 cm | 5.6 cm |
| yaw -0.15 rad | 0.6 cm | 5.8 cm | 8.0 cm |
| offset 5 cm | 5.0 cm | 5.7 cm | 5.0 cm |
| offset 5 cm, yaw -0.1 rad | 5.0 cm | 5.1 cm | 5.0 cm |

Values are the maximum lateral offset from ground truth. All 15 runs covered
the lane with 0 tape touches in about 11.3-11.5 s (one run per cell).

## Fixed

- **start_yaw wrong-direction bug:** the caster used `<mu>`, which Gazebo
  ignored, so it dragged. Now `<mu1>`/`<mu2>` = 0.
- **Environment:** `package.xml` lacked the `ament_cmake` build type export.
- **Double robot / jumping poses:** leftover `gz sim` processes. Use `./stop.sh`.

## Added

IMU, ground-truth topic, `two_loop_controller.py`, `evaluate_run.py`,
`env.sh`, `build.sh`, `stop.sh`, `camera.sh`, git repository (local).
Branch `rewrite-ground-plane` keeps an unused alternative detector/controller.

## Open

- Task 1 requires camera **and IMU**: only `two_loop` uses the IMU. The
  default `pure_pursuit` does not.
- Task 2, obstacle sensor, wheel-encoder localization write-up, hardware.
- README, report, video, responsibility sheet.
- URDF absolute config path.
