# AMR Project — Status (2026-12-04)

## Task 1 (lane following): working in simulation

Requirement: recover from a 40 cm initial lateral shift (`start_y:=0.4`).
Current tunings and results: `TUNING.md` (the table below is the `smooth` profile).

| Start (pure_pursuit) | Settled within 3 cm after | Overshoot |
|---|---|---|
| y = +0.4 / -0.4 | 1.0 m | 0.0 cm |
| y = +0.4, yaw +0.2 / -0.2 | 1.1 m / 1.0 m | 0.0 cm |
| y = -0.4, yaw +0.2 | 1.0 m | 0.0 cm |
| y = +0.5 / -0.5 / +0.6 | 1.1 - 1.2 m | 0.0 cm |
| y = +0.4, yaw -0.4 (towards lane) | 1.0 m | 0.0 cm |
| y = +0.4, yaw +0.4 (away from lane) | **does not start** | - |

Other controllers from y = +/-0.4: `pid` settles after 4.1-4.3 m (<= 1 cm
overshoot); `two_loop` settles after 4.1-4.4 m with 7-14 cm overshoot.
One run per case, ground truth from the simulator. Starting outside the lane
necessarily means crossing a tape during recovery.

## Lane detector

Dark blobs -> projected onto the floor with the known camera pose -> one line
fit per tape -> pair with 45 cm spacing -> lane point one lookahead ahead ->
`/amr/lane_error`. Camera unchanged. The camera constants at the top of
`lane_detector.py` must match the real camera on hardware, and `LOOKAHEAD`
is set per tuning profile in `config/`.

Known limit: if only one tape is visible at start-up, the side of the lane is
unknown and the robot stays stopped.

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
