# AMR Project — Status (2026-12-04)

## Task 1 (lane following): working in simulation

Requirement: recover from a 40 cm initial lateral shift (`start_y:=0.4`).

Robot model: smolGlitch (4-wheel skid steer). With `fast`, from +/-40 cm it
settles within 3 cm in about 1.7 s with 4.5 cm overshoot. Full tables and
limits are in `TUNING.md`.

## Robot model (replaced the dummy URDF)

- Source: SolidWorks export in `urdf/Car.SLDASM` (not tracked). Meshes are
  copied to `src/amr_robot/meshes`.
- Changed from the export: frame rotated to x forward / z up; collisions are
  a box and cylinders; two wheels exported at 0.46 kg with the center of mass
  7.5 cm outside the wheel, so all wheels use 0.2006 kg and the surplus went
  to the chassis; added camera, IMU, ros2_control and ground truth.
- Size: 27.2 cm wide (limit 30), 37 cm long. Tape margin about 6.4 cm a side.
- Camera pose: 0.16 m ahead of center, 0.26 m high, 0.5 rad down, 80 deg HFOV.

## Skid steer: check on hardware

- The wheelbase (28 cm) exceeds the track (22.25 cm), so turning scrubs the
  tires. With equal friction in both directions the simulated robot did not
  turn.
- Simulation uses friction 0.3 sideways / 1.0 rolling and
  `wheel_separation_multiplier: 1.22`. Both friction values are assumptions.
  Measure the real turn rate and recalibrate; check motor torque.
- The course PDF says two DC motors, rear drive, with servo or differential
  steering. Confirm that four motors are allowed.

## Lane detector

Dark blobs -> projected onto the floor with the known camera pose -> one line
fit per tape -> pair with 45 cm spacing -> lane point one lookahead ahead ->
`/amr/lane_error`. The camera constants at the top of
`lane_detector.py` must match the real camera on hardware, and `LOOKAHEAD`
is set per tuning profile in `config/`.

Known limit: if only one tape is visible at start-up, the side of the lane is
unknown and the robot stays stopped.

## Fixed

- **start_yaw wrong-direction bug (old model):** the caster used `<mu>`,
  which Gazebo ignored, so it dragged.
- **Environment:** `package.xml` lacked the `ament_cmake` build type export.
- **Double robot / jumping poses:** leftover `gz sim` processes. Use `./stop.sh`.

## Added

IMU, ground-truth topic, `two_loop_controller.py`, `evaluate_run.py`,
`env.sh`, `build.sh`, `stop.sh`, `camera.sh`, git repository (local).
Branch `rewrite-ground-plane` keeps an unused alternative detector/controller.

## Open

- This PC: NVIDIA libraries were upgraded without a reboot (driver/library
  version mismatch), so Gazebo cannot render on the NVIDIA GPU until reboot.
  The results here were rendered with Mesa on the Intel GPU.
- Task 1 requires camera **and IMU**: only `two_loop` uses the IMU. The
  default `pure_pursuit` does not.
- Task 2, obstacle sensor, wheel-encoder localization write-up, hardware.
- README, report, video, responsibility sheet.
- URDF absolute config path.
