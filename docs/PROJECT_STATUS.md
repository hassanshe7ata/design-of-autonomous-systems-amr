# AMR Project — Status (2026-12-04)

## Task 1 (lane following): working in simulation

Requirement: recover from a 40 cm initial lateral shift (`start_y:=0.4`).

Controller: pure pursuit with `config/tuning_robust.yaml`. From +/-40 cm it
settles within 3 cm in 1.3 s with 0.5 cm overshoot. Tables and limits are in
`TUNING.md`. `pid` and `two_loop` remain in the repo but are not tuned or
tested on this model.

## Robot model (smolGlitch)

- Source: SolidWorks export in `urdf/Car.SLDASM` (not tracked). Meshes are
  in `src/amr_robot/meshes`; the chassis mesh is split to colour it (blue
  acrylic front and back, black elsewhere). Front = the panel with the
  speaker-style holes.
- Changed from the export: ROS axis convention; collisions are a box and
  spheres; all wheels 0.2006 kg (surplus of two 0.46 kg wheels moved to the
  chassis); camera, IMU, ros2_control and ground truth added.
- Size 27.2 cm wide (limit 30), 37 cm long. Track width (left-right wheel
  centres) 22.25 cm, wheelbase 28 cm. About 6.4 cm to each tape.
- Camera: 0.16 m ahead of center, 0.26 m high, 0.5 rad down, 80 deg HFOV.

## Mecanum wheels and motors

- Driven as a differential robot (each side commanded together). Effective
  track = wheelbase + track width = 0.5025 m; simulated turn rate matched the
  command exactly with multiplier 2.258.
- Wheels must be mounted so the top rollers form an X seen from above (the
  CAD is correct).
- Roller model: one sphere per wheel with friction only along the roller
  direction, fixed in the chassis frame. The launch file converts URDF to SDF
  to keep that frame. Spawning the URDF directly would not work.
- Motors, 12 V 230 rpm: no-load 24.1 rad/s (1.11 m/s). Assumed: 18 rad/s
  usable under load, 0.45 N m stall (no exact datasheet found).
- **Measure on the real car:** turn rate (command 1 rad/s for 10 s, then new
  multiplier = old * commanded angle / measured angle), top wheel speed,
  loaded wheel radius. Friction was not measured.

## IMU and state estimation

- `/amr/imu_raw` is ideal; `imu_noise.py` publishes `/amr/imu` with heading
  noise, drift and gyro noise (assumed MPU6050-class values; all are live
  ROS parameters).
- `lane_detector.py` publishes `/amr/lane_pose` (lane position and angle).
- `state_estimator.py` (`estimator:=true`) has the inputs wired and empty
  `predict` / `update` functions for the Kalman filter; it passes the lane
  error through.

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

- **Write the Kalman filter.** Until then pure pursuit uses only the camera,
  so the Task 1 "camera and IMU" requirement is not met.
- This PC: NVIDIA libraries were upgraded without a reboot (driver/library
  version mismatch), so Gazebo cannot render on the NVIDIA GPU until reboot.
  Results were rendered with Mesa on the Intel GPU, using a copy of the launch
  file without `--headless-rendering`.
- Task 2, obstacle sensor, wheel-encoder localization write-up, hardware.
- README, report, video, responsibility sheet.
- URDF absolute config path.
