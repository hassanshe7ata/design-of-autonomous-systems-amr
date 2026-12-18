# AMR Project — Status (2026-12-05)

## Checkpoint

| Area | State |
|---|---|
| Robot model, motors, sensors in sim | done |
| Mission 1, lane following | works in sim |
| Mission 2, obstacle avoidance | works in sim |
| Kalman filter (camera + gyro + encoders) | done, on by default |
| Hardware | drivers and `robot.launch.py` written, not yet run on the Pi; see `SIM2REAL.md`, `COMMANDS.md` |
| README | first version; report, video, responsibility sheet not started |

Decided: the Pi talks to the motor driver and MPU6050 directly over I2C.
Next: run the first tests on the Pi (COMMANDS.md, drive mode), take the measurements in `SIM2REAL.md`, then report and
video. Clean the password out of git history before publishing the repo.

## Task 2 (obstacle avoidance): working in simulation

Own launch file `mission2.launch.py`. `obstacle_detector` filters the front
ultrasonic, `lane_manager` ramps a lane shift over 0.7 m when an obstacle is
closer than 1.3 m, `lane_detector` tracks the three tapes and aims at the
shifted lane. No obstacle positions are built into the robot's nodes.
Result (finish = odometry x 10.44 m, rear wheels 3 cm past the lane end; the pure pursuit node stops there; it drives the last stretch blind once the tapes end): about 15.6 s, about 19 cm closest approach, no outer tape touch.
The middle tape is crossed at each lane change. Tables in `TUNING.md`.

Limits: one forward sensor cannot check that the other lane is free; the
robot assumes it starts in the right lane; walls 0.79 m outside the road.

## Task 1 (lane following): working in simulation

Requirement: recover from a 40 cm initial lateral shift (`start_y:=0.4`).
Controller: pure pursuit with `config/tuning_robust.yaml`. In Gazebo it
recovers from 40, 45 and 50 cm: from 40 cm within 3 cm after 1.4 s, 0.7 cm
overshoot. Tables in `TUNING.md`. The old `pid` and `two_loop`
controllers are in `archive/`.

## Robot model (smolGlitch)

- Source: SolidWorks export in `urdf.zip` (not tracked). Meshes are
  in `src/amr_robot/meshes`; the chassis mesh is split to colour it (blue
  acrylic front and back, black elsewhere). Front = the panel with the
  speaker-style holes.
- Changed from the export: ROS axis convention; collisions are a box and
  spheres; all wheels 0.2006 kg (surplus of two 0.46 kg wheels moved to the
  chassis); camera, IMU, ros2_control and ground truth added.
- Size 27.2 cm wide (limit 30), 37 cm long. Track width (left-right wheel
  centres) 22.25 cm, wheelbase 28 cm. About 6.4 cm to each tape.
- Camera: Pi Camera v1.3 (53.5 deg horizontal), 0.12 m ahead of center,
  0.30 m high (about 6 cm above the roof, needs a printed holder), 0.45 rad
  down.

## Mecanum wheels and motors

- Driven as a differential robot (each side commanded together). Effective
  track = wheelbase + track width = 0.5025 m; simulated turn rate matched the
  command exactly with multiplier 2.258.
- Wheels must be mounted so the top rollers form an X seen from above (the
  CAD is correct).
- Roller model: one sphere per wheel with friction only along the roller
  direction, fixed in the chassis frame. The launch file converts URDF to SDF
  to keep that frame. Spawning the URDF directly would not work.
- Motors: GA25-370 with encoder, 12 V, 210 rpm, 4.5 kg cm: no-load 22.0 rad/s
  (1.01 m/s), 0.44 N m (taken as stall torque). Assumed 16.5 rad/s usable under
  load (0.76 m/s); pure pursuit scales speed and turn rate to stay within it.
- **Measure on the real car:** turn rate (command 1 rad/s for 10 s, then new
  multiplier = old * commanded angle / measured angle), top wheel speed,
  loaded wheel radius. Friction was not measured.

## IMU and state estimation

- `/amr/imu_raw` is ideal; `imu_noise.py` publishes `/amr/imu` with heading
  noise, drift and gyro noise (assumed MPU6050-class values; all are live
  ROS parameters).
- `state_estimator.py` is a Kalman filter. State: offset from the lane,
  heading relative to the road, gyro bias. Prediction from the gyro and the
  encoder speed, correction from the camera at the time the image was taken
  (so camera delay is compensated). The IMU heading is not used: it drifts.
  Without a camera fix for 0.4 s it reports the lane as lost.

## Lane detector

Dark blobs -> projected onto the floor with the known camera pose (up to
2.8 m ahead) -> one line fit per tape -> pair with 45 cm spacing -> lane point
one lookahead ahead -> `/amr/lane_error`. In Mission 2 it tracks all three
tapes, starting in the right lane, and centres each lane between its own two
tapes, with the spacing learned from the image. The camera constants at the
top of `lane_detector.py` must match the real camera.

Known limit: both tapes of the lane must be visible at start-up.

## Fixed

- **Environment:** `package.xml` lacked the `ament_cmake` build type export.
- **Double robot / jumping poses:** leftover `gz sim` processes. Use `./stop.sh`.

## Added

IMU, ground-truth topic, `two_loop_controller.py`, `evaluate_run.py`,
`env.sh`, `build.sh`, `stop.sh`, `camera.sh`, git repository (local).

## Open

- Hardware: measurements (`SIM2REAL.md` section 3). Motors pass (signs
  measured 2026-12-18), IMU in test, camera and ultrasonic next.
- Turn calibration script for the first floor session (`SIM2REAL.md` 3.2):
  turn on the spot at 1 rad/s for 10 s, print the gyro angle, the odometry
  angle and the corrected `effective_track`.
- Localization write-up (wheel odometry is used by `lane_manager` and the
  filter).
- Report, video, responsibility sheet.
- URDF absolute config path.
