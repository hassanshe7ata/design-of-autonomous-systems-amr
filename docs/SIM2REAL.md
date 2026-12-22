# Sim-to-real: moving both missions onto the real robot

Everything below was developed and tuned in Gazebo only. This document lists
what the real robot must provide, what the simulation assumed, how to measure
each assumption, and where to put the measured value.

Paths are relative to `src/amr_robot/`. Run `./build.sh` after editing.

## 1. What the real robot provides

The lane detector and pure pursuit run unchanged if these topics exist.
Drivers written (not yet run on the robot): `md02_driver.py` (motors and
encoders), `mpu6050_driver.py`, `hcsr04_driver.py`, camera through
`camera_ros`; started by `launch/robot.launch.py` / `./robot.sh`, with
parameters in `config/robot_hw.yaml` (docs/COMMANDS.md, "Real robot").

| Topic | Type | Direction | Needed |
|---|---|---|---|
| `/amr/camera` | `sensor_msgs/Image`, `rgb8` or `bgr8`, 640x480, 30 Hz in sim | camera driver publishes | yes |
| `/amr/diff_drive_base_controller/cmd_vel` | `geometry_msgs/TwistStamped`, 20 Hz | motor side subscribes | yes |
| `/amr/imu` | `sensor_msgs/Imu` (gyro z in rad/s), 100 Hz in sim | IMU driver publishes | yes (Kalman filter) |
| `/amr/diff_drive_base_controller/odom` | `nav_msgs/Odometry`, 50 Hz | from wheel encoders | yes |
| `/amr/range` | `sensor_msgs/Range`, 15 Hz, inf = no echo | ultrasonic driver publishes | Mission 2 |

- **Motor side.** Either a `ros2_control` hardware interface for your motor
  driver (keeps `diff_drive_controller`, its limits and its odometry), or a
  small node that converts `cmd_vel` to two wheel speeds:

      half = 0.5025 / 2            # effective half track, calibrate (3.2)
      left  = (v - w * half) / 0.0394   # rad/s, both left wheels
      right = (v + w * half) / 0.0394   # rad/s, both right wheels

  A custom node must also limit acceleration (sim: 1.0 m/s^2, 10 rad/s^2) and
  stop the motors if no command arrives for 0.5 s.
- **A hardware launch file.** `mission1.launch.py` is simulation only. The real
  one starts the drivers, `lane_detector.py`, `state_estimator.py` and
  `pure_pursuit_controller.py` (with `error_topic:=/amr/lane_error_filtered`),
  all with `config/tuning_robust.yaml` and `use_sim_time: false`.
  Mission 2 additionally starts `obstacle_detector.py`, `lane_manager.py` and
  sets `two_lane: true` on the lane detector.
- **Motors need encoders:** Mission 2 measures the lane change with odometry,
  and the course rules require wheel encoders.
- **Not run on hardware:** `imu_noise.py`, `ultrasonic_sim.py`,
  `evaluate_run.py`, the Gazebo bridge.

### Motor driver and IMU (from the old firmware)

The motor driver is the Hiwonder MD02 four-channel encoder board (I2C address
`0x34`). The old robot drove it from an ESP32, with an MPU6050. The board itself
is not modelled in the simulation; only the motor speed and torque limits are.

| Register | Use in the old code |
|---|---|
| `0x14` | motor type, write 3 |
| `0x15` | motor phase, write 0 |
| `0x33` | closed-loop speed, 4 x int8, encoder pulses per 10 ms |
| `0x3C` | total encoder counts, 4 x int32 little endian; write zeros to reset |

    register value = wheel_rad_s * ticks_per_wheel_rev / (2 * pi * 100)

- Encoder: **1980 pulses per wheel turn** (as in the old code). So register
  value = 3.15 * wheel rad/s (52 at 16.5 rad/s, 69 at 22 rad/s, limit 127) and,
  with 39.4 mm wheel radius, 0.125 mm of travel per pulse. The old code had 80 mm
  wheels; use the real wheel radius of this robot. Confirm the count by turning
  a wheel ten times by hand: about 19,800 counts.
- Motor order: M1 front left, M2 front right, M3 back left, M4 back right.
  Driving as a differential robot, with `L` and `R` the forward speeds of each
  side: write `{+L, -R, -L, +R}`, and read odometry from the same signs. This
  matches forward `{1, -1, -1, 1}` and the turn vectors in
  `Autonomous_Motions_MPU.ino` (`base.cpp` differs). Check every sign with the
  wheels off the ground.
- Current motors: GA25-370 with encoder, 12 V, 210 rpm. The speed data in the
  old project is from different motors: there the speed stopped rising at about
  20 pulses per 10 ms. Confirm in 3.1 that the board does not cap there with the
  new motors: with 1980 pulses per turn it would mean only 6.4 rad/s (0.29 m/s)
  instead of 16.5. The simulation still passed both missions at 7.4 rad/s.

**Connection (decided):** the Pi talks to the motor driver and the MPU6050
directly over I2C, with one Python driver node per device and no ESP32. Check
that the driver board's I2C lines are 3.3 V safe before wiring.

The filter needs only the raw gyro (not the DMP yaw of the old code). Calibrate
or leave the robot still for a few seconds at start: the filter then learns the
gyro bias.

## 2. Assumptions in the simulation

| Item | Simulated | Source | Check | Where to change |
|---|---|---|---|---|
| Effective track (turning) | 0.5025 m (multiplier 2.258) | geometry, ideal rollers | 3.2 | `config/amr_diff_drive.yaml`; `EFFECTIVE_TRACK` in `scripts/pure_pursuit_controller.py` |
| Wheel radius | 0.0394 m | 4 floor runs of 4.5 m, 2026-12-19 (80-82 mm diameter by ruler; CAD 92 mm is wrong) | 3.3 | same two files (`WHEEL_RADIUS`) |
| Slip the encoders cannot see | turns 1.28 deg/m left; slides 2.6 cm/m right at 0.3 m/s, about 0 at full speed (so `side_slip` is 0) | 3 floor runs and 2 missions, 2026-12-19; not in the simulation | 3.2 | `yaw_slip` (driver), `side_slip` (driver, Kalman filter, controller) in `config/robot_hw.yaml` |
| Gyro yaw control | `yaw_kp` 0.8, `yaw_ki` 2.5 | simulated motors with uneven top speeds; check on the floor (wobble: halve both, 0 = off) | - | `config/robot_hw.yaml`; every mission writes `log/run_<date>.csv` |
| Top wheel speed under load | sim: 16.5 rad/s; real: 22.0 (no-load speed, so `forward_speed` sets the speed) | assumed, 75 % of 210 rpm | 3.1 | `MAX_WHEEL_SPEED`, or parameter `max_wheel_speed` |
| Motor stall torque | 0.44 N m | 4.5 kg cm from the motor listing | 3.1 | URDF `<limit effort>` |
| Motor response | follows commands almost instantly | idealised | 3.4 | acceleration limits |
| Motor deadband, differences between motors | none | not modelled | 3.4 | motor driver |
| Floor grip, roller slip, vibration | smooth sphere, no sideways slip loss | not modelled | 3.2 | multiplier |
| Total mass | about 3.7 kg | CAD | weigh it | URDF inertials |
| Camera position | 0.12 m ahead of centre, 0.30 m high (printed holder, lens 70 mm above the 0.23 m roof) | design choice | 3.5 | `camera_x`, `camera_z` in `config/camera.yaml` (sim and field); URDF |
| Camera tilt | 0.45 rad down | design choice | 3.5 | `camera_pitch` in `config/camera.yaml` (sim and field); URDF |
| Horizontal field of view | 0.934 rad (53.5 deg, Pi Camera v1.3), no distortion | datasheet, ideal pinhole | 3.5 | `camera_hfov` in `config/camera.yaml` (sim and field); URDF |
| Image delay | nearly zero; 0.1 s tested | camera wired to the Pi | 3.6 | tuning |
| Tape | sim: 5 cm wide, 45 cm centre to centre; field: 2 cm tape, 40 cm gap (42 cm centre to centre), black | course track; measured | measure | `lane_width`, `tape_width` in `config/camera.yaml`; spacing learned within `spacing_tol` |
| Floor and light | sim: black tape on dark red; field: black tape (home test: green, `config/camera_home.yaml`) | simulation world | 3.7 | `brightness_threshold` in `config/camera.yaml` (sim and field) |
| IMU noise | heading 0.02 rad, gyro 0.01 rad/s, bias 0.01 rad/s | assumed MPU6050 class | 3.8 | filter covariances; `scripts/imu_noise.py` |

## 3. Measurements, in this order

Do 3.1 to 3.4 with the wheels off the ground first.

### 3.1 Motors and wiring
- Each wheel turns forward for a positive command; left and right not swapped.
- Rollers form an **X seen from above**. The other arrangement barely turns.
- With a charged and a nearly empty battery, full command, **on the floor**:
  measure wheel speed (encoder or timed distance / 0.0394). Set
  `max_wheel_speed` about 5 % below the lower value.
- Check that the motor driver and battery can supply four motors starting
  together (similar motors stall at 1.2 to 1.8 A each; check yours).

### 3.2 Turn rate (most important)
**Do it at the first floor session, before any lane test.** Mecanum rollers
slip, so the robot turns more slowly than the wheels suggest. The motor driver
and the odometry use `effective_track` (0.5025 m, the simulated value) to
turn `w` into wheel speeds and wheel distances into a heading. If it is
wrong, every steering command and the odometry heading are wrong by the
same factor.

Measure against the **gyro**, not against the odometry: the odometry yaw is
computed with the same `effective_track` and can only confirm it. The gyro
measures the real rotation; where the IMU sits on the robot does not matter
for this (only that it is flat).

**`./robot.sh calibrate`** does 3.3 and 3.2 together, in 5 m of floor. Robot
standing still at the start. Measure everything at the robot's centre, halfway
between the axles.

1. **Out:** centre on mark A, pointing along a straight line on the floor, Enter.
   It drives 4.5 m by odometry at 0.3 m/s, heading held with the gyro. Type
   where the centre stopped: along the line from A, and sideways (+ = left,
   - = right, seen from A).
2. **Left turn and back:** Enter. It turns 180 deg and drives 4.5 m back. Type
   the same two distances (along is negative behind A).
3. **Right turn:** Enter. It turns 180 deg to face the start direction again.

Out and back each give a wheel radius (`old * measured / odometry`). The sideways
miss at B gives `side_slip`, gyro against encoders `yaw_slip` (both invisible
to the encoders; seen on the real robot on 2026-12-19). The angle between the two
ways gives `gyro_scale` (1 deg = 8 cm); both turns then give
`effective_track`. Results are printed and appended to
`log/floor_calibration.txt`: put `wheel_radius`, `effective_track` (and
`gyro_scale` if off by more than 2 %) into `config/robot_hw.yaml`; also
`WHEEL_RADIUS` / `EFFECTIVE_TRACK` in `scripts/pure_pursuit_controller.py`; for
the simulation the multiplier = effective_track / 0.2225 in
`config/amr_diff_drive.yaml` (section 6). Run it again with the new values: the
odometry should match the tape within 2 %, left and right within 5 %.
Options: `DISTANCE=3`, `STRAIGHT_SPEED=0.5`, `SPEED=0.8 ./robot.sh calibrate`.

### 3.3 Wheel radius
Part of `./robot.sh calibrate` (3.2, straight run). Also note the sideways
drift: more than a few cm over 2 m means unequal motors or uneven roller
contact: fix that before tuning.

### 3.4 Response and deadband
- Find the smallest command at which each wheel starts moving on the floor.
  Wheels slow down to zero and reverse in hard corrections, so a large
  deadband needs compensation or encoder speed control (recommended).
- Step the command and time the wheel to 90 % speed. Up to about 0.1 s is
  close to the simulation.

### 3.5 Camera (calibration, in this order)
The simulated camera is ideal. The detector turns every pixel into a point on
the floor using six numbers (height, forward offset, tilt, field of view, image
size, no distortion), so each must be checked on the real camera.

1. **Mount and mode.** The holder must be rigid: vibration changes the tilt.
   Pi Camera v1.3: some 640x480 modes crop the sensor and narrow the view. Use
   a full-field mode (for example 1296x972) scaled down to 640x480, and check
   that a 1 m wide object fills the image at about 0.99 m distance.
2. **Height and forward offset.** Measure the lens centre above the floor and
   ahead of the robot centre with a ruler (1 cm is enough).
3. **Tilt (matters most).** Put a tape mark or marker 1.0 m ahead of the robot
   centre on the floor. Adjust `camera_pitch` until the detector sees it at 1.0 m.
   The simulation still passed with a tilt error of 0.03 rad, but the margin
   gets smaller; larger errors were not tested.
4. **Field of view.** Put two marks a known width apart at a known distance and
   compute the angle, or take it from the checkerboard in the next step.
   Set `camera_hfov` in `config/camera.yaml` (the detector, the filter and
   the controller read it from there).
5. **Lens distortion.** Calibrate with a printed checkerboard
   (`camera_calibration`). Do it if the tapes look bent in `/amr/camera_debug`,
   especially near the image edges. If yes, feed **undistorted** images to the
   detector. The tapes at the edges matter in the start-up case, when the
   robot is 40-50 cm off centre.
6. **Write the values** into section 7, into `config/camera.yaml`, and into the
   URDF camera (`camera_joint`, `horizontal_fov`) so the simulation matches (section 6).

- Verify with the robot standing still on the track:

      ros2 topic echo /amr/lane_pose

  | Place the robot | Expected `vector.x` | Expected `vector.y` |
  |---|---|---|
  | centred, straight | 0.00 | 0.00 |
  | 10 cm left, straight | -0.10 | 0.00 |
  | 10 cm left, turned 0.1 rad left | -0.10 | -0.10 |

  `vector.z` should be 2 (both tapes). Aim for 1.5 cm and 0.03 rad. A constant
  angle or offset error means camera pose or centring is wrong.

### 3.6 Delay
Measure from a real event to the wheel command (for example film a screen
clock and the debug image). Both missions passed in simulation with 0.1 s of
camera delay; the Kalman filter compensates it using the image time stamp, so
the camera driver must stamp images at capture. If the robot weaves, raise
`lookahead` and lower `forward_speed`.

### 3.7 Light and floor
- Run `./camera.sh` and look at the whole lane: accepted tapes are marked.
- The detector calls a pixel tape if its brightest colour channel is below
  `brightness_ratio` x the floor brightness around it (`floor_window` px), or
  below a fixed `brightness_threshold` when the ratio is 0.
- Field (calibrated 2026-12-21 from a camera frame of the field, shiny granite
  under ceiling lights): the reflections make a bright band down the middle
  (floor 150-180 there, 110-130 at the sides). Tape against the local floor:
  0.25-0.4 up to 0.6 m ahead, 0.35-0.55 at 0.6-0.9 m, 0.55-0.8 at 1-1.5 m
  (glossy tape looks grey far away). Settings: `brightness_ratio` 0.70,
  `floor_window` 72, `max_distance` 1.5 m (walls and objects farther away
  joined both tapes into one rejected blob). Ratio 0.5-0.75 all read the lane.
  Tests on that frame (light x0.5 to x1.6, light falling off +-35 %, stronger
  reflections, glare spots, camera noise, robot +-5 cm / +-10 deg, drifting
  runs): lane within 1.5 cm and 1.5 deg in all of them.
- 18 more field frames (robot in many places and angles, up to 35 deg turned):
  - glare splits the far tape into short pieces; pieces on one line are joined
    (each piece >= 0.08 m, the joined tape >= 0.20 m);
  - only lines parallel to the longest one are used (dark streaks on the wall
    skirting are not);
  - Mission 2 matches the lanes beside the robot, not at the lookahead point;
  - camera_pitch 0.426 (was 0.45) makes both tapes parallel in all frames.
  Result: lane found in 18/18 in both missions, the two missions agree.
- Mission 1 on the two-lane track keeps the lane the robot starts in.
- Fix exposure and white balance if the camera allows. Avoid glare on the tape,
  and use a short exposure so the lines do not blur.
- Check the detector keeps up: `ros2 topic hz /amr/lane_error` should match
  the camera rate (at least 15 Hz).

### 3.8 IMU
- Record 60 s standing still: gyro mean = bias, gyro standard deviation =
  noise, heading change = drift.
- Record again with motors running: vibration usually dominates.
- Check signs: turning left gives positive `angular_velocity.z`.
- Put the noise into the `state_estimator` parameters: `q_theta` (gyro noise),
  `q_bias`, `q_d`; camera noise from `/amr/lane_pose` standing still goes into
  `sigma_d`, `sigma_theta`.

### 3.9 Ultrasonic (Mission 2)
- Mounted in simulation 0.165 m ahead of centre, 0.12 m high, facing forward,
  about 15 deg beam. Sensor: HC-SR04 type; its echo is a 5 V signal: use a divider on 3.3 V boards.
- Record readings against a ruler from 0.2 to 2 m, with a cardboard box and a
  soft bag. Soft or angled surfaces may give no echo at all.
- With the robot on the empty track, there must be no reading under 1.5 m. Floor
  or tape echoes mean the sensor is tilted or too low.
- The change starts at 1.3 m (`trigger_distance`); the box must be detected
  reliably from at least 1.5 m. `lane_manager` logs each state change with the
  trigger distance and travel, and every ignored reading with the reason.
- Mission 2 state machine (`lane_manager.py`, 2026-12-21, second version):
  START -> SWITCH_LEFT -> SWITCH_RIGHT, any state -> IDLE on hold / emergency
  stop. Field CSVs showed the HC-SR04 reading the floor at 0.65-1.0 m all the
  time while a real box reads a steady track position, so `obstacle_detector`
  drops readings under 1 m and takes the median of 10; the change triggers
  under 1.5 m. A change is latched until the IMU heading is back under 5 deg
  (Gazebo: ~1.4 m after the start, 29 deg peak), then 0.5 m before the next.
- 2026-12-21 field runs: the state machine triggered at 1.43-1.50 m every
  time, but with the 0.7 m change the robot turned to 32-45 deg (Gazebo 29),
  the camera lost the tapes for 1.5-3 s, then took the wrong tape (half-lane
  jump) and steered at the tape. Only the run that peaked under 30 deg made
  it. Now trigger 2.0 m + change 1.2 m: Gazebo peak 24 deg, boxes cleared by
  13-16 cm, also with boxes 2.5 m apart (field: about 2.9 m). The sensor
  tracks a box from about 2.3 m on the field.
- The median filter alone is not enough at 2.0 m: in 3 of 6 field runs
  echoes at 1.8-2.0 m would have triggered 0.6-1.6 m early. Now a reading
  only counts if travel + distance - speed x 0.3 s (median lag) is within
  1.3 m of the expected box (4 m, 8 m; boxes are placed +-1 m). Gazebo:
  boxes at 3.0/3.2/4.0/4.8/5.0 m (second 4 m later) all cleared by 12-16 cm,
  position estimate within 0.12 m.
- Ultrasonic now 25 Hz (the module holds echo ~38 ms with no echo: the
  limit). Median window: 20 was tested and rejected (Gazebo field model +
  0.2 s command delay: triggers 0.15-0.3 m later, once hit box 2); 10 at
  25 Hz cleared boxes at 3/4/5 m (second 4 m later) by 16-20 cm.
- Run CSV columns added: range_cm (raw sensor), lane_state (0 START,
  1 SWITCH_LEFT, 2 SWITCH_RIGHT, 3 IDLE), tapes, camera_ok, lane_ok; rows are
  now written while the lane is lost too (lane_ok 0), so gaps are visible.
- Gazebo field mode (mission2.launch.py): ultrasonic_model:=field (default)
  and cmd_delay:=0.2 reproduce the field overshoot (39 deg). Gazebo does NOT
  reproduce the camera losing the tapes at that angle: its image is clean.
  The floor/stray echo rates of the field model are estimates; calibrate
  them from range_cm in the next field CSVs.
  The run CSV now has `obstacle_cm`, `lane_shift_cm`, `stop` columns.
- Blind lane change (2026-12-22, default lane_change:=blind): during a change
  the state estimator ignores the camera and slides the robot over on IMU +
  encoders; afterwards the detector matches the tapes to the estimate (not to
  the stale last camera position), which prevents the wrong-tape relock.
  blind_above:=20 (test) makes Gazebo lose the tapes like the field:
  lane_change:=camera stalls mid-change (3.4-3.5 m, as on the field), blind
  and coast (backup flag, 1.5 s without camera) both finish. A false 5 cm/m
  side slip in the estimator (7 cm error at handover) still cleared 10 cm and
  the camera took over cleanly.
- Speed: a lane change costs time mostly because turning takes wheel speed.
  Gazebo, 0.2 s delay, 10 m: no boxes 13.1 s; change 1.2 m 14.4 s; 1.5 m
  14.1 s; 1.8 m 13.9 s but only 5 cm clearance (change ended past the box).
  Now trigger 2.3 m, change up to 1.6 m, shortened so it ends 0.4 m before
  the box (distance corrected for the median lag), no pure pursuit slowdown
  during the change: 14.0-14.2 s, 15-20 cm clearance at boxes 3/4/5 m.
- One forward sensor cannot see whether the other lane is free.

## 4. Driving it, step by step

Change one thing at a time. Keep a hand near the power switch.

| Step | `forward_speed` (share of top speed) | Pass when |
|---|---|---|
| 1. Wheels off the ground, move a tape pattern under the camera | 1 | wheels steer towards the lane; stop when tapes are hidden |
| 2. Centred on the track | 0.4 | full lane, no tape touched |
| 3. 10 cm, then 20 cm, then 40 cm off centre | 0.4 | settles without weaving |
| 4. Repeat step 3 | 0.7 | same |
| 5. Repeat step 3 | 1 | same |

### Top speed and battery

| | Speed | Time to 10 m |
|---|---|---|
| Measured 2026-12-19, battery not freshly charged | 0.70 m/s | about 15 s |
| **Measured 2026-12-21, charged** (6 runs, `forward_speed:=1`) | **0.76 m/s** cruise, 4 m in 5.4 s | **about 13 s** (estimate, 4.5 m driven) |
| Rated, no load: 210 rpm x 39.4 mm radius | 0.87 m/s | not reached on the floor |

`forward_speed:=1` = everything the motors give; the driver learns the speed
they reach.  `top_speed_start` (0.74 m/s in `config/robot_hw.yaml`) is what
`forward_speed` below 1 is a share of.

### Look-ahead at full speed (2026-12-21, home track, charged)

| `lookahead` | Runs | Heading swing (sd) | Worst off centre | Wobble |
|---|---|---|---|---|
| 0.45 | 4 | 1.5 deg | 2.2 cm | one cycle per 1.5 s |
| 0.5 | 1 | 1.0 deg | 1.8 cm | 1.8 s |
| **0.55** (robot default) | 2 | **0.7 deg** | 1.7 cm | too small to measure |

Same speed in all. With 0.55 it rode about 0.5 cm right of centre, and it
recovered from a crooked start (about 10 cm, 10 deg; log not read).

The simulation now matches (config/tuning_robust.yaml: look-ahead 0.55, wheels
19.3 rad/s = 0.76 m/s).  Gazebo, 2026-12-21: straight start 10 m in 13.4 s;
40 cm off centre within 3 cm after 2.1 s, overshoot 0.9 cm; 19 deg crooked
within 3 cm after 1.7 s; Mission 2 at least 15 cm between body and boxes.
Gazebo has neither the driver's gyro control nor its learned speed limit.

### I2C bus dropping out at full speed (2026-12-21)

In one run at full speed the motor board (0x34) and the MPU6050 (0x68) stopped
answering together after 3.2 m and stayed away until the motor power was
switched off and on; they also vanish whenever the motor power is off.  Most
likely the motor board's supply dips or resets under full current and pulls
the shared bus down with it.  Before an earlier run one read returned a count
4 million pulses off, which ended a mission at 2.6 m; the driver now drops such
reads.  Not fixed in hardware yet:

- steady supply for the motor board's logic, a 470-1000 uF capacitor at its
  power input, short power wires, one solid ground with the Pi
- I2C wires short and away from the motor wires
- before every run: `i2cdetect -y 1` must show 34 and 68
- when the bus is gone the software cannot stop the motors: power switch

The Pi runs from a power bank: charge it before a session.

If it misbehaves:

| Symptom | Likely cause |
|---|---|
| Steers away from the lane | motor sides or signs swapped; image mirrored |
| Weaves with growing amplitude | delay (3.6), or turns more than commanded (3.2) |
| Slow to return, cuts wide | turns less than commanded (3.2), motors saturating (3.1) |
| Runs parallel to the lane with an offset | camera not centred, or wrong tilt (3.5) |
| Stops randomly | lane lost: light or threshold (3.7), vibration, motion blur |
| Does not start | only one tape visible, or heading too far off the lane |

## 5. What to compare against (simulation, default tuning)

| Case | Simulation |
|---|---|
| Full lane, about 9.8 m | about 13 s |
| 40 cm off centre | within 3 cm after 1.4 s / 0.66 m, overshoot 0.7 cm |
| 50 cm off centre | within 3 cm after 1.8 s, overshoot 0.6 cm |
| 40 cm off and 0.15 rad away | recovers |
| Mission 2 | 13.8 s, about 19 cm closest approach |

Not tested: lighting changes, lens distortion, motor deadband or mismatch,
curved or damaged tape, camera sideways position errors.

## 6. Feeding results back into the simulation

After section 3, put the measured values into the files in section 2, add the
measured delay and deadband to the simulation if they are significant, re-run
the start cases with `evaluate_run.py`, and retune there before the next track
session. Keep a short log: date, battery level, values changed, result.

## 7. Measured values

| Quantity | Simulated | Measured | Date |
|---|---|---|---|
| Wheel speed under load [rad/s] | 16.5 | | |
| Turn multiplier (effective_track / 0.2225) | 2.258 | | |
| Wheel radius [m] | 0.0394 | 0.0394 | 2026-12-19 |
| Camera x / z / tilt | 0.12 / 0.30 / 0.45 | | |
| Camera horizontal FOV [rad] | 0.934 | | |
| Lens distortion (checkerboard) | none | | |
| End-to-end delay [s] | ~0 | | |
| Brightness threshold | 60 | | |
| Gyro bias / noise [rad/s] | 0.01 / 0.01 | | |
| Total mass [kg] | 3.7 | | |
