# AMR Project — Commands

All commands run from the project folder.

```bash
./build.sh          # build the workspace
source env.sh       # once in every new terminal (ROS + workspace + Snap fix)
./stop.sh           # kill leftover simulation processes
```

## Mission 1 (lane following)

```bash
ros2 launch amr_robot mission1.launch.py gui:=true
```

| Argument | Default | Meaning |
|---|---|---|
| `tuning` | `robust` | file `config/tuning_<name>.yaml` (see TUNING.md) |
| `estimator` | `true` | Kalman filter; `false` = camera only |
| `gui` | `false` | open the Gazebo window |
| `follow` | `true` | with `gui:=true`, the window's camera follows the robot |
| `follow_offset` | `"-0.45 0 0.3"` | follow camera position from the robot, `"x y z"` in m (x < 0 = behind, z = up), e.g. `"-0.3 0 0.2"` closer, `"-0.8 0 0.5"` further, `"0 0 1.5"` from above |
| `enable_pid` | `true` | `false` = no controller (manual drive tests) |
| `world` | `amr_world.sdf` | one lane; `two_lane_world.sdf` = the field (three tapes, two lanes) |
| `start_x` / `start_y` / `start_yaw` | `-5.22` / `0` / `0` | spawn pose: front wheels 3 cm behind the start line (lane runs x = -5 .. +5); the robot drives at full speed up to 10.3 m of odometry, then brakes and stops past the end |

Mission 1 on the field's two-lane track, starting in the left lane (it keeps
the lane it starts in):

```bash
ros2 launch amr_robot mission1.launch.py gui:=true world:=two_lane_world.sdf start_y:=0.45
```

In the one-lane world a 40 cm shift (`start_y:=0.4`) puts the robot outside
the lane; Mission 1 then takes it for the left lane of a two-lane track and
follows the left tape 21 cm away from it (right for the field, not for that
world).

## Mission 2 (obstacle avoidance)

```bash
ros2 launch amr_robot mission2.launch.py gui:=true
```

| Argument | Default | Meaning |
|---|---|---|
| `obstacle1_distance` / `obstacle2_distance` | `4.0` / `8.0` | box front faces from the start line [m] |
| `obstacles` | `true` | `false` = empty road |
| `obstacle_color` | `0.6 0.45 0.25` | box colour |
| `trigger_distance` | `2.3` | change lane when the filtered ultrasonic (readings under 1 m dropped, median of 10) is closer than this [m] |
| `ultrasonic_model` | `field` | `field`: like the real HC-SR04 on the granite (+-20 deg cone, floor echoes 0.65-1.0 m, stray echoes 1.5-2.5 m); `ideal`: narrow and clean |
| `ultrasonic_window` | `10` | median of this many readings (also on the robot) |
| `cmd_delay` | `0.0` | delay every pure pursuit command [s]; `0.2` makes Gazebo overshoot like the real robot (39 deg with the old 0.7 m change, field 32-45) |
| `change_length` | `1.6` | longest travel used for a lane change [m]; shorter after a late trigger (each change ends 0.4 m before the box) |
| `lane_change` | `blind` | `blind`: lane change on IMU + encoders, camera ignored during it; `coast`: camera used, up to 1.5 s without it; `camera`: as before (also on the robot) |
| `blind_above` | `0.0` | test: camera finds no lane while turned more than this [deg] to the tapes (the real camera loses them at 30-45); `20` reproduces the field failure with `lane_change:=camera` |
| `enable_control` | `true` | `false` = no pure pursuit |

`gui`, `tuning`, `estimator` and `start_*` work as in Mission 1. Measure a run (pass the
same obstacle distances if changed):

```bash
ros2 run amr_robot evaluate_run.py --ros-args -p mission:=2 -p duration:=35.0
```

## Supervisor UI (data + camera)

Both simulation launch files start a supervisor, rosbridge (port 9090) and a plain page,
all on localhost only. Open **http://localhost:8000** to see the numbers and
the camera picture. Switch off with `supervisor:=false`.

Data (10 Hz, `/amr/supervisor/data`, JSON; `null` = no value for 1 s):
`lane_error_filtered`, `lane_pose` (camera: lateral, angle, tapes),
`filtered_imu` (Kalman state: d, theta, gyro_bias) and `odom` (x, y, yaw,
speed from the start of the run, drifts, display only). The raw IMU is not sent.
Camera: `/amr/supervisor/camera` (JPEG 320 px wide, 5 Hz).

## Measure a run (ground truth)

Start in a second terminal right after the launch:

```bash
ros2 run amr_robot evaluate_run.py --ros-args -p duration:=30.0
```

## Watch the camera

```bash
./camera.sh         # annotated lane image in a browser: http://<robot-ip>:8080, lane status in the terminal
./camera.sh --plain # only the camera picture, no drawings (lane detection runs as usual)
./camera.sh /amr/camera   # raw camera;  ./camera.sh gui = rqt_image_view window
# the terminal also prints detection rate + center/heading jitter (vibration check)
```

## Manual keyboard driving

```bash
./drive.sh        # Mission 1 world
./drive.sh 2      # Mission 2 world (two lanes, boxes)
./drive.sh 2 start_y:=0.45 follow_offset:="0 0 1.5"   # extra launch arguments
```

Opens the world in the Gazebo window without the lane controller and reads
the keyboard in the same terminal: `w`/`x` faster forward/backward
(0.1 m/s steps), `a`/`d` turn left/right (0.3 rad/s steps), `s` or space
stop, `q` quit (also closes the simulation). The launch output goes to
`log/drive_launch.log`. The supervisor page (http://localhost:8000) works
as usual.

## Real robot (Raspberry Pi)

The Pi runs no simulation: `launch/robot.launch.py` starts the hardware
drivers and the same perception and control nodes, with
`config/robot_hw.yaml` (driver parameters) and `use_sim_time` false.

```bash
git pull && ./build.sh && source env.sh
./robot.sh mission1 [args]   # lane following
./robot.sh mission2 [args]   # obstacle avoidance
./robot.sh drive [args]      # keyboard driving (same keys as drive.sh), for tests
./robot.sh calibrate         # floor calibration, 4.5 m out and back: wheel radius, turning base, gyro (SIM2REAL 3.2)
./robot.sh stop              # all motors to zero
```

Launch output goes to `log/robot_launch.log` (`tail -f` it in a second SSH
terminal). The motors are set to zero whenever `robot.sh` ends. Keyboard
speed limit in drive mode: `MAX_SPEED` (default 0.3 m/s), e.g.
`MAX_SPEED=0.5 ./robot.sh drive`.

**Missions: controlled start.** Put the robot on the start mark, then run
the mission. The console shows which inputs are alive (`odom`, `imu`,
`camera` with the number of tapes, the obstacle distance) and the robot
stands still (the IMU measures its gyro bias meanwhile). When the lane is
found it shows `READY`:

| Key | Action |
|---|---|
| Enter | go (also: continue after a hold) |
| `s` or space | hold: stop where it is |
| `g` | go even if not ready |
| `q` | quit: ends the launch, motors to zero |

While running it shows the distance travelled and the time. Pure pursuit
brakes by itself at the finish (full speed up to 10.3 m of odometry along the lane, stopped about 0.35 m later; `finish_distance:=X` changes it).

**Field runs: start inside tmux.** Everything started from an SSH session
belongs to that session: when the connection drops, the Pi sends it a
hangup signal and `robot.sh`, the launch and all nodes end (motors stop).
The robot itself never needs the network, so start it in tmux, which keeps
running on the Pi without the connection:

```bash
tmux new -s run            # then ./robot.sh mission1
# connection lost: ssh in again, then
tmux attach -t run
```

While the connection is down there is no remote stop: the power switch is
the emergency stop.

| Argument | Default | Meaning |
|---|---|---|
| `motors` | `true` | `md02_driver.py`: cmd_vel -> MD02 board, encoders -> odom, `/amr/wheel_counts` |
| `imu` | `true` | `mpu6050_driver.py` -> `/amr/imu` (stand still 2 s at start: gyro bias) |
| `camera` | `libcamera` | `libcamera` (camera_ros), `v4l2` (v4l2_camera) or `none` -> `/amr/camera` |
| `ultrasonic` | `true` | `hcsr04_driver.py` -> `/amr/range`, 25 Hz (needs python3-lgpio) |
| `ultrasonic_window` | `10` | `obstacle_detector` median window |
| `lane_manager` | `true` | drive mode: also run the Mission 2 lane manager and two-lane detector, to debug the state machine while driving by keyboard |
| `estimator` | `true` | Kalman filter (only with camera and IMU) |
| `supervisor` | `false` | supervisor, rosbridge, page (localhost only); off by default, it takes CPU from the lane detector. Monitor with `ros2 topic echo/hz` over SSH instead |
| `wait_for_go` | `true` | missions: pure pursuit holds still until Enter in the console |
| `forward_speed` | `1.0` | mission cruise speed as a share of the top speed: `1` = all the motors give, `0.5` = half. Below 1 it is a share of `top_speed_start` (0.74 m/s, `config/robot_hw.yaml`) |
| `lookahead` | `0.55` | look-ahead distance [m] for lane detector, Kalman filter and pure pursuit; the simulation uses the same 0.55 (`config/tuning_robust.yaml`) |
| `tuning`, `trigger_distance`, `change_length`, `lane_change` | as in simulation | `lane_change:=coast` or `camera` to compare with the default blind lane change |

A device that is switched off or whose package is missing is skipped; the
launch prints `not started: ...`. On the Pi `env.sh` keeps ROS traffic on the
Pi itself (`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`), so other robots on the
network cannot drive this one. Use a second SSH terminal (with
`source env.sh`) for `ros2 topic echo`. For the supervisor page (`supervisor:=true`), connect with
a tunnel and open http://localhost:8000 on the laptop:

```bash
ssh -L 8000:localhost:8000 -L 9090:localhost:9090 <user>@<pi>
```

### Pi Camera on Ubuntu (once per Pi)

Ubuntu's libcamera has no Raspberry Pi support (`cam -l` lists nothing, `No
IPA found`), and `ros-jazzy-camera-ros` uses it. Build the Raspberry Pi
libcamera, then camera_ros against it in `~/camera_ws` (env.sh sources it).
`/boot/firmware/config.txt`: `camera_auto_detect=0` and `dtoverlay=ov5647`
(Pi Camera v1.3). Check first that the kernel sees the sensor:
`dmesg | grep -i ov5647`.

```bash
# 1. Raspberry Pi libcamera -> /usr/local (about 20 min on a Pi 4)
sudo apt install -y git meson ninja-build pkg-config cmake libyaml-dev \
  python3-yaml python3-ply python3-jinja2 libgnutls28-dev openssl libdw-dev \
  libudev-dev libevent-dev
git clone https://github.com/raspberrypi/libcamera.git ~/libcamera
cd ~/libcamera
meson setup build --buildtype=release -Dpipelines=rpi/vc4 -Dipas=rpi/vc4 \
  -Dv4l2=true -Dgstreamer=disabled -Dtest=false -Dlc-compliance=disabled \
  -Dcam=enabled -Dqcam=disabled -Ddocumentation=disabled -Dpycamera=disabled
ninja -C build -j2
sudo ninja -C build install && sudo ldconfig
cam -l                                  # now lists the ov5647

# 2. camera_ros against it.  Only one libcamera may be installed: with the
#    ROS copy (ros-jazzy-libcamera) next to it the camera node fails with
#    "IPAProxy ... Failed to call start: -110" / "Failed to start streaming".
sudo apt remove -y ros-jazzy-camera-ros ros-jazzy-libcamera
# new terminal, then:
mkdir -p ~/camera_ws/src && cd ~/camera_ws
git clone https://github.com/christianrauch/camera_ros.git src/camera_ros
source /opt/ros/jazzy/setup.bash
sudo rosdep init 2>/dev/null; rosdep update
rosdep install -y --from-paths src --ignore-src --skip-keys=libcamera
export PKG_CONFIG_PATH=/usr/local/lib/aarch64-linux-gnu/pkgconfig
colcon build --event-handlers console_direct+
```

Then a new terminal (`source env.sh`) and `./robot.sh drive ultrasonic:=false`.

### First tests, one device at a time (drive mode)

Before: I2C enabled, user in the `i2c` group (and `gpio` for the
ultrasonic), `i2cdetect -y 1` shows `34` (motor board) and `68` (MPU6050).

1. **Motors, wheels off the ground**
   `./robot.sh drive camera:=none imu:=false ultrasonic:=false`.
   `w` once (0.1 m/s): all four wheels turn forward; `a`: left wheels back,
   right wheels forward. In a second terminal
   `ros2 topic echo /amr/wheel_counts`: forward gives `+ - - +`
   (FL FR BL BR), and `/amr/diff_drive_base_controller/odom` x grows. Fix
   wrong wheels with `motor_signs` / `encoder_signs` in `config/robot_hw.yaml`.
   Then SIM2REAL.md 3.1 to 3.4 on the floor.
2. **IMU** add `imu:=true`, stand still until `gyro bias` is logged.
   `ros2 topic echo /amr/imu --field angular_velocity.z`: positive when
   turning left (else flip `axis_signs`). Then SIM2REAL.md 3.8.
3. **Camera** add `camera:=libcamera` (and `supervisor:=true` to see the picture).
   `ros2 topic hz /amr/camera` (15 Hz or more), the picture on the page,
   `ros2 topic echo /amr/lane_pose` on the track. Then SIM2REAL.md 3.5 to 3.7.
4. **Ultrasonic** add `ultrasonic:=true`.
   `ros2 topic echo /amr/obstacle_distance` against a ruler (SIM2REAL.md 3.9).

Only then `./robot.sh mission1` (SIM2REAL.md section 4).

## IMU noise (change while running)

```bash
ros2 param set /imu_noise theta_noise_std 0.1   # rad
ros2 param set /imu_noise gyro_bias 0.02        # rad/s, heading drift
ros2 param set /imu_noise gyro_noise_std 0.02
```

## Debugging Mission 2 live (drive mode)

`./robot.sh drive` also runs the lane manager and the two-lane detector
(`lane_manager:=false` turns them off). Push the robot by keyboard toward a
box and watch the state machine, in a second terminal (`source env.sh`):

```bash
ros2 topic echo /amr/lane_state                  # START / SWITCH_LEFT / SWITCH_RIGHT / IDLE
ros2 topic echo /amr/obstacle_distance           # filtered distance (9.99 = nothing)
ros2 topic echo /amr/range                       # raw sensor
ros2 param set /lane_manager trigger_distance 1.8    # write 2.0, not 2
ros2 param set /lane_manager change_length 1.4
ros2 param set /lane_manager obstacle1_at 4.0        # box 1 along the track [m]
ros2 param set /lane_manager obstacle2_at 8.0        # box 2
ros2 param set /lane_manager position_tolerance 1.3  # +- around them
ros2 param set /obstacle_detector window 6
ros2 param set /obstacle_detector min_distance 0.8
ros2 service call /lane_manager/reset std_srvs/srv/Trigger   # back to START, travel 0 here
```
A reading only counts when travel + distance puts the object near the box
expected next (4 m, then 8 m, +-1.3 m); others are logged as `ignored`.
In drive tests put the robot on the start line and reset, so travel counts
from there.
Live changes last until the launch ends; put good values on the command line
(`./robot.sh mission2 trigger_distance:=1.8`) or in robot.launch.py.

## Useful topics

`/amr/lane_error` (-1..1, NaN = lane lost), `/amr/lane_pose`, `/amr/imu`,
`/amr/imu_raw`, `/amr/range`, `/amr/obstacle_distance`, `/amr/lane_shift`,
`/amr/stop`, `/amr/lane_state` (Mission 2 state), `/amr/lane_changing` (true during a lane change), `/amr/lane_error_filtered`, `/amr/state` (offset, heading, gyro bias),
`/amr/diff_drive_base_controller/odom`, `/amr/ground_truth`, `/amr/camera_debug`

## Notes

- The controller_manager runs inside Gazebo; do not start `ros2_control_node`.
- cmd_vel is `TwistStamped`.
- The URDF holds an absolute path to `amr_diff_drive.yaml`; edit it if the
  workspace moves.
- DDS discovery on this machine once needed a multicast route after reboot:
  `sudo ip route add 224.0.0.0/4 dev <NIC>`.
