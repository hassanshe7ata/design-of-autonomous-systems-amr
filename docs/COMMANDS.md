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
| `controller` | `pure_pursuit` | `pure_pursuit` (`two_loop`, `pid`: untuned) |
| `tuning` | `robust` | file `config/tuning_<name>.yaml` (see TUNING.md) |
| `estimator` | `true` | Kalman filter; `false` = camera only |
| `gui` | `false` | open the Gazebo window |
| `enable_pid` | `true` | `false` = no controller (manual drive tests) |
| `start_x` / `start_y` / `start_yaw` | `-4.8` / `0` / `0` | spawn pose (lane runs x = -5 .. +5) |

Recovery from a 40 cm lateral shift:

```bash
ros2 launch amr_robot mission1.launch.py gui:=true start_y:=0.4
```

## Mission 2 (obstacle avoidance)

```bash
ros2 launch amr_robot mission2.launch.py gui:=true
```

| Argument | Default | Meaning |
|---|---|---|
| `obstacle1_distance` / `obstacle2_distance` | `4.0` / `8.0` | box front faces from the start line [m] |
| `obstacles` | `true` | `false` = empty road |
| `obstacle_color` | `0.6 0.45 0.25` | box colour |
| `trigger_distance` | `1.3` | change lane when closer than this [m] |
| `change_length` | `0.7` | travel used for a lane change [m] |
| `enable_control` | `true` | `false` = no pure pursuit |

`gui`, `tuning`, `estimator` and `start_*` work as in Mission 1. Measure a run (pass the
same obstacle distances if changed):

```bash
ros2 run amr_robot evaluate_run.py --ros-args -p mission:=2 -p duration:=35.0
```

## Supervisor UI (data + camera)

Both launch files start a supervisor, rosbridge (port 9090) and a plain page,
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
./camera.sh         # annotated lane-detector image
```

## Manual drive test

```bash
ros2 launch amr_robot mission1.launch.py enable_pid:=false
ros2 run amr_robot drive_test.py --ros-args -p duration:=6.0 -p speed:=0.1
```

## IMU noise (change while running)

```bash
ros2 param set /imu_noise theta_noise_std 0.1   # rad
ros2 param set /imu_noise gyro_bias 0.02        # rad/s, heading drift
ros2 param set /imu_noise gyro_noise_std 0.02
```

## Useful topics

`/amr/lane_error` (-1..1, NaN = lane lost), `/amr/lane_pose`, `/amr/imu`,
`/amr/imu_raw`, `/amr/range`, `/amr/obstacle_distance`, `/amr/lane_shift`,
`/amr/stop`, `/amr/lane_error_filtered`, `/amr/state` (offset, heading, gyro bias),
`/amr/diff_drive_base_controller/odom`, `/amr/ground_truth`, `/amr/camera_debug`

## Notes

- The controller_manager runs inside Gazebo; do not start `ros2_control_node`.
- cmd_vel is `TwistStamped`.
- The URDF holds an absolute path to `amr_diff_drive.yaml`; edit it if the
  workspace moves.
- DDS discovery on this machine once needed a multicast route after reboot:
  `sudo ip route add 224.0.0.0/4 dev <NIC>`.
