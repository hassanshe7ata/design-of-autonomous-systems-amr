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
| `controller` | `pure_pursuit` | `pure_pursuit`, `two_loop` or `pid` |
| `tuning` | `fast` | `fast` or `smooth` pure pursuit profile (see TUNING.md) |
| `gui` | `false` | open the Gazebo window |
| `enable_pid` | `true` | `false` = no controller (manual drive tests) |
| `start_x` / `start_y` / `start_yaw` | `-4.8` / `0` / `0` | spawn pose (lane runs x = -5 .. +5) |

Recovery from a 40 cm lateral shift:

```bash
ros2 launch amr_robot mission1.launch.py gui:=true start_y:=0.4
```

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

## Useful topics

`/amr/lane_error` (-1..1, NaN = lane lost), `/amr/imu`,
`/amr/diff_drive_base_controller/odom`, `/amr/ground_truth`, `/amr/camera_debug`

## Notes

- The controller_manager runs inside Gazebo; do not start `ros2_control_node`.
- cmd_vel is `TwistStamped`.
- The URDF holds an absolute path to `amr_diff_drive.yaml`; edit it if the
  workspace moves.
- DDS discovery on this machine once needed a multicast route after reboot:
  `sudo ip route add 224.0.0.0/4 dev <NIC>`.
