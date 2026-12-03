# AMR Project — Commands

## Environment
source /home/hassan-m-shehata/Desktop/Design\ of\ Autonomous\ Systems/project/install/setup.bash
export AMENT_PREFIX_PATH=/home/hassan-m-shehata/Desktop/Design\ of\ Autonomous\ Systems/project/install/amr_robot:/opt/ros/jazzy
export ROS_PACKAGE_PATH=/home/hassan-m-shehata/Desktop/Design\ of\ Autonomous\ Systems/project/src:/opt/ros/jazzy/share

## Build
colcon build --packages-select amr_robot

---

# Mission 1 (Task 1: Lane Following)

## Manual bring-up — one command per terminal, no launch file
Run the steps **in order**. Each numbered step waits for the previous
one (the spawn and spawner commands exit when done).

### 1. Gazebo (headless) — terminal 1, keep running
export GZ_SIM_RESOURCE_PATH="/home/hassan-m-shehata/Desktop/Design\ of\ Autonomous\ Systems/project/src/amr_robot/worlds:${GZ_SIM_RESOURCE_PATH}"
gz sim -s -r -v 1 --headless-rendering amr_world.sdf

### 2. Robot state publisher — terminal 2, keep running
ros2 run robot_state_publisher robot_state_publisher --ros-args -r __ns:=amr -p use_sim_time:=true -p robot_description:="$(cat /home/hassan-m-shehata/Desktop/Design\ of\ Autonomous\ Systems/project/src/amr_robot/urdf/amr_robot.urdf)"

### 3. Spawn the robot — terminal 3 (exits when the entity exists)
ros2 run ros_gz_sim create -topic robot_description -name amr_robot -allow_renaming true -x 0.0 -y 0.0 -z 0.05 -Y 0.0 --ros-args -r __ns:=amr

### 4. Controllers — terminal 4 (each spawner exits once "active")
ros2 run controller_manager spawner joint_state_broadcaster -c /amr/controller_manager
ros2 run controller_manager spawner diff_drive_base_controller --param-file "/home/hassan-m-shehata/Desktop/Design of Autonomous Systems/project/install/amr_robot/share/amr_robot/config/amr_diff_drive.yaml" -c /amr/controller_manager

### 5. Bridge (clock + camera) — terminal 5, keep running
ros2 run ros_gz_bridge parameter_bridge /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock /amr/camera@sensor_msgs/msg/Image[gz.msgs.Image

### 6. Lane detector — terminal 6, keep running
ros2 run amr_robot lane_detector.py --ros-args -p use_sim_time:=true

### 7. PID controller — terminal 7, keep running
ros2 run amr_robot pid_controller.py --ros-args -p use_sim_time:=true
(skip this step for manual cmd_vel tests — otherwise PID and teleop fight over cmd_vel)

### Verify
ros2 control list_controllers -c /amr/controller_manager   # both "active"
ros2 topic hz /amr/camera                                   # ~30 Hz
ros2 topic echo /amr/lane_error                             # converges toward 0

## Launch file (one shot, same stack as steps 1–7)
ros2 launch amr_robot mission1.launch.py

### Launch arguments
- `gui:=true` — open the Gazebo GUI window (default `false` = headless).
  The launch file already points GTK/GIO/schemas at the system paths so
  the snap `libpthread` crash does not happen; still default headless so
  CI-style runs stay quiet.
- `enable_pid:=false` — PID off (required for manual `drive_test.py`)
- `start_x:=`, `start_y:=`, `start_z:=` (default 0.05), `start_yaw:=` — spawn pose,
  e.g. initial lane offset: `start_y:=0.1`

Example, GUI on with an initial lane offset:

```bash
ros2 launch amr_robot mission1.launch.py gui:=true start_y:=0.1
```

---

# Mission 2 (Task 2: Obstacle Avoidance + Lane Switching)

**Status: code not written yet** (two-lane world, obstacles, obstacle
detection, lane-switch logic). No launch file until that code exists —
will be `mission2.launch.py`, mirroring the mission 1 structure above.

---

# Common reference (either mission)

## Manual drive test (M1 kinematics) — PID must be off

`ros2 topic pub` does **not** work for this controller: a static stamp
goes stale (controller: `Velocity command timed out. Braking.`) and the
single-argument `type: yaml` form is rejected by the CLI. Use the
helper, which waits for `/clock`, stamps every TwistStamped with live
sim time, and always stops:

```bash
# terminal A — stack up, PID off
ros2 launch amr_robot mission1.launch.py enable_pid:=false

# terminal B — drive 6 s @ 0.1 m/s (defaults; override with -p)
ros2 run amr_robot drive_test.py --ros-args -p use_sim_time:=true \
  -p duration:=6.0 -p speed:=0.1
```

Then compare odom vs ground truth (see below). Expected travel at
0.1 m/s for 6 s ≈ **0.6 m** (not 6 m).

## Odometry / TF / joint states
ros2 topic echo /amr/diff_drive_base_controller/odom
ros2 run tf2_ros tf2_echo odom chassis
ros2 topic echo /amr/joint_states

## Ground truth (Gazebo's own model pose, for verifying odom)
gz topic -e -t /world/amr_world/dynamic_pose/info

## Lane-following topics
ros2 topic echo /amr/lane_error          # Float32: -1..1, NaN = lane LOST

## Camera viewer (rqt_image_view)

On this machine Snap’s `libpthread` breaks Python GUI tools
(`GLIBC_PRIVATE` / `__libc_pthread_init` symbol errors). Fix the
environment **first** (same GTK overrides as the launch file), then
start the viewer. Do **not** `unset LD_LIBRARY_PATH` — that drops the
ROS shared libraries and `rclpy` fails with
`librcl_action.so: cannot open shared object file`.

```bash
# Strip only Snap entries from LD_LIBRARY_PATH (keep ROS libs)
export LD_LIBRARY_PATH="$(echo "${LD_LIBRARY_PATH:-}" | tr ':' '\n' | grep -v '^/snap/' | paste -sd:)"

# Project environment (see Environment section above)
source /home/hassan-m-shehata/Desktop/Design\ of\ Autonomous\ Systems/project/install/setup.bash
export AMENT_PREFIX_PATH=/home/hassan-m-shehata/Desktop/Design\ of\ Autonomous\ Systems/project/install/amr_robot:/opt/ros/jazzy
export ROS_PACKAGE_PATH=/home/hassan-m-shehata/Desktop/Design\ of\ Autonomous\ Systems/project/src:/opt/ros/jazzy/share

# Snap GTK/GIO fixes (mirror mission1.launch.py)
export GTK_PATH=/usr/lib/x86_64-linux-gnu/gtk-3.0
export GTK_EXE_PREFIX=/usr
export GTK_IM_MODULE=
export GIO_MODULE_DIR=/usr/lib/x86_64-linux-gnu/gio/modules
export GSETTINGS_SCHEMA_DIR=/usr/share/glib-2.0/schemas
export LOCPATH=/usr/lib/locale

# Sanity check
ros2 --help >/dev/null && python3 -c "import rclpy; print('ok')"
```

With the stack already running (`mission1.launch.py`):

```bash
# Annotated debug image (green ROI, white centre, cyan lane line)
ros2 run rqt_image_view rqt_image_view --ros-args -r image:=/amr/camera_debug

# Raw camera
ros2 run rqt_image_view rqt_image_view --ros-args -r image:=/amr/camera
```

Fallback if `rqt_image_view` still fails after the env fix:

```bash
ros2 run image_view image_view --ros-args -r image:=/amr/camera_debug
```

Verify frames are flowing before blaming the window:

```bash
ros2 topic hz /amr/camera_debug   # ~28–30 Hz
ros2 topic echo /amr/lane_error   # NaN = lane LOST (red banner in debug view)
```

## Validate URDF
xacro /home/hassan-m-shehata/Desktop/Design\ of\ Autonomous\ Systems/project/src/amr_robot/urdf/amr_robot.urdf

## Notes
- **Gazebo GUI:** default is headless (`gz sim -s`). Open a window with
  `ros2 launch amr_robot mission1.launch.py gui:=true`. The launch file
  overrides snap-exported GTK/GIO/schema env vars to the system paths
  (fixes the old `libpthread` / `GLIB_PRIVATE` crash). Do not force
  `__EGL_VENDOR_LIBRARY_FILENAMES` — it breaks the camera sensor.
- **Camera viewer / Snap `libpthread`:** `rqt_image_view` and
  `image_view` hit the same Snap glibc clash as gz-gui. Apply the
  `LD_LIBRARY_PATH` strip + GTK env block in “Camera viewer” above in
  **every** terminal that runs them. Never `unset LD_LIBRARY_PATH`
  wholesale — that breaks `rclpy` (`librcl_action.so` missing).
- **DDS discovery (host config, not project config):** this machine
  needed a multicast route before nodes on the same LAN discovered
  each other reliably:
  ```bash
  sudo ip route add 224.0.0.0/4 dev wlp109s0   # replace wlp109s0 with your NIC
  ```
  The route does **not** survive reboot. It was added together with a
  full restart of all ROS nodes, so treat it as strongly implicated but
  not a proven sole root cause — if discovery breaks again after
  reboot, re-run the route first before rebuilding the stack.
- **Never paste passwords into docs, commit messages, or chat
  transcripts.** Prefer an interactive `sudo` prompt over
  `echo "<password>" | sudo -S ...`.
- The controller_manager runs INSIDE gz sim (created by the
  gz_ros2_control plugin from the URDF) — do not start an external
  ros2_control_node.
- cmd_vel is TwistStamped (Jazzy dropped unstamped). Manual tests:
  `enable_pid:=false` in launch mode, or skip step 7 in manual mode.
- Lane loss: the detector holds the last error for ~5 frames, then
  publishes NaN and the PID stops the robot (end of lane / tape gone).
  On any stop (stale / non-finite error) the PID also resets its EMA
  filter and derivative baseline so the next reacquire starts clean.
- PID dt is measured per tick and clamped to [0.5, 2]x nominal
  (1/20 s); non-finite errors (NaN/±inf) are rejected, not just NaN.
- PID gains live at the top of src/amr_robot/scripts/pid_controller.py
  (Kp=0.45, Kd=0.8, v=0.1 m/s, steer clamp 0.5 rad/s).
- The URDF points gz_ros2_control at an absolute config path
  (install/.../config/amr_diff_drive.yaml) — fine on this machine,
  breaks if the workspace moves (known portability issue).
- Wheel velocity command limits in the URDF are ±15 rad/s (0.6 m/s at
  r=0.04); the yaml additionally caps linear at 0.5 m/s. PID runs at
  0.1 m/s = 2.5 rad/s — well inside both.
