# AMR System Plan

> History and early design notes. Current state: PROJECT_STATUS.md.

## Goal
Simulation-first autonomous mobile robot (MCT443): lane following + obstacle avoidance, then micro-ROS firmware.

## Architecture / interconnect
- `amr_robot` package: URDF (chassis 30x24x16 cm + 2 driven cylinder
  wheels d=8 cm + ball caster) -> robot_state_publisher (ns /amr) ->
  ros_gz_sim create -> GazeboSimROS2ControlPlugin creates
  /amr/controller_manager INSIDE gz sim ->
  joint_state_broadcaster + diff_drive_controller (active) ->
  TwistStamped on /amr/diff_drive_base_controller/cmd_vel.
- Odom + TF (odom->chassis) come from diff_drive_controller
  (tf_frame_prefix disabled so frames match robot_state_publisher).
- Perception/control loop (M2): gz camera (/amr/camera, rgb8 640x480
  @30 Hz, bridged) -> lane_detector.py -> /amr/lane_error (Float32,
  normalized -1..1, NaN = lane LOST) -> pid_controller.py (20 Hz PID)
  -> TwistStamped cmd_vel.
- Only /clock and /amr/camera are bridged gz<->ROS; cmd_vel/odom do
  NOT use gz topics.

## World (amr_world)
- Orange floor 14 x 4 m (long axis = travel x, top at z=0) with two
  black tape lines 10 m long (x=-5..+5), 5 cm wide, inner edges at
  y=+-0.20 -> 40 cm lane. Floor must overhang the lane in x (an
  earlier 4 x 14 floor made the robot drive off the edge at x=2 —
  the camera then saw only void and detection "died").

## Milestones (project description: two tasks)
- Task 1 / Mission 1: lane following, single 40 cm x 10 m lane.
  **DONE in sim** (M1 kinematics + M2 camera/PID; verified: start_y=+0.1
  offset converges in ~15 s, err holds ~0 for the full lane, NaN stop
  at lane end x≈4.7; odom vs ground truth matched in M1).
  Launch: `mission1.launch.py` (dedicated to mission 1) or the manual
  step-by-step in docs/COMMANDS.md.
- Task 2 / Mission 2: obstacle avoidance + lane switching — two-lane
  road, obstacles at 4 m (right lane) and 8 m (left lane), start right
  -> switch left -> switch back right. **NOT STARTED**: world, obstacle
  detection, lane-shift logic, and `mission2.launch.py` all deferred
  until that code exists.
- M4: micro-ROS / hardware.

## Current progress
- Step 0 (env): done (ROS 2 Jazzy, gz vendors, OpenCV, turtlebot3 gazebo).
- Step 1 (package): done; colcon build passes.
- M1 bring-up: **done** — fixes along the way: URDF mass/inertia attrs,
  headless gz (-s), absolute config path (no xacro), controller manager
  inside gz, /**/ yaml wildcards, tf_frame_prefix_enable false, wheel
  geometry (axis +y, ground contact), wheel_separation 0.21.
- M2 lane following: **done** — camera on robot (pitch 0.5 rad down),
  NumPy black-tape detector (ROI lower 45 %, per-side median), PID
  (Kp=0.45, Kd=0.8 filtered, steer clamp 0.5, 1.5 s spawn warmup),
  NaN lane-loss stop. Key fixes: floor 4x14 -> 14x4 (robot was
  driving off the edge ~x=2, which looked like a renderer failure),
  retuned PID (old Kp=0.8/Kd=0.2 was zeta≈0.05 and diverged).
- Review cleanups: rosgraph_msgs declared in package.xml; wheel
  velocity limits confirmed ±15 rad/s in URDF (yaml caps linear at
  0.5 m/s; PID needs only 2.5 rad/s); accidental restore of an old
  broken URDF (sphere wheels, no camera, ±1 rad/s) undone from the
  install copy.
- Known issues (non-blocking): URDF config path is absolute
  (portability), docs env block is machine-specific, Task 2 not started.

## Next
- Task 2 code: two-lane world with obstacles, obstacle detection,
  lane-shift controller -> then mission2.launch.py + manual docs.
