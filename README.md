# MCT443s autonomous mobile robot (smolGlitch)

ROS 2 Jazzy + Gazebo Sim. Four mecanum wheels driven as a differential robot,
front camera (Pi Camera v1.3, 30 cm above the floor), front ultrasonic sensor,
IMU (MPU6050) and wheel odometry.

## Build

```bash
./build.sh          # build the workspace
source env.sh       # once in every new terminal
```

## Mission 1: lane following

Single 40 cm lane, 10 m.

```bash
ros2 launch amr_robot mission1.launch.py gui:=true
ros2 launch amr_robot mission1.launch.py gui:=true start_y:=0.4   # recover from 40 cm
```

## Mission 2: obstacle avoidance with lane switching

Two 40 cm lanes, 10 m, a box at 4 m (right lane) and at 8 m (left lane). The
robot starts in the right lane.

```bash
ros2 launch amr_robot mission2.launch.py gui:=true
ros2 launch amr_robot mission2.launch.py gui:=true obstacle1_distance:=3.5 obstacle2_distance:=7.5
```

Run `./stop.sh` between runs if anything is left over.

## ROS 2 architecture

| Node | Subscribes | Publishes | Missions |
|---|---|---|---|
| `lane_detector` | `/amr/camera`, `/amr/lane_shift` | `/amr/lane_error`, `/amr/lane_pose` | 1, 2 |
| `pure_pursuit_controller` | `/amr/lane_error_filtered`, `/amr/stop` | wheel velocity command | 1, 2 |
| `obstacle_detector` | `/amr/range` | `/amr/obstacle_distance` | 2 |
| `lane_manager` | `/amr/obstacle_distance`, wheel odometry | `/amr/lane_shift`, `/amr/stop` | 2 |
| `diff_drive_base_controller` (ros2_control) | wheel velocity command | wheel odometry | 1, 2 |
| `imu_noise` (simulation only) | `/amr/imu_raw` | `/amr/imu` | 1, 2 |
| `ultrasonic_sim` (simulation only) | `/amr/scan_raw` | `/amr/range` | 2 |
| `state_estimator` (Kalman filter) | `/amr/lane_pose`, `/amr/lane_error`, `/amr/imu`, `/amr/lane_shift`, wheel odometry | `/amr/lane_error_filtered`, `/amr/state` | 1, 2 |

With `estimator:=false` pure pursuit reads `/amr/lane_error` from the camera
directly.

## Layout

    src/amr_robot/
      launch/    mission1.launch.py, mission2.launch.py, sim_common.py
      scripts/   the nodes above, evaluate_run.py
      config/    drive controller and pure pursuit tuning
      urdf/ meshes/ worlds/
    docs/        COMMANDS, PROJECT_STATUS, TUNING, SIM2REAL
