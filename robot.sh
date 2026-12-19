#!/usr/bin/env bash
# Run the stack on the real robot (Raspberry Pi; no simulation).
#   ./robot.sh mission1 [args]   lane following: READY -> Enter = go
#   ./robot.sh mission2 [args]   obstacle avoidance: READY -> Enter = go
#   ./robot.sh drive [args]      keyboard driving (w/x speed, a/d turn, s stop, q quit)
#   ./robot.sh calibrate         wheel radius + turning base: 4.5 m out and back
#                                (DISTANCE, STRAIGHT_SPEED, SPEED; SIM2REAL 3.2)
#   ./robot.sh stop              set all motors to zero
# Extra arguments go to launch/robot.launch.py, for example
#   ./robot.sh drive camera:=none imu:=false ultrasonic:=false   motors only
# MAX_SPEED=0.5 ./robot.sh drive    keyboard speed limit [m/s] (default 0.87 = motor no-load speed)
#   ./robot.sh drive camera_config:=home   home test: green tape, config/camera_home.yaml
#                                          (default field = config/camera.yaml, black tape)
# Launch output: log/robot_launch.log.  Field runs: start inside tmux, so a
# dropped SSH connection does not end the run.  The motors are set to zero
# whenever this script ends.
cd "$(dirname "${BASH_SOURCE[0]}")"
source env.sh

MODE=$1; shift
stop_motors() { ros2 run amr_robot md02_driver.py --stop; }

case "$MODE" in
  stop) stop_motors; exit ;;
  drive|mission1|mission2|calibrate) ;;
  *) sed -n '2,14p' "$0"; exit 1 ;;
esac

# an earlier run still alive = two drivers / detectors fighting over the topics
OLD=$(pgrep -af "ros2 launch amr_robot|amr_robot/lib/amr_robot/|camera_node" \
      | grep -v -e camera_web.py -e pgrep)
if [ -n "$OLD" ]; then
  echo "An earlier run is still running:"; echo "$OLD"
  echo "Stop it first:  ./stop.sh   (then start again)"
  exit 1
fi

mkdir -p log
LOG=log/robot_launch.log
if [ "$MODE" = calibrate ]; then
  # drivers only (motors + IMU), no camera, no controller
  ros2 launch amr_robot robot.launch.py mode:=drive camera:=none ultrasonic:=false "$@" > "$LOG" 2>&1 &
else
  ros2 launch amr_robot robot.launch.py mode:=$MODE "$@" > "$LOG" 2>&1 &
fi
LAUNCH=$!
trap 'kill -INT $LAUNCH 2>/dev/null; wait $LAUNCH 2>/dev/null; stop_motors' EXIT
echo "$MODE starting (log: $LOG; watch it with: tail -f $LOG) ..."
sleep 3

if [ "$MODE" = drive ]; then
  ros2 run amr_robot keyboard_drive.py --ros-args -p max_speed:=${MAX_SPEED:-0.87}
elif [ "$MODE" = calibrate ]; then
  ros2 run amr_robot floor_calibration.py
else
  ros2 run amr_robot mission_console.py
fi
