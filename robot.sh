#!/usr/bin/env bash
# Run the stack on the real robot (Raspberry Pi; no simulation).
#   ./robot.sh drive [args]      keyboard driving (w/x speed, a/d turn, s stop, q quit)
#   ./robot.sh mission1 [args]   lane following
#   ./robot.sh mission2 [args]   obstacle avoidance
#   ./robot.sh stop              set all motors to zero
# Extra arguments go to launch/robot.launch.py, for example
#   ./robot.sh drive camera:=none imu:=false ultrasonic:=false   motors only
# MAX_SPEED=0.5 ./robot.sh drive    keyboard speed limit [m/s] (default 0.3)
# The motors are set to zero whenever this script ends.
cd "$(dirname "${BASH_SOURCE[0]}")"
source env.sh

MODE=$1; shift
stop_motors() { ros2 run amr_robot md02_driver.py --stop; }

case "$MODE" in
  stop) stop_motors; exit ;;
  drive|mission1|mission2) ;;
  *) sed -n '2,10p' "$0"; exit 1 ;;
esac

mkdir -p log
if [ "$MODE" = drive ]; then
  LOG=log/robot_launch.log
  ros2 launch amr_robot robot.launch.py mode:=drive "$@" > "$LOG" 2>&1 &
  LAUNCH=$!
  trap 'kill -INT $LAUNCH 2>/dev/null; wait $LAUNCH 2>/dev/null; stop_motors' EXIT
  echo "Drivers starting (log: $LOG; watch it with: tail -f $LOG) ..."
  sleep 3
  ros2 run amr_robot keyboard_drive.py --ros-args -p max_speed:=${MAX_SPEED:-0.3}
else
  trap stop_motors EXIT
  ros2 launch amr_robot robot.launch.py mode:=$MODE "$@"
fi
