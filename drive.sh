#!/usr/bin/env bash
# Manual keyboard driving in the simulation.
#   ./drive.sh            Mission 1 world (single lane)
#   ./drive.sh 2          Mission 2 world (two lanes, boxes)
#   ./drive.sh 2 gui:=false start_y:=0.45    extra launch arguments pass through
# Starts the world with the Gazebo window and without the lane controller,
# then reads the keyboard here (w/x speed, a/d turn, s stop, q quit).
# Quitting stops the simulation too.
cd "$(dirname "${BASH_SOURCE[0]}")"
source env.sh

MISSION=1
if [ "$1" = 1 ] || [ "$1" = 2 ]; then MISSION=$1; shift; fi
if [ "$MISSION" = 2 ]; then OFF=enable_control:=false; else OFF=enable_pid:=false; fi

LOG=log/drive_launch.log
mkdir -p log
ros2 launch amr_robot mission$MISSION.launch.py $OFF gui:=true "$@" > "$LOG" 2>&1 &
LAUNCH=$!
trap 'kill -INT $LAUNCH 2>/dev/null; wait $LAUNCH 2>/dev/null' EXIT
echo "Mission $MISSION world starting (log: $LOG) ..."

ros2 run amr_robot keyboard_drive.py --ros-args -p use_sim_time:=true
