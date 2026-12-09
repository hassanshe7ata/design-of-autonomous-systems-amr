#!/usr/bin/env bash
# Kill every leftover process of the simulation. Run before a new launch if
# a previous one did not exit cleanly (two gz servers -> two robots/clocks).
PAT='gz sim|gz_tools_vendor/bin/gz|ros2 launch amr_robot|parameter_bridge /clock|__ns:=/amr|amr_robot/lib/amr_robot|controller_manager/spawner|rosbridge_websocket|http.server 8000 --bind 127.0.0.1'
pkill -INT -f 'ros2 launch amr_robot'
sleep 2
pkill -9 -f "$PAT"
sleep 1
if pgrep -af "$PAT"; then
  echo "stop.sh: processes above are still running"
  exit 1
fi
echo "stop.sh: clean"
