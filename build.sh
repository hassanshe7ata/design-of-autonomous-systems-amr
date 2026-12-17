#!/usr/bin/env bash
# Build the workspace (run from anywhere).
set -e
cd "$(dirname "${BASH_SOURCE[0]}")"
source /opt/ros/jazzy/setup.bash
# only src/: unity_matlab_ros2/ holds packages for the Windows co-simulation
colcon build --symlink-install --base-paths src "$@"
echo "Done. In each new terminal run:  source env.sh"
