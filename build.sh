#!/usr/bin/env bash
# Build the workspace (run from anywhere).
set -e
cd "$(dirname "${BASH_SOURCE[0]}")"
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install "$@"
echo "Done. In each new terminal run:  source env.sh"
