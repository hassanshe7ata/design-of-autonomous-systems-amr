# Source this in every new terminal:   source env.sh
# Sets up ROS 2 Jazzy + this workspace.  On the PC it also removes the
# VSCode-Snap library/GTK variables that crash Gazebo GUI / rqt; on the
# Raspberry Pi it keeps ROS traffic on the Pi itself (other robots on the
# same network cannot send commands to this one).
_WS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [ "$(uname -m)" = x86_64 ]; then
# Strip only /snap/ entries from LD_LIBRARY_PATH (never unset it fully).
if [ -n "$LD_LIBRARY_PATH" ]; then
  LD_LIBRARY_PATH="$(echo "$LD_LIBRARY_PATH" | tr ':' '\n' | grep -v '^/snap/' | paste -sd: -)"
  export LD_LIBRARY_PATH
fi
export GTK_PATH=/usr/lib/x86_64-linux-gnu/gtk-3.0
export GTK_EXE_PREFIX=/usr
export GTK_IM_MODULE=
export GIO_MODULE_DIR=/usr/lib/x86_64-linux-gnu/gio/modules
export GSETTINGS_SCHEMA_DIR=/usr/share/glib-2.0/schemas
unset LOCPATH
else
export ROS_AUTOMATIC_DISCOVERY_RANGE=${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}
fi
# Own ROS domain on the PC and the Pi: no crosstalk with other robots or
# simulations on the same network.
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-32}

source /opt/ros/jazzy/setup.bash
if [ -f "$_WS/install/setup.bash" ]; then
  source "$_WS/install/setup.bash"
else
  echo "[env.sh] workspace not built yet: run ./build.sh"
fi
# Pi: camera_ros built against the Raspberry Pi libcamera (docs/COMMANDS.md)
if [ -f "$HOME/camera_ws/install/local_setup.bash" ]; then
  source "$HOME/camera_ws/install/local_setup.bash"
fi
unset _WS
