# Source this in every new terminal:   source env.sh
# Sets up ROS 2 Jazzy + this workspace and removes the VSCode-Snap
# library/GTK variables that crash Gazebo GUI / rqt.
_WS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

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

source /opt/ros/jazzy/setup.bash
if [ -f "$_WS/install/setup.bash" ]; then
  source "$_WS/install/setup.bash"
else
  echo "[env.sh] workspace not built yet: run ./build.sh"
fi
unset _WS
