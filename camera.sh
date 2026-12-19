#!/usr/bin/env bash
# Camera view.  Needs the sim or ./robot.sh running.
#   ./camera.sh [topic]       browser view: open http://<robot-ip>:8080 on the
#                             laptop; lane status printed in this terminal
#                             (works over plain SSH)
#   ./camera.sh --plain       same, but only the camera picture, nothing drawn on
#                             it; lane detection and the mission run as usual
#   ./camera.sh gui [topic]   rqt_image_view window (needs a desktop)
# topic: /amr/camera_debug (default, annotated lane image) or /amr/camera (raw)
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"

if [ "$1" = gui ]; then
    TOPIC=${2:-/amr/camera_debug}
    export LIBGL_ALWAYS_SOFTWARE=1
    [ -n "$WAYLAND_DISPLAY" ] && export QT_QPA_PLATFORM=xcb
    exec ros2 run rqt_image_view rqt_image_view "$TOPIC" \
        2> >(grep -v -e QSocketNotifier -e libEGL -e MESA -e requestActivate >&2)
fi

PLAIN=false
if [ "$1" = --plain ]; then
    PLAIN=true; shift
    set -- "${1:-/amr/camera}"
fi
TOPIC=${1:-/amr/camera_debug}
exec ros2 run amr_robot camera_web.py --ros-args -p topic:="$TOPIC" -p plain:=$PLAIN -p port:="${PORT:-8080}"
