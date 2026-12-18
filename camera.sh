#!/usr/bin/env bash
# Show a camera image: ./camera.sh [topic]
#   default /amr/camera_debug  (annotated lane-detector image)
#   ./camera.sh /amr/camera    (raw camera)
# Needs the sim or ./robot.sh running, and a desktop (Pi: its own screen or
# Remmina/VNC, not a plain SSH shell).
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"
TOPIC=${1:-/amr/camera_debug}

if ! ros2 topic list 2>/dev/null | grep -qx "$TOPIC"; then
    echo "Topic $TOPIC does not exist. Start ./robot.sh drive (or the sim) first."
    echo "Camera topics now:"; ros2 topic list 2>/dev/null | grep -i camera || echo "  (none)"
    exit 1
fi

# Software rendering: no GPU permission warnings, works over Remmina/VNC.
export LIBGL_ALWAYS_SOFTWARE=1
[ -n "$WAYLAND_DISPLAY" ] && export QT_QPA_PLATFORM=xcb
exec ros2 run rqt_image_view rqt_image_view "$TOPIC" 2> >(grep -v -e QSocketNotifier -e libEGL -e MESA -e requestActivate >&2)
