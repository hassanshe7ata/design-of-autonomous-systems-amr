#!/usr/bin/env bash
# Show the annotated lane-detector image (sim must be running).
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"
exec ros2 run rqt_image_view rqt_image_view /amr/camera_debug
