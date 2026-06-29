#!/bin/sh
# Start blue-line preview for telemetry browser access
cd /home || exit 1
export CAMERA_DEVICE="${CAMERA_DEVICE:-23}"
fuser -k 8080/tcp 2>/dev/null
sleep 1
exec python3 blue_line_viewer.py
