#!/bin/sh
# Start blue tape line viewer — stable config
CAMERA_DEVICE=${CAMERA_DEVICE:-22}
CAMERA=/dev/video${CAMERA_DEVICE}
echo on > /sys/bus/usb/devices/2-1/power/control 2>/dev/null
# Only disable auto-focus, leave WB and exposure on auto
v4l2-ctl -d "$CAMERA" -c focus_auto=0 2>/dev/null
v4l2-ctl -d "$CAMERA" -c focus_absolute=350 2>/dev/null
cd /home
exec python3 /home/line_viewer.py
