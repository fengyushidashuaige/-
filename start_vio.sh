#!/bin/sh
# Start VIO bridge
CAMERA_DEVICE=${CAMERA_DEVICE:-22}
fuser -k /dev/ttyS8 2>/dev/null
fuser -k /dev/video${CAMERA_DEVICE} 2>/dev/null
sleep 2
cd /home
exec python3 /home/vio_bridge.py
