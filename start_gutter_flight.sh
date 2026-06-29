#!/bin/bash
# Gutter flight loop with live preview (stop gutter_preview first — same camera/port)
pkill -f 'gutter_preview.py' 2>/dev/null || true
pkill -f 'test_gutter_fc_loop.py' 2>/dev/null || true
fuser -k 8080/tcp 2>/dev/null || true
sleep 1
export CAMERA_DEVICE="${CAMERA_DEVICE:-23}"
cd /home
exec python3 test_gutter_fc_loop.py --device "$CAMERA_DEVICE" --preview-port 8080 "$@"
