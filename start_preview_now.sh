#!/bin/bash
cd /home
pkill -f gutter_preview.py 2>/dev/null || true
fuser -k 8080/tcp 2>/dev/null || true
sleep 1
export CAMERA_DEVICE=23
nohup python3 /home/gutter_preview.py --device 23 --port 8080 --width 640 --height 480 --fps 30 \
  >>/tmp/gutter_preview.log 2>&1 &
sleep 2
pgrep -af gutter_preview.py || true
ss -tlnp | grep 8080 || true
curl -s --max-time 3 -o /dev/null -w "http:%{http_code}\n" http://127.0.0.1:8080/ || true
tail -5 /tmp/gutter_preview.log || true
