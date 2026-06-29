#!/bin/bash
DEV="${CAMERA_DEVICE:-0}"
v4l2-ctl -d "/dev/video${DEV}" \
  -c exposure_auto=1 -c exposure_absolute="${CAMERA_EXPOSURE:-10}" \
  -c brightness="${CAMERA_BRIGHTNESS:-18}" -c gain="${CAMERA_GAIN:-80}" \
  -c focus_auto=0 -c focus_absolute="${CAMERA_FOCUS:-350}"
pkill -f flight_controller
sleep 1
nohup python3 /home/flight_controller.py >>/tmp/flight.log 2>&1 &
sleep 3
curl -s http://127.0.0.1:8080/state
