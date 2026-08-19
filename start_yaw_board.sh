#!/bin/bash
# Yaw-only test — vx=vy=0, vision angle -> yaw_rate only
cd /home || exit 1

pkill -9 -f 'flight_controller.py' 2>/dev/null || true
pkill -9 -f 'test_gutter_fc_loop.py' 2>/dev/null || true
pkill -9 -f 'test_yaw_comm.py' 2>/dev/null || true
fuser -k 8080/tcp 2>/dev/null || true
sleep 2
rm -rf __pycache__ 2>/dev/null || true

export CAMERA_DEVICE=23
export CAMERA_AUTO_TUNE=0
export FIRST_FLIGHT=1
: > /tmp/line_flight.log

setsid python3 -u flight_controller.py --yaw-only >>/tmp/line_flight.log 2>&1 </dev/null &
echo "started YAW-ONLY pid=$!"
sleep 3
pgrep -af 'flight_controller.py' || echo "NOT RUNNING"
curl -s -o /dev/null -w 'http=%{http_code}\n' http://127.0.0.1:8080/ || true
tail -5 /tmp/line_flight.log
