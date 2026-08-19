#!/bin/bash
# 演示：直槽/蓝线 + 慢速前进（需飞控 GUIDED + 光流已标定）
# 用法: bash /home/start_demo_forward.sh [gutter|tape]
set -e
MODE="${1:-gutter}"
cd /home || exit 1

pkill -9 -f 'flight_controller.py' 2>/dev/null || true
pkill -9 -f 'test_gutter_fc_loop.py' 2>/dev/null || true
pkill -9 -f 'gutter_preview.py' 2>/dev/null || true
fuser -k 8080/tcp 2>/dev/null || true
sleep 2
rm -rf __pycache__ 2>/dev/null || true

export CAMERA_DEVICE="${CAMERA_DEVICE:-23}"
export CAMERA_AUTO_TUNE=0
export FIRST_FLIGHT=1
export GUTTER_MODE=blue
export OUTDOOR=0

if [ "$MODE" = "tape" ]; then
  : > /tmp/line_flight.log
  setsid python3 -u flight_controller.py >>/tmp/line_flight.log 2>&1 </dev/null &
  LOG=/tmp/line_flight.log
  NAME=flight_controller
else
  : > /tmp/gutter_flight.log
  setsid python3 -u test_gutter_fc_loop.py \
    --device "$CAMERA_DEVICE" --preview-port 8080 \
    --armed-only --forward >>/tmp/gutter_flight.log 2>&1 </dev/null &
  LOG=/tmp/gutter_flight.log
  NAME=test_gutter_fc_loop
fi

echo "DEMO started mode=$MODE pid=$! log=$LOG"
sleep 5
pgrep -af "$NAME" || echo "NOT RUNNING"
curl -s -o /dev/null -w 'http=%{http_code}\n' http://127.0.0.1:8080/ || true
tail -8 "$LOG"
