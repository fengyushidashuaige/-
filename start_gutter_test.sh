#!/usr/bin/env bash
set -e
cd /home
python3 test_gutter_detect.py \
  --device "${CAMERA_DEVICE:-0}" \
  --width "${CAMERA_WIDTH:-640}" \
  --height "${CAMERA_HEIGHT:-480}" \
  --fps "${CAMERA_FPS:-30}" \
  --frames "${GUTTER_TEST_FRAMES:-180}" \
  --save /tmp/gutter_overlay.jpg \
  --raw /tmp/gutter_raw.jpg
