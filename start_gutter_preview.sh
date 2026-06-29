#!/usr/bin/env bash
set -e
cd /home
exec python3 /home/gutter_preview.py \
  --device "${CAMERA_DEVICE:-0}" \
  --width "${CAMERA_WIDTH:-640}" \
  --height "${CAMERA_HEIGHT:-480}" \
  --fps "${CAMERA_FPS:-30}" \
  --port "${GUTTER_PREVIEW_PORT:-8080}"
