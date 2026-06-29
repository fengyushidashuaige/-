#!/bin/bash
# Offline OpenCV install from wheels pushed to /tmp by adb_deploy_fix.py
set -e
PY_SITE="/usr/local/lib/python3.8/dist-packages"
TMP="/data/local/tmp"
shopt -s nullglob
for whl in "$TMP"/numpy-*.whl "$TMP"/opencv_python_headless-*.whl; do
  echo "[fix_opencv] extract $whl"
  python3 -m zipfile -e "$whl" "$PY_SITE"
done
python3 -c "import cv2; print('[fix_opencv] cv2', cv2.__version__)"
