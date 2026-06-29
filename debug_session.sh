#!/bin/sh
# One-shot debug checks (run on board: sh /home/debug_session.sh)
set -e
cd /home
export CAMERA_DEVICE="${CAMERA_DEVICE:-23}"

echo "========== 1. Camera probe =========="
python3 probe_cameras.py 2>/dev/null | head -30

echo ""
echo "========== 2. Camera capture =========="
python3 test_camera.py

echo ""
echo "========== 3. FC heartbeat (ttyS8) =========="
timeout 6 python3 test_fc_diag.py || echo "FC FAIL on ttyS8"

echo ""
echo "========== 4. FC port scan (10s) =========="
timeout 12 python3 scan_fc_ports.py 2>/dev/null || true

echo ""
echo "========== Done =========="
