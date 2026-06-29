#!/bin/bash
set -x
LOG=/home/fy/rk_flash/flash.log
IMG=/home/fy/rk_flash/firmware.img
exec > "$LOG" 2>&1
echo "=== START $(date) ==="
echo 123456 | sudo -S upgrade_tool LD
echo 123456 | sudo -S upgrade_tool DB "$IMG" 2>&1 || true
sleep 3
echo 123456 | sudo -S upgrade_tool LD
echo 123456 | sudo -S upgrade_tool LF "$IMG" 2>&1 || echo LF_SKIP
echo 123456 | sudo -S upgrade_tool EF "$IMG"
echo 123456 | sudo -S upgrade_tool UF "$IMG"
echo "=== DONE $(date) ==="
echo 123456 | sudo -S upgrade_tool LD
