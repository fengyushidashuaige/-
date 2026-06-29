#!/bin/bash
set -x
LOG=/home/fy/rk_flash/flash_retry.log
IMG=/home/fy/rk_flash/firmware.img
exec > "$LOG" 2>&1
echo "=== RETRY START $(date) ==="
echo 123456 | sudo -S upgrade_tool LD
# download boot only, skip erase
echo 123456 | sudo -S upgrade_tool DB "$IMG"
sleep 5
echo 123456 | sudo -S upgrade_tool LD
# direct upgrade firmware
echo 123456 | sudo -S upgrade_tool UF "$IMG"
RC=$?
echo "UF exit=$RC"
echo 123456 | sudo -S upgrade_tool RD || true
sleep 3
echo 123456 | sudo -S upgrade_tool LD
echo "=== RETRY DONE $(date) ==="
