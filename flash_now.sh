#!/bin/bash
LOG=/home/fy/rk_flash/flash_now.log
IMG=/home/fy/rk_flash/firmware.img
RT=/home/fy/rk_flash/rkdeveloptool/rkdeveloptool
exec > "$LOG" 2>&1
set -x
echo "=== START $(date) ==="

cd /home/fy/rk_flash/rkbin
./tools/boot_merger RKBOOT/RK3588MINIALL.ini 2>&1 || true
ls -lh /home/fy/rk_flash/rkbin/*.bin 2>/dev/null | head -5
LOADER=$(ls -1 /home/fy/rk_flash/rkbin/rk3588_loader_*.bin 2>/dev/null | head -1)
echo "LOADER=$LOADER"

echo 123456 | sudo -S upgrade_tool RD 2>&1 || true
sleep 8
echo 123456 | sudo -S upgrade_tool LD

if [ -n "$LOADER" ] && [ -f "$LOADER" ]; then
  echo 123456 | sudo -S "$RT" db "$LOADER" 2>&1 || true
  sleep 3
  echo 123456 | sudo -S "$RT" ld 2>&1 || true
fi

echo 123456 | sudo -S upgrade_tool DB "$IMG" 2>&1 || true
sleep 3
echo 123456 | sudo -S upgrade_tool LD

echo "=== UF BEGIN ==="
echo 123456 | sudo -S upgrade_tool UF "$IMG" 2>&1
echo "UF_RC=$?"

echo 123456 | sudo -S upgrade_tool RD 2>&1 || true
echo "=== END $(date) ==="
echo 123456 | sudo -S upgrade_tool LD
