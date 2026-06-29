#!/bin/bash
LOG=/home/fy/rk_flash/flash_now2.log
IMG=/home/fy/rk_flash/firmware.img
RT=/home/fy/rk_flash/rkdeveloptool/rkdeveloptool
UT=/usr/local/bin/upgrade_tool
LOADER=/home/fy/rk_flash/rkbin/rk3588_spl_loader_v1.19.113.bin
PW=123456
exec > "$LOG" 2>&1
set -x
echo "=== START $(date) ==="

run_sudo() {
  echo "$PW" | sudo -S "$@" 2>&1
}

run_sudo pkill -9 upgrade_tool 2>/dev/null || true
sleep 2

run_sudo "$UT" LD
run_sudo "$RT" ld

echo "=== DB loader ==="
run_sudo "$RT" db "$LOADER"
sleep 5
run_sudo "$RT" ld
run_sudo "$UT" LD

echo "=== erase flash ==="
run_sudo "$RT" ef 2>&1 || true
sleep 2
run_sudo "$RT" ld

echo "=== UF firmware ==="
run_sudo "$UT" UF "$IMG"
UF_RC=$?
echo "UF_RC=$UF_RC"

if [ "$UF_RC" -eq 0 ]; then
  run_sudo "$UT" RD || true
fi

echo "=== END $(date) ==="
run_sudo "$UT" LD
