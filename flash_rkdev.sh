#!/bin/bash
LOG=/home/fy/rk_flash/flash_rkdev.log
IMG=/home/fy/rk_flash/firmware.img
RT=/home/fy/rk_flash/rkdeveloptool/rkdeveloptool
LOADER=/home/fy/rk_flash/rkbin/rk3588_spl_loader_v1.19.113.bin
PW=123456
exec > "$LOG" 2>&1
set -x
echo "=== START $(date) ==="

srun() { echo "$PW" | sudo -S "$@" 2>&1; }

# only rkdeveloptool - avoid upgrade_tool conflict
srun pkill -9 upgrade_tool 2>/dev/null || true
sleep 3
srun "$RT" ld

for n in 1 2 3 4 5; do
  echo "DB try $n"
  if srun "$RT" db "$LOADER" | grep -qi "download.*ok\|success"; then
    break
  fi
  sleep 5
  srun "$RT" rd 2>/dev/null || true
  sleep 5
done

sleep 3
srun "$RT" ld
srun "$RT" rfi 2>&1 || true

# use upgrade_tool UF via bash -c to avoid pipe segfault
echo "=== UF via bash -c ==="
srun bash -c "/usr/local/bin/upgrade_tool UF $IMG"
UF_RC=$?
echo "UF_RC=$UF_RC"

echo "=== END $(date) ==="
srun "$RT" ld
