#!/bin/bash
LOG=/home/fy/rk_flash/flash_ef.log
IMG=/home/fy/rk_flash/firmware.img
UT=/home/fy/rk_flash/Linux_Upgrade_Tool/upgrade_tool
PW=123456
exec > "$LOG" 2>&1
set -x
echo "========== EF+UF START $(date) =========="

srun() { echo "$PW" | sudo -S "$@" 2>&1; }

srun pkill -9 upgrade_tool 2>/dev/null || true
sleep 2

srun "$UT" LD

echo "=== Step1: Download Boot ==="
for n in 1 2 3 4 5; do
  if srun "$UT" DB "$IMG" | grep -qi ok; then
    echo "DB OK try $n"
    break
  fi
  echo "DB retry $n"
  sleep 5
done

sleep 3
srun "$UT" LD

echo "=== Step2: Erase Flash (EF) ==="
srun "$UT" EF "$IMG"
EF_RC=$?
echo "EF_RC=$EF_RC"

sleep 3
srun "$UT" LD

echo "=== Step3: Upgrade Firmware (UF) ==="
srun bash -c "'$UT' UF '$IMG'"
UF_RC=$?
echo "UF_RC=$UF_RC"

if [ "$UF_RC" -eq 0 ]; then
  srun "$UT" RD 2>/dev/null || true
fi

echo "========== END $(date) EF_RC=$EF_RC UF_RC=$UF_RC =========="
srun "$UT" LD
echo "请拔 USB，只 12V 上电测试串口"
