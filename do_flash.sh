#!/bin/bash
# AIO-3588L 一键刷机 - 在虚拟机 fy@192.168.149.129 上运行
# 前提: 板子 MASKROM + 12V + USB 已透传到虚拟机
LOG=/home/fy/rk_flash/do_flash.log
IMG=/home/fy/rk_flash/firmware.img
UT=/home/fy/rk_flash/Linux_Upgrade_Tool/upgrade_tool
PW=123456
exec > "$LOG" 2>&1
set -x
echo "========== $(date) =========="

srun() { echo "$PW" | sudo -S "$@"; }

srun pkill -9 upgrade_tool 2>/dev/null || true
sleep 2

for n in 1 2 3 4 5 6 7 8 9 10; do
  echo "--- wait device $n ---"
  if srun "$UT" LD 2>&1 | grep -q Maskrom; then
    break
  fi
  sleep 3
done

srun "$UT" LD

echo "=== Step1: Download Boot ==="
for n in 1 2 3 4 5; do
  if srun "$UT" DB "$IMG" 2>&1 | tee -a "$LOG" | grep -qi "ok"; then
    echo "DB OK on try $n"
    break
  fi
  echo "DB fail try $n, wait 8s..."
  sleep 8
done

sleep 3
srun "$UT" LD

echo "=== Step2: Upgrade Firmware (约5-15分钟) ==="
srun bash -c "'$UT' UF '$IMG'"
UF_RC=$?
echo "UF_RC=$UF_RC"

if [ "$UF_RC" -eq 0 ]; then
  echo "=== 刷机成功，复位板子 ==="
  srun "$UT" RD 2>/dev/null || true
else
  echo "=== 刷机失败 UF_RC=$UF_RC ==="
fi

echo "========== END $(date) =========="
srun "$UT" LD
echo "请拔掉 USB，只接 12V 上电测试串口"
