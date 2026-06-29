#!/bin/bash
LOG=/home/fy/rk_flash/flash_final.log
IMG=/home/fy/rk_flash/firmware.img
RT=/home/fy/rk_flash/rkdeveloptool/rkdeveloptool
exec > "$LOG" 2>&1
set -x
echo "=== FINAL $(date) ==="

wait_dev() {
  for n in 1 2 3 4 5 6 7 8 9 10; do
    echo 123456 | sudo -S upgrade_tool LD | tee -a "$LOG"
    if echo 123456 | sudo -S upgrade_tool LD 2>/dev/null | grep -q Maskrom; then
      return 0
    fi
    sleep 2
  done
  return 1
}

wait_dev || exit 1

for try in 1 2 3; do
  echo "=== DB try $try ==="
  echo 123456 | sudo -S upgrade_tool DB "$IMG" && break
  sleep 5
done

sleep 5
echo 123456 | sudo -S upgrade_tool LD
echo 123456 | sudo -S $RT rfi 2>&1 || true
echo 123456 | sudo -S $RT rid 2>&1 || true

echo "=== UF start ==="
echo 123456 | sudo -S upgrade_tool UF "$IMG" -noreset
UF_RC=$?
echo "UF rc=$UF_RC"

if [ "$UF_RC" -eq 0 ]; then
  echo 123456 | sudo -S upgrade_tool RD || true
fi

echo "=== FINAL DONE $(date) ==="
echo 123456 | sudo -S upgrade_tool LD
