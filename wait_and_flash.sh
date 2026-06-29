#!/bin/bash
LOG=/home/fy/rk_flash/wait_flash.log
exec >> "$LOG" 2>&1
echo "=== watcher start $(date) ==="
UT=/home/fy/rk_flash/Linux_Upgrade_Tool/upgrade_tool
PW=123456
for i in $(seq 1 120); do
  if echo "$PW" | sudo -S "$UT" LD 2>/dev/null | grep -qE 'Maskrom|Loader'; then
    echo "device found at $(date), starting flash"
    /home/fy/rk_flash/do_flash.sh
    exit $?
  fi
  echo "wait $i/120 $(date)"
  sleep 5
done
echo "timeout no device $(date)"
