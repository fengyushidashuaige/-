#!/bin/bash
LOG=/home/fy/rk_flash/setup_unpack.log
exec > "$LOG" 2>&1
set -x
cd /home/fy/rk_flash
if [ ! -d rk2918_tools ]; then
  git clone --depth=1 https://github.com/TeeFirefly/rk2918_tools.git
  cd rk2918_tools && make -j4
fi
ls -la /home/fy/rk_flash/rk2918_tools/afptool /home/fy/rk_flash/rk2918_tools/img_unpack 2>/dev/null
mkdir -p /home/fy/rk_flash/unpack/images
cd /home/fy/rk_flash
/home/fy/rk_flash/rk2918_tools/img_unpack /home/fy/rk_flash/firmware.img /home/fy/rk_flash/unpack 2>&1 || true
ls -la /home/fy/rk_flash/unpack/
if [ -f /home/fy/rk_flash/unpack/firmware.img ]; then
  /home/fy/rk_flash/rk2918_tools/afptool -unpack /home/fy/rk_flash/unpack/firmware.img /home/fy/rk_flash/unpack/images
else
  /home/fy/rk_flash/rk2918_tools/afptool -unpack /home/fy/rk_flash/firmware.img /home/fy/rk_flash/unpack/images
fi
ls -la /home/fy/rk_flash/unpack/images/ | head -40
