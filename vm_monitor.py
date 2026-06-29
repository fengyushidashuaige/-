#!/usr/bin/env python3
import paramiko
import time
import re

c = paramiko.SSHClient()
c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
c.connect("192.168.149.129", username="fy", password="123456", timeout=15,
          allow_agent=False, look_for_keys=False)

for i in range(60):
    time.sleep(15)
    stdin, stdout, stderr = c.exec_command(
        "tail -5 /home/fy/rk_flash/do_flash.log 2>/dev/null; "
        "grep UF_RC /home/fy/rk_flash/do_flash.log 2>/dev/null | tail -1; "
        "grep 'END' /home/fy/rk_flash/do_flash.log 2>/dev/null | tail -1",
        timeout=30)
    out = stdout.read().decode("ascii", errors="replace")
    line = "[%ds] %s" % ((i + 1) * 15, out.encode("ascii", errors="replace").decode("ascii"))
    print(line)
    if "UF_RC=0" in out:
        print("SUCCESS")
        break
    if "UF_RC=" in out and "UF_RC=0" not in out:
        print("FAILED")
        break
    if "========== END" in out:
        break

c.close()
