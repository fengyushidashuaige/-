#!/usr/bin/env python3
import paramiko

c = paramiko.SSHClient()
c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
c.connect("192.168.149.129", username="fy", password="123456", timeout=15,
          allow_agent=False, look_for_keys=False)
stdin, stdout, stderr = c.exec_command(
    "grep -E 'DB OK|Download Image|UF_RC|START|END|Fail' /home/fy/rk_flash/do_flash.log | "
    "sed 's/\\x1b\\[[0-9;]*[A-Za-z]//g'",
    timeout=30)
data = stdout.read().decode("ascii", errors="replace")
for line in data.splitlines():
    if any(x in line for x in ["DB", "Image", "UF_RC", "START", "END", "Fail", "100%"]):
        print(line)
c.close()
