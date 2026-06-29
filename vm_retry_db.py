#!/usr/bin/env python3
import paramiko

c = paramiko.SSHClient()
c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
c.connect("192.168.149.129", username="fy", password="123456", timeout=15,
          allow_agent=False, look_for_keys=False)

cmds = [
    "head -30 /home/fy/rk_flash/setup_unpack.log 2>/dev/null",
    "ls -la /home/fy/rk_flash/rk2918_tools 2>/dev/null | head -10",
    "echo 123456 | sudo -S /home/fy/rk_flash/Linux_Upgrade_Tool/upgrade_tool LD",
    "echo 123456 | sudo -S /home/fy/rk_flash/Linux_Upgrade_Tool/upgrade_tool DB /home/fy/rk_flash/firmware.img",
    "echo 123456 | sudo -S /home/fy/rk_flash/Linux_Upgrade_Tool/upgrade_tool LD",
]
for cmd in cmds:
    print(">>>", cmd)
    stdin, stdout, stderr = c.exec_command(cmd, timeout=120)
    print(stdout.read().decode(errors="replace"))
    err = stderr.read().decode(errors="replace")
    if err:
        print("ERR:", err)
c.close()
