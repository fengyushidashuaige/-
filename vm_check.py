#!/usr/bin/env python3
import paramiko

c = paramiko.SSHClient()
c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
c.connect("192.168.149.129", username="fy", password="123456", timeout=15,
          allow_agent=False, look_for_keys=False)

cmds = [
    "wc -l /home/fy/rk_flash/wait_flash.log 2>/dev/null",
    "tail -15 /home/fy/rk_flash/wait_flash.log 2>/dev/null",
    "test -f /home/fy/rk_flash/do_flash.log && tail -20 /home/fy/rk_flash/do_flash.log || echo no_flash_log",
    "echo 123456 | sudo -S /home/fy/rk_flash/Linux_Upgrade_Tool/upgrade_tool LD 2>&1",
    "pgrep -af wait_and_flash || echo watcher_stopped",
]
for cmd in cmds:
    print(">>>", cmd)
    stdin, stdout, stderr = c.exec_command(cmd, timeout=30)
    print(stdout.read().decode("utf-8", errors="replace"))
c.close()
