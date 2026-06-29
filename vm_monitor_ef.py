#!/usr/bin/env python3
import paramiko
import time

c = paramiko.SSHClient()
c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
c.connect("192.168.149.129", username="fy", password="123456", timeout=15,
          allow_agent=False, look_for_keys=False)

for i in range(90):
    time.sleep(10)
    stdin, stdout, stderr = c.exec_command(
        "tail -20 /home/fy/rk_flash/flash_ef.log 2>/dev/null | "
        "tr -cd '\\11\\12\\15\\40-\\176'",
        timeout=30)
    out = stdout.read().decode("ascii", errors="replace")
    print("[%ds]" % ((i + 1) * 10))
    print(out[-2500:])
    if "========== END" in out:
        break
    if "UF_RC=" in out and "Step3" in out:
        time.sleep(5)
        stdin2, stdout2, _ = c.exec_command(
            "grep -E 'EF_RC|UF_RC|Erase|Upgrade|Fail|ok' /home/fy/rk_flash/flash_ef.log | "
            "tr -cd '\\11\\12\\15\\40-\\176' | tail -15")
        print(stdout2.read().decode("ascii", errors="replace"))
        if "END" in out or "UF_RC=0" in out:
            break

c.close()
