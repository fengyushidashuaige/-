#!/usr/bin/env python3
"""Run upgrade_tool flash sequence on VM."""
import paramiko
import sys
import time

HOST = "192.168.149.129"
USER = "fy"
PASSWORD = "123456"
SUDO_PW = "123456"
IMG = "/home/fy/rk_flash/firmware.img"
LOG = "/home/fy/rk_flash/flash.log"

def main():
    ssh = paramiko.SSHClient()
    ssh.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    ssh.connect(HOST, username=USER, password=PASSWORD, timeout=15,
                allow_agent=False, look_for_keys=False)

    script = f"""#!/bin/bash
set -x
exec > {LOG} 2>&1
echo "=== START $(date) ==="
echo {SUDO_PW} | sudo -S upgrade_tool LD
echo {SUDO_PW} | sudo -S upgrade_tool DB {IMG} || true
sleep 2
echo {SUDO_PW} | sudo -S upgrade_tool LD
# low-level format if supported
echo {SUDO_PW} | sudo -S upgrade_tool LF {IMG} 2>&1 || echo "LF not supported, skip"
echo {SUDO_PW} | sudo -S upgrade_tool EF {IMG}
echo {SUDO_PW} | sudo -S upgrade_tool UF {IMG}
echo "=== DONE $(date) ==="
echo {SUDO_PW} | sudo -S upgrade_tool LD
"""

    stdin, stdout, stderr = ssh.exec_command(f"bash -c '{script.replace(chr(39), chr(39)+'\"'+\"'\"+'\"'+chr(39))}'", timeout=7200)
    # simpler: write script file via sftp
    sftp = ssh.open_sftp()
    with sftp.file("/home/fy/rk_flash/flash.sh", "w") as f:
        f.write(script)
    sftp.close()

    chan = ssh.get_transport().open_session()
    chan.exec_command("chmod +x ~/rk_flash/flash.sh && ~/rk_flash/flash.sh")
    print("Flash started in background on VM, log:", LOG)

    # stream log tail
    for i in range(360):  # up to 60 min
        time.sleep(10)
        stdin2, stdout2, stderr2 = ssh.exec_command(f"tail -20 {LOG} 2>/dev/null; echo '---'; grep -E 'DONE|Error|fail|Fail|Success|success|100%' {LOG} 2>/dev/null | tail -5")
        out = stdout2.read().decode(errors="replace")
        print(f"\n[{i*10}s]", out[-1500:])
        if "=== DONE" in out or (i > 3 and "=== DONE" in open_via_ssh(ssh, LOG)):
            break
        if "Error" in out and "LF not supported" not in out:
            pass

    ssh.close()

def open_via_ssh(ssh, path):
    stdin, stdout, stderr = ssh.exec_command(f"cat {path}")
    return stdout.read().decode(errors="replace")

if __name__ == "__main__":
    main()
