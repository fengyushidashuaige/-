#!/usr/bin/env python3
"""Setup and flash AIO-3588L via VM SSH."""
import paramiko
import sys
import time

HOST = "192.168.149.129"
USER = "fy"
PASSWORD = "123456"
SUDO_PW = "123456"

def run(ssh, cmd, timeout=120):
    print(f"\n>>> {cmd}")
    stdin, stdout, stderr = ssh.exec_command(cmd, timeout=timeout)
    out = stdout.read().decode(errors="replace")
    err = stderr.read().decode(errors="replace")
    if out:
        print(out)
    if err:
        print(err, file=sys.stderr)
    return out, err

def main():
    ssh = paramiko.SSHClient()
    ssh.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    ssh.connect(HOST, username=USER, password=PASSWORD, timeout=15,
                allow_agent=False, look_for_keys=False)
    print("Connected as", USER)

    run(ssh, "echo %s | sudo -S lsusb" % SUDO_PW)
    run(ssh, "mkdir -p ~/rk_flash")
    run(ssh, "ls -lh ~/rk_flash/ 2>/dev/null; ls -lh ~/Desktop/ ~/Downloads/ 2>/dev/null | head -30")
    run(ssh, "which upgrade_tool rkdeveloptool 2>/dev/null; dpkg -l | grep -i libusb | head -5")
    ssh.close()

if __name__ == "__main__":
    main()
