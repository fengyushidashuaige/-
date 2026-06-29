#!/usr/bin/env python3
import paramiko

c = paramiko.SSHClient()
c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
c.connect("192.168.1.243", username="amov", password="amov", timeout=20, allow_agent=False, look_for_keys=False)

cmds = [
    "python3.8 -c 'import cv2; print(cv2.__version__)'",
    "pip3 list 2>/dev/null | grep -i opencv",
    "ls -la /home/.local/lib/python3.8/site-packages/cv2* 2>/dev/null || true",
    "file /usr/lib/python3/dist-packages/cv2.cpython-38-aarch64-linux-gnu.so",
]
for cmd in cmds:
    stdin, stdout, stderr = c.exec_command(cmd, timeout=20)
    out = (stdout.read() + stderr.read()).decode(errors="replace").strip()
    print(cmd)
    print(out)
    print("---")
c.close()
