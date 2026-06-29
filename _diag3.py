#!/usr/bin/env python3
import paramiko, time
c = paramiko.SSHClient()
c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
c.connect("192.168.137.12", username="firefly", password="firefly", timeout=15)
cmds = [
    "grep -n 'PREVIEW\\|Traceback\\|Error\\|8080' /tmp/gutter_flight.log | tail -30",
    "ls -la /proc/6080/fd 2>/dev/null | head -5 || echo no6080",
    "python3 -c \"import socket; s=socket.socket(); r=s.connect_ex(('127.0.0.1',8080)); print('connect',r); s.close()\"",
    "grep -n 'preview.start\\|GutterFlightPreview' /home/test_gutter_fc_loop.py",
]
for cmd in cmds:
    print("\n===", cmd[:80], "===")
    _, o, _ = c.exec_command(cmd)
    time.sleep(1)
    print(o.read().decode(errors="replace")[:2000])
c.close()
