#!/usr/bin/env python3
import paramiko

HOST, USER, PASS = "192.168.137.12", "firefly", "firefly"

def run(c, cmd, timeout=15):
    stdin, stdout, stderr = c.exec_command(cmd, timeout=timeout)
    out = stdout.read().decode(errors="replace")
    err = stderr.read().decode(errors="replace")
    code = stdout.channel.recv_exit_status()
    return code, out, err

try:
    c = paramiko.SSHClient()
    c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    c.connect(HOST, username=USER, password=PASS, timeout=8, allow_agent=False, look_for_keys=False)
    print("SSH: OK")
except Exception as e:
    print("SSH: FAIL", e)
    raise SystemExit(1)

checks = [
    ("hostname", "hostname"),
    ("uptime", "uptime"),
    ("ip", "hostname -I"),
    ("fc_port", "ls -la /dev/ttyS8 2>/dev/null || echo no_ttyS8"),
    ("cv2", "cd /home/amov && python3 -c 'import cv2; print(cv2.__version__)' 2>&1"),
    ("fc_proc", "pgrep -af 'python3.*flight_controller' || echo not_running"),
    ("http", "curl -s --max-time 3 -o /dev/null -w '%{http_code}' http://127.0.0.1:8080/ 2>/dev/null || echo 000"),
    ("mavlink", "cd /home/amov && timeout 6 python3 test_fc_diag.py 2>&1 | tail -8"),
]
for label, cmd in checks:
    code, out, err = run(c, cmd)
    text = (out + err).strip().replace("\n", " | ")
    print(f"{label}: {text[:200]}")

c.close()
