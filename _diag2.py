#!/usr/bin/env python3
import paramiko, time
c = paramiko.SSHClient()
c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
c.connect("192.168.137.12", username="firefly", password="firefly", timeout=15)
cmds = [
    "pgrep -af 'python3 -u test_gutter' || echo DEAD",
    "ss -tlnp | grep 8080 || netstat -tlnp 2>/dev/null | grep 8080 || echo NO8080",
    "tail -40 /tmp/gutter_flight.log",
    "env -u http_proxy curl -v --max-time 3 http://127.0.0.1:8080/state 2>&1 | tail -20",
]
for cmd in cmds:
    print("\n===", cmd[:70], "===")
    _, o, e = c.exec_command(cmd)
    time.sleep(2 if "curl" in cmd else 1)
    print(o.read().decode(errors="replace"))
    err = e.read().decode(errors="replace")
    if err.strip():
        print("STDERR:", err[:500])
c.close()
