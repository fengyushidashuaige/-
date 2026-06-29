#!/usr/bin/env python3
import paramiko, json, time
c = paramiko.SSHClient()
c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
c.connect("192.168.137.12", username="firefly", password="firefly", timeout=15)

cmds = [
    "pgrep -af test_gutter_fc_loop || echo NO_PROC",
    "grep -E 'PREVIEW|worker|Flight HUD' /tmp/gutter_flight.log | tail -5",
    "env -u http_proxy curl -s -o /dev/null -w 'video:%{http_code} %{size_download}b\\n' http://127.0.0.1:8080/video",
    "env -u http_proxy curl -s -o /dev/null -w 'mask:%{http_code} %{size_download}b\\n' http://127.0.0.1:8080/mask",
    "env -u http_proxy curl -s http://127.0.0.1:8080/state",
    "head -c 200 /home/gutter_flight_preview.py",
]
for cmd in cmds:
    print("===", cmd[:60], "===")
    _, o, e = c.exec_command(cmd)
    print(o.read().decode(errors="replace"))
    err = e.read().decode(errors="replace")
    if err.strip():
        print("ERR:", err)
    time.sleep(0.3)
c.close()
