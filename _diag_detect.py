#!/usr/bin/env python3
import paramiko, time, json
c = paramiko.SSHClient()
c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
c.connect("192.168.137.12", username="firefly", password="firefly", timeout=10)
cmds = [
    "pgrep -af test_gutter || echo NO_PROC",
    "grep -E 'GUTTER|Camera|FAIL|Traceback|PREVIEW' /tmp/gutter_flight.log | tail -20",
    "env -u http_proxy curl -s --max-time 4 http://127.0.0.1:8080/state",
    "python3 -c \"import config; print('MODE',config.GUTTER_MODE,'DOWNSCALE',config.GUTTER_DETECT_DOWNSCALE,'EVERY_N',config.GUTTER_DETECT_EVERY_N,'MIN_AREA',config.GUTTER_BLUE_MIN_AREA,'TEXT',config.GUTTER_OVERLAY_TEXT)\"",
    "ls -la /dev/video* 2>/dev/null | tail -5",
]
for cmd in cmds:
    print("\n===", cmd[:70], "===")
    _, o, _ = c.exec_command(cmd)
    time.sleep(2 if "curl" in cmd else 1)
    print(o.read().decode(errors="replace")[:1200])
c.close()
