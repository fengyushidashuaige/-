#!/usr/bin/env python3
import paramiko, time, json
c = paramiko.SSHClient()
c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
c.connect("192.168.137.12", username="firefly", password="firefly", timeout=10)
_, o, _ = c.exec_command(
    "grep 'worker' /tmp/gutter_flight.log | tail -1; "
    "env -u http_proxy curl -s http://127.0.0.1:8080/state; "
    "env -u http_proxy curl -s -o /dev/null -w 'mask_bytes:%{size_download}\\n' http://127.0.0.1:8080/mask"
)
time.sleep(3)
raw = o.read().decode()
print(raw)
try:
    lines = raw.strip().split("\n")
    for i, line in enumerate(lines):
        if line.startswith("{"):
            j = json.loads(line)
            print("\n--- parsed ---")
            print("status:", j.get("status"))
            print("fps:", j.get("fps"), "preview_fps:", j.get("preview_fps"))
            print("hud_lines:", j.get("hud_lines"))
            print("battery_v:", j.get("battery_v"))
            print("valid:", j.get("valid"), "offset:", j.get("offset_px"))
            break
except Exception as e:
    print("parse err", e)
c.close()
