#!/usr/bin/env python3
import paramiko, time, json
c = paramiko.SSHClient()
c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
c.connect("192.168.137.12", username="firefly", password="firefly", timeout=10)
_, o, _ = c.exec_command(
    "grep -E 'Capture thread|worker' /tmp/gutter_flight.log | tail -3; "
    "env -u http_proxy curl -s http://127.0.0.1:8080/state"
)
time.sleep(3)
raw = o.read().decode()
print(raw)
for line in raw.split("\n"):
    if line.startswith("{"):
        j = json.loads(line)
        print("cam_fps:", j.get("fps"), "preview_fps:", j.get("preview_fps"))
        break
c.close()
