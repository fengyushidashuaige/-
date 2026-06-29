#!/usr/bin/env python3
import paramiko, time, json, os
ROOT = os.path.dirname(os.path.abspath(__file__))
c = paramiko.SSHClient()
c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
c.connect("192.168.137.12", username="firefly", password="firefly", timeout=15)
sftp = c.open_sftp()
for f in ["gutter_detector.py", "config.py", "gutter_flight_preview.py", "test_gutter_fc_loop.py"]:
    sftp.put(os.path.join(ROOT, f), "/tmp/" + f)
sftp.close()
c.exec_command("echo firefly | sudo -S cp /tmp/gutter_detector.py /tmp/config.py "
               "/tmp/gutter_flight_preview.py /tmp/test_gutter_fc_loop.py /home/")
time.sleep(1)
c.exec_command("pkill -9 -f test_gutter_fc_loop; fuser -k 8080/tcp 2>/dev/null; rm -f /home/__pycache__/*.pyc")
time.sleep(2)
c.exec_command("cd /home && nohup python3 -u test_gutter_fc_loop.py --device 23 --preview-port 8080 "
               "--armed-only --forward >>/tmp/gutter_flight.log 2>&1 &")
time.sleep(12)
_, o, _ = c.exec_command(
    "grep -E 'Scene tune|Brightness|Camera opened|Frame probe' /tmp/gutter_flight.log | tail -6; "
    "env -u http_proxy curl -s http://127.0.0.1:8080/state"
)
raw = o.read().decode()
print(raw)
for line in raw.split("\n"):
    if line.startswith("{"):
        j = json.loads(line)
        print("\nvalid:", j.get("valid"), "mode:", j.get("blue_mode"),
              "markers:", j.get("blue_markers"), "conf:", j.get("confidence"),
              "held:", j.get("held"), "fps:", j.get("fps"))
        break
c.close()
