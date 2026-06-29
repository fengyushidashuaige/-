#!/usr/bin/env python3
import paramiko, time, os, sys
ROOT = os.path.dirname(os.path.abspath(__file__))
files = ["gutter_flight_preview.py", "gutter_detector.py", "config.py", "test_gutter_fc_loop.py"]
c = paramiko.SSHClient()
c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
c.connect("192.168.137.12", username="firefly", password="firefly", timeout=15)
sftp = c.open_sftp()
for f in files:
    local = os.path.join(ROOT, f)
    sftp.put(local, "/tmp/" + f)
    print("uploaded", f, os.path.getsize(local))
sftp.close()
c.exec_command("echo firefly | sudo -S cp /tmp/gutter_flight_preview.py /tmp/gutter_detector.py "
               "/tmp/config.py /tmp/test_gutter_fc_loop.py /home/")
time.sleep(1)
_, o, _ = c.exec_command("python3 -m py_compile /home/gutter_flight_preview.py && echo SYNTAX_OK")
time.sleep(1)
print("compile:", o.read().decode().strip())
_, o, _ = c.exec_command("grep -n '_PREVIEW_HTML' /home/gutter_flight_preview.py | head -1")
print("file:", o.read().decode().strip())
c.exec_command("pkill -9 -f test_gutter_fc_loop 2>/dev/null; fuser -k 8080/tcp 2>/dev/null")
time.sleep(2)
c.exec_command("cd /home && nohup python3 -u test_gutter_fc_loop.py --device 23 --preview-port 8080 "
               "--armed-only --forward >>/tmp/gutter_flight.log 2>&1 &")
time.sleep(10)
_, o, _ = c.exec_command("pgrep -af test_gutter_fc_loop; grep 'worker' /tmp/gutter_flight.log | tail -1; "
                         "env -u http_proxy curl -s http://127.0.0.1:8080/state | head -c 400")
print(o.read().decode())
c.close()
