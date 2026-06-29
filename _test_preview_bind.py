#!/usr/bin/env python3
import paramiko, time
c = paramiko.SSHClient()
c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
c.connect("192.168.137.12", username="firefly", password="firefly", timeout=15)
run = lambda cmd, w=2: (time.sleep(w), c.exec_command(cmd)[1].read().decode(errors="replace"))[1]

print("kill main")
print(run("pkill -9 -f test_gutter_fc_loop; sleep 1"))

print("standalone preview test")
print(run("cd /home && python3 -u -c \""
"from gutter_flight_preview import GutterFlightPreview; import time, socket; "
"p=GutterFlightPreview(port=8080); p.start(); "
"time.sleep(1); print('connect', socket.socket().connect_ex(('127.0.0.1',8080))); "
"time.sleep(2); print('ok')\" 2>&1", 5))

print("ss")
print(run("ss -tlnp | grep 8080 || echo NO8080"))

print("restart main")
run("cd /home && nohup python3 -u test_gutter_fc_loop.py --device 23 --preview-port 8080 "
    "--armed-only --forward >>/tmp/gutter_flight.log 2>&1 &", 1)
time.sleep(8)
print(run("pgrep -af test_gutter_fc_loop | grep -v bash"))
print(run("ss -tlnp | grep 8080 || echo NO8080"))
print(run("env -u http_proxy curl -s --max-time 3 http://127.0.0.1:8080/state | head -c 300"))
c.close()
