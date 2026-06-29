#!/usr/bin/env python3
import paramiko, time
c = paramiko.SSHClient()
c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
c.connect("192.168.137.12", username="firefly", password="firefly", timeout=15)

def run(cmd, wait=2):
    _, o, e = c.exec_command(cmd)
    time.sleep(wait)
    out = o.read().decode(errors="replace")
    err = e.read().decode(errors="replace")
    return out, err

print("=== syntax check ===")
out, err = run("python3 -m py_compile /home/gutter_flight_preview.py /home/gutter_detector.py /home/test_gutter_fc_loop.py 2>&1; echo EXIT:$?", 1)
print(out or err)

print("=== kill old ===")
run("pkill -9 -f test_gutter_fc_loop 2>/dev/null; fuser -k 8080/tcp 2>/dev/null; sleep 1", 2)

print("=== start ===")
run("cd /home && nohup python3 -u test_gutter_fc_loop.py --device 23 --preview-port 8080 --armed-only --forward >>/tmp/gutter_flight.log 2>&1 &", 1)

print("=== wait 8s ===")
time.sleep(8)

print("=== proc ===")
print(run("pgrep -af test_gutter_fc_loop", 1)[0])

print("=== log tail ===")
print(run("tail -30 /tmp/gutter_flight.log", 1)[0])

print("=== state ===")
print(run("env -u http_proxy curl -s http://127.0.0.1:8080/state 2>&1 | head -c 500", 2)[0])

c.close()
