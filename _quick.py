#!/usr/bin/env python3
import paramiko, time
c = paramiko.SSHClient()
c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
c.connect("192.168.137.12", username="firefly", password="firefly", timeout=10)
_, o, _ = c.exec_command("pgrep -af test_gutter; ss -tlnp; python3 -c 'import socket;print(8080, socket.socket().connect_ex((\"127.0.0.1\",8080)))'")
time.sleep(2)
print(o.read().decode())
c.close()
