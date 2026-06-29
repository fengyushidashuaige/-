#!/usr/bin/env python3
import paramiko
import time

HOST, USER, PASS = "192.168.137.12", "firefly", "firefly"
LOCAL = r"D:\3588调"
FILES = [
    "config.py", "pid.py", "line_detector.py", "mavlink_comm.py", "tof_reader.py",
    "flight_controller.py", "flight_preview.py", "bench_hud.py", "snap_cam.py", "fix_cam_now.sh",
]

def run(c, cmd, timeout=25):
    stdin, stdout, stderr = c.exec_command(cmd, timeout=timeout)
    out = stdout.read().decode(errors="replace")
    err = stderr.read().decode(errors="replace")
    code = stdout.channel.recv_exit_status()
    return code, out, err

c = paramiko.SSHClient()
c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
c.connect(HOST, username=USER, password=PASS, timeout=20, allow_agent=False, look_for_keys=False)

sftp = c.open_sftp()
for name in FILES:
    sftp.put(LOCAL + "\\" + name, "/tmp/" + name)
    print("UPLOAD", name)
sftp.close()

cp = "sudo cp " + " ".join("/tmp/" + f for f in FILES) + " /home/"
code, out, err = run(c, cp)
print("CP", code, err.strip())

run(c, "pkill -f 'mavlink_relay|bench_hud|blue_line_viewer|flight_controller' 2>/dev/null; fuser -k 8080/tcp 2>/dev/null; sleep 2")
run(c, "v4l2-ctl -d /dev/video0 -c exposure_auto=1 -c exposure_absolute=10 -c gain=80 2>/dev/null")
run(c, "cd /home && nohup python3 flight_controller.py >>/tmp/flight.log 2>&1 &")
time.sleep(8)

code, out, err = run(c, (
    "ls -la /home/flight_controller.py /home/config.py; "
    "pgrep -af 'python3.*flight_controller'; "
    "grep 'control=' /tmp/flight.log | tail -1; "
    "tail -6 /tmp/flight.log; "
    "curl -s --max-time 4 http://127.0.0.1:8080/state"
))
print("=== STATUS ===")
print(out)
if err:
    print("ERR:", err)
c.close()
