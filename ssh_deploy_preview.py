#!/usr/bin/env python3
"""SSH deploy gutter_preview and restart."""
import os
import time
import paramiko

HOST = os.environ.get("BOARD_HOST", "192.168.137.12")
USER = os.environ.get("BOARD_USER", "firefly")
PASS = os.environ.get("BOARD_PASS", "firefly")
ROOT = os.path.dirname(os.path.abspath(__file__))
FILES = [
    "gutter_preview.py", "gutter_flight_preview.py", "gutter_detector.py", "pid.py", "config.py",
    "flight_controller.py", "test_gutter_fc_loop.py", "mavlink_comm.py", "start_preview_now.sh", "start_gutter_flight.sh",
]
SUDO = f"echo '{PASS}' | sudo -S"


def main():
    c = paramiko.SSHClient()
    c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    c.connect(HOST, username=USER, password=PASS, timeout=10, allow_agent=False, look_for_keys=False)
    sftp = c.open_sftp()
    for name in FILES:
        local = os.path.join(ROOT, name)
        sftp.put(local, "/tmp/" + name)
        print("uploaded", name)
    sftp.close()

    install = f"""
{SUDO} cp /tmp/gutter_preview.py /tmp/gutter_flight_preview.py /tmp/gutter_detector.py /tmp/pid.py /tmp/config.py /tmp/flight_controller.py /tmp/test_gutter_fc_loop.py /tmp/mavlink_comm.py /tmp/start_gutter_flight.sh /home/
{SUDO} chmod +x /home/start_gutter_flight.sh
{SUDO} cp /tmp/start_preview_now.sh /home/
{SUDO} chmod +x /home/start_preview_now.sh
python3 -m py_compile /home/gutter_preview.py
"""
    _, stdout, stderr = c.exec_command(install, timeout=20)
    out = stdout.read().decode()
    err = stderr.read().decode()
    if out.strip():
        print(out.strip())
    if err.strip() and "password" not in err.lower():
        print("ERR:", err.strip())

    start_cmd = (
        "cd /home && pkill -9 -f gutter_preview.py 2>/dev/null || true; "
        "fuser -k 8080/tcp 2>/dev/null || true; sleep 1; "
        "CAMERA_DEVICE=23 nohup python3 /home/gutter_preview.py --device 23 --port 8080 "
        ">>/tmp/gutter_preview.log 2>&1 & sleep 3; "
        "pgrep -af gutter_preview.py; "
        "curl -s --max-time 5 -o /dev/null -w 'http:%{http_code}\\n' http://127.0.0.1:8080/"
    )
    _, stdout, stderr = c.exec_command(start_cmd, timeout=30)
    out = stdout.read().decode()
    err = stderr.read().decode()
    if out.strip():
        print(out.strip())
    if err.strip():
        print("ERR:", err.strip())

    time.sleep(2)
    _, stdout, stderr = c.exec_command(
        "grep encode /home/gutter_preview.py | tail -1; pgrep -af gutter_preview.py; curl -s --max-time 5 -o /dev/null -w 'http:%{http_code}\\n' http://127.0.0.1:8080/",
        timeout=15,
    )
    print(stdout.read().decode().strip())
    err2 = stderr.read().decode().strip()
    if err2:
        print("ERR:", err2)
    c.close()
    print("Done -> http://192.168.137.12:8080/")


if __name__ == "__main__":
    main()
