#!/usr/bin/env python3
"""Deploy core files to board and start flight_controller."""
import time
import paramiko

HOST = "192.168.137.12"
USER = "firefly"
PASSWORD = "firefly"
FILES = [
    "config.py", "pid.py", "line_detector.py", "mavlink_comm.py", "tof_reader.py",
    "gutter_detector.py", "test_gutter_detect.py", "gutter_preview.py",
    "flight_controller.py", "flight_preview.py", "bench_hud.py",
    "snap_cam.py", "fix_cam_now.sh", "start_gutter_test.sh", "start_gutter_preview.sh",
]
LOCAL = r"D:\3588调"


def main():
    c = paramiko.SSHClient()
    c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    c.connect(HOST, username=USER, password=PASSWORD, timeout=20, allow_agent=False, look_for_keys=False)
    sftp = c.open_sftp()
    for name in FILES:
        sftp.put(LOCAL + "\\" + name, "/tmp/" + name)
        print("UPLOAD", name)
    sftp.close()

    cmds = [
        "sudo cp /tmp/config.py /tmp/pid.py /tmp/line_detector.py /tmp/mavlink_comm.py "
        "/tmp/tof_reader.py /tmp/gutter_detector.py /tmp/test_gutter_detect.py /tmp/gutter_preview.py "
        "/tmp/flight_controller.py /tmp/flight_preview.py /tmp/bench_hud.py "
        "/tmp/snap_cam.py /tmp/fix_cam_now.sh /tmp/start_gutter_test.sh /tmp/start_gutter_preview.sh /home/firefly/",
        "pkill -f 'mavlink_relay|bench_hud|blue_line_viewer|flight_controller' 2>/dev/null; "
        "fuser -k 8080/tcp 2>/dev/null; sleep 2",
        "v4l2-ctl -d /dev/video0 -c exposure_auto=1 -c exposure_absolute=10 -c gain=80 2>/dev/null; "
        "nohup python3 /home/firefly/flight_controller.py >>/tmp/flight.log 2>&1 &",
    ]
    for cmd in cmds:
        c.exec_command(cmd, timeout=30)

    time.sleep(5)
    stdin, stdout, stderr = c.exec_command(
        "pgrep -af flight_controller; "
        "curl -s -o /dev/null -w 'http:%{http_code}' http://127.0.0.1:8080/; echo; "
        "curl -s http://127.0.0.1:8080/state; echo; "
        "tail -10 /tmp/flight.log",
        timeout=20,
    )
    print(stdout.read().decode())
    err = stderr.read().decode()
    if err:
        print(err, file=__import__("sys").stderr)
    c.close()


if __name__ == "__main__":
    main()
