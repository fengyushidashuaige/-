#!/usr/bin/env python3
"""Deploy line-following stack and start on board (replace gutter loop)."""
import os
import time
import paramiko

HOST = os.environ.get("BOARD_HOST", "192.168.137.12")
USER = os.environ.get("BOARD_USER", "firefly")
PASS = os.environ.get("BOARD_PASS", "firefly")
ROOT = os.path.dirname(os.path.abspath(__file__))

# 单线巡线核心
FILES = [
    "config.py",
    "pid.py",
    "line_detector.py",
    "mavlink_comm.py",
    "tof_reader.py",
    "test_line_fc_loop.py",
    "flight_controller.py",
    "flight_preview.py",
    "blue_line_viewer.py",
    "start_line_board.sh",
]

# mode: "fc" = flight_controller + preview; "loop" = test_line_fc_loop only
MODE = os.environ.get("LINE_MODE", "fc")


def run(c, cmd, wait=2):
    _, o, e = c.exec_command(cmd)
    time.sleep(wait)
    return o.read().decode(errors="replace"), e.read().decode(errors="replace")


def main():
    c = paramiko.SSHClient()
    c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    c.connect(HOST, username=USER, password=PASS, timeout=15)
    sftp = c.open_sftp()
    for name in FILES:
        local = os.path.join(ROOT, name)
        sftp.put(local, "/tmp/" + name)
        print("uploaded", name)
    sftp.close()

    for name in FILES:
        run(c, f"echo {PASS} | sudo -S cp /tmp/{name} /home/")

    stop = (
        "pkill -9 -f 'python3 -u flight_controller.py' 2>/dev/null; "
        "pkill -9 -f 'python3 -u test_gutter_fc_loop.py' 2>/dev/null; "
        "pkill -9 -f 'python3 -u gutter_preview.py' 2>/dev/null; "
        "pkill -9 -f 'python3 -u test_line_fc_loop.py' 2>/dev/null; "
        "pkill -9 -f 'python3 -u blue_line_viewer.py' 2>/dev/null; "
        "fuser -k 8080/tcp 2>/dev/null; sleep 2"
    )
    print(run(c, stop)[0])

    if MODE == "loop":
        start = (
            "cd /home && CAMERA_DEVICE=23 nohup python3 -u test_line_fc_loop.py "
            "--armed-only >>/tmp/line_fc.log 2>&1 &"
        )
        log = "/tmp/line_fc.log"
    else:
        start = (
            "cd /home && : > /tmp/line_flight.log && "
            "CAMERA_DEVICE=23 CAMERA_AUTO_TUNE=0 "
            "nohup python3 -u flight_controller.py "
            "--no-forward >>/tmp/line_flight.log 2>&1 &"
        )
        log = "/tmp/line_flight.log"

    run(c, start, 1)
    time.sleep(8)
    print("proc:", run(c, "pgrep -af 'flight_controller|test_line_fc' || echo NONE")[0])
    print("http:", run(c, "env -u http_proxy curl -s -o /dev/null -w '%{http_code}' http://127.0.0.1:8080/")[0])
    print("state:", run(c, "env -u http_proxy curl -s http://127.0.0.1:8080/state | head -c 280")[0])
    print("log:", run(c, f"tail -8 {log}")[0])
    c.close()
    print(f"\nLine mode ({MODE}) on http://{HOST}:8080/")


if __name__ == "__main__":
    main()
