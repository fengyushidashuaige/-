#!/usr/bin/env python3
"""Deploy gutter_flight_preview fix and restart flight loop."""
import os
import time
import paramiko

HOST = os.environ.get("BOARD_HOST", "192.168.137.12")
USER = os.environ.get("BOARD_USER", "firefly")
PASS = os.environ.get("BOARD_PASS", "firefly")
SUDO = f"echo '{PASS}' | sudo -S"
ROOT = os.path.dirname(os.path.abspath(__file__))

FILES = [
    "gutter_flight_preview.py",
    "gutter_preview.py",
    "gutter_detector.py",
    "test_gutter_fc_loop.py",
    "mavlink_comm.py",
    "config.py",
]


def run(c, cmd, timeout=40):
    _, stdout, stderr = c.exec_command(cmd, timeout=timeout)
    out = stdout.read().decode(errors="replace")
    err = stderr.read().decode(errors="replace")
    return out, err


def main():
    c = paramiko.SSHClient()
    c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    c.connect(HOST, username=USER, password=PASS, timeout=15)
    sftp = c.open_sftp()
    for name in FILES:
        sftp.put(os.path.join(ROOT, name), "/tmp/" + name)
        print("uploaded", name)
    sftp.close()

    install = (
        f"{SUDO} cp /tmp/gutter_flight_preview.py /tmp/gutter_preview.py /tmp/gutter_detector.py "
        "/tmp/test_gutter_fc_loop.py /tmp/mavlink_comm.py /tmp/config.py /home/ && "
        "rm -f /home/__pycache__/gutter_flight_preview*.pyc && "
        "python3 -m py_compile /home/gutter_flight_preview.py /home/test_gutter_fc_loop.py"
    )
    out, err = run(c, install)
    if out.strip():
        print(out.strip())
    if err.strip() and "password" not in err.lower():
        print("ERR:", err.strip())

    stop = (
        "pkill -9 -f gutter_preview.py 2>/dev/null || true; "
        "pkill -9 -f test_gutter_fc_loop 2>/dev/null || true; "
        "fuser -k 8080/tcp 2>/dev/null || true; sleep 2"
    )
    run(c, stop)
    start = (
        "bash -c 'cd /home && CAMERA_DEVICE=23 "
        "nohup python3 test_gutter_fc_loop.py --device 23 --preview-port 8080 "
        "--armed-only --forward >>/tmp/gutter_flight.log 2>&1 </dev/null &'"
    )
    run(c, start, timeout=3)
    time.sleep(6)

    out, _ = run(c, "pgrep -af test_gutter_fc_loop || echo NOT_RUNNING")
    print(out.strip())
    out, _ = run(c, "env -u http_proxy -u https_proxy curl -s --max-time 5 http://127.0.0.1:8080/state | cut -c1-120")
    print("state:", out.strip())
    out, _ = run(c, "tail -8 /tmp/gutter_flight.log 2>/dev/null || true")
    print(out)
    c.close()
    print(f"\nOpen http://{HOST}:8080/")


if __name__ == "__main__":
    main()
