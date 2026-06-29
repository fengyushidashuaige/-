#!/usr/bin/env python3
"""Stop preview/other jobs and start gutter flight loop with preview."""
import os
import time
import paramiko

HOST = os.environ.get("BOARD_HOST", "192.168.137.12")
USER = os.environ.get("BOARD_USER", "firefly")
PASS = os.environ.get("BOARD_PASS", "firefly")
SUDO = f"echo '{PASS}' | sudo -S"


def run(c, cmd, timeout=30):
    _, stdout, stderr = c.exec_command(cmd, timeout=timeout)
    out = stdout.read().decode(errors="replace").strip()
    err = stderr.read().decode(errors="replace").strip()
    return out, err


def main():
    c = paramiko.SSHClient()
    c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    c.connect(HOST, username=USER, password=PASS, timeout=15)

    stop = (
        "pkill -f gutter_preview.py 2>/dev/null || true; "
        "pkill -f test_gutter_fc_loop 2>/dev/null || true; "
        "pkill -f flight_controller.py 2>/dev/null || true; "
        "pkill -f bench_hud.py 2>/dev/null || true; "
        "fuser -k 8080/tcp 2>/dev/null || true; "
        "sleep 2; "
        "pgrep -af 'gutter_preview|test_gutter_fc_loop|flight_controller' || echo all_stopped"
    )
    out, err = run(c, stop)
    print(out)
    if err:
        print(err)

    start = (
        "bash -c 'cd /home && CAMERA_DEVICE=23 "
        "nohup python3 test_gutter_fc_loop.py --device 23 --preview-port 8080 "
        "--armed-only --forward >>/tmp/gutter_flight.log 2>&1 </dev/null &'"
    )
    run(c, start, timeout=8)
    time.sleep(6)

    out, _ = run(c, "pgrep -af test_gutter_fc_loop || echo NOT_RUNNING")
    print(out)
    out, _ = run(c, "curl -s --max-time 5 -o /dev/null -w 'http:%{http_code}' http://127.0.0.1:8080/")
    print("preview:", out)
    out, _ = run(c, "tail -20 /tmp/gutter_flight.log 2>/dev/null || true")
    print(out)
    c.close()
    print(f"\nOpen http://{HOST}:8080/")


if __name__ == "__main__":
    main()
