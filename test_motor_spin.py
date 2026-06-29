#!/usr/bin/env python3
"""
Spin each motor one-by-one (NO props still OK to hear/see which motor turns).
Much clearer than velocity-on-ground bench test.

  pkill -f 'test_|mavlink_relay|flight_controller'
  python3 test_motor_spin.py
"""
import signal
import sys
import time

from pymavlink import mavutil

import config
from mavlink_comm import MAVLinkComm

MOTOR_COUNT = 4
THROTTLE_PCT = 18
SPIN_SEC = 2.5


def spin_motor(fc: MAVLinkComm, motor: int):
    fc.mav.mav.command_long_send(
        fc.mav.target_system,
        fc.mav.target_component,
        mavutil.mavlink.MAV_CMD_DO_MOTOR_TEST,
        0,
        float(motor),
        0.0,                 # throttle type: 0 = percentage
        float(THROTTLE_PCT),
        float(SPIN_SEC),
        0, 0, 0,
    )
    print(f"[SPIN] Motor {motor} @ {THROTTLE_PCT}% for {SPIN_SEC}s", flush=True)


def main():
    fc = MAVLinkComm()
    if not fc.connect():
        sys.exit(1)

    for name in ("GUIDED_NOGPS", "GUIDED"):
        for _ in range(8):
            fc.set_mode(name)
            time.sleep(0.4)
            if fc.mode.upper() in ("GUIDED", "GUIDED_NOGPS"):
                break
        if fc.mode.upper() in ("GUIDED", "GUIDED_NOGPS"):
            break

    fc.bench_disable_auto_disarm(0)
    print("Arming in 3s (one time)...", flush=True)
    time.sleep(3)
    for _ in range(12):
        if fc.armed:
            break
        fc.arm()
        time.sleep(0.5)

    if not fc.armed:
        print("FAIL: cannot arm - check PreArm in last MP session or safety switch")
        fc.close()
        sys.exit(1)

    print("Watch/listen: motor 1 -> 2 -> 3 -> 4, repeat. Ctrl+C to stop.", flush=True)
    running = True

    def stop(*_):
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, stop)
    try:
        while running:
            for m in range(1, MOTOR_COUNT + 1):
                if not running:
                    break
                if not fc.armed:
                    print("WARN: disarmed, stopping", flush=True)
                    running = False
                    break
                spin_motor(fc, m)
                time.sleep(SPIN_SEC + 0.8)
    finally:
        fc.disarm()
        fc.close()
        print("Done.", flush=True)


if __name__ == "__main__":
    main()
