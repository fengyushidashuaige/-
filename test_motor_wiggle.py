#!/usr/bin/env python3
"""
Bench motor test WITHOUT line detection - easy to hear/see motor difference.
No props. Arms once, disables auto-disarm, wiggles vy left/right.

  pkill mavlink_relay; pkill test_line_fc_loop
  python3 test_motor_wiggle.py
"""
import signal
import sys
import time

from mavlink_comm import MAVLinkComm

GUIDED = ("GUIDED", "GUIDED_NOGPS", "AUTO")


def main():
    fc = MAVLinkComm()
    if not fc.connect():
        sys.exit(1)

    for name in ("GUIDED_NOGPS", "GUIDED"):
        for _ in range(10):
            fc.set_mode(name)
            time.sleep(0.4)
            if fc.mode.upper() in GUIDED:
                break
        if fc.mode.upper() in GUIDED:
            break

    fc.bench_disable_auto_disarm(0)
    print("Arming in 3s...", flush=True)
    time.sleep(3)
    for _ in range(15):
        if fc.armed:
            break
        fc.arm()
        time.sleep(0.5)

    if not fc.armed:
        print("FAIL: could not arm")
        fc.close()
        sys.exit(1)

    print("Wiggle test: vy +0.2 / -0.2 every 4s. Ctrl+C to stop.", flush=True)
    running = True

    def stop(*_):
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, stop)
    phase = 0
    t_phase = time.time()
    try:
        while running:
            now = time.time()
            if now - t_phase >= 4.0:
                phase = (phase + 1) % 3
                t_phase = now
                label = ("RIGHT +0.2", "LEFT -0.2", "STOP")[phase]
                print(f"--- {label} ---", flush=True)

            vy = (0.2, -0.2, 0.0)[phase]
            if fc.mode.upper() in GUIDED and fc.armed:
                fc.send_velocity(0, vy, 0, 0)
            else:
                print(f"WARN mode={fc.mode} armed={fc.armed}", flush=True)
            time.sleep(0.05)
    finally:
        for _ in range(10):
            fc.send_velocity(0, 0, 0, 0)
            time.sleep(0.02)
        fc.disarm()
        fc.close()
        print("Done.", flush=True)


if __name__ == "__main__":
    main()
