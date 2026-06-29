#!/usr/bin/env python3
"""
Yaw-only follow test: align heading to blue tape angle, no forward / lateral.

  pkill -f mavlink_relay bench_hud flight_controller test_
  python3 test_yaw_only.py --auto

Outdoor: GPS + GUIDED, hover ~1m, tape under camera, rotate tape or body.
"""
import argparse
import signal
import sys
import time

import config
from line_detector import LineDetector
from mavlink_comm import MAVLinkComm
from pid import PID

GUIDED = ("GUIDED", "GUIDED_NOGPS", "AUTO")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--auto", action="store_true", help="Auto GUIDED + arm once")
    parser.add_argument("--yaw-max", type=float, default=None,
                        help="Max yaw rate rad/s (default YAW_MAX_OUT)")
    args = parser.parse_args()

    yaw_max = args.yaw_max if args.yaw_max is not None else config.YAW_MAX_OUT
    yaw_pid = PID(
        kp=config.YAW_KP, ki=config.YAW_KI, kd=config.YAW_KD,
        max_i=config.YAW_MAX_I, max_out=yaw_max,
    )

    ld = LineDetector()
    if not ld.open():
        sys.exit(1)

    fc = MAVLinkComm()
    if not fc.connect():
        ld.release()
        sys.exit(1)

    if args.auto:
        for name in ("GUIDED_NOGPS", "GUIDED"):
            for _ in range(8):
                fc.set_mode(name)
                time.sleep(0.4)
                if fc.mode.upper() in GUIDED:
                    break
        fc.bench_disable_auto_disarm(0)
        time.sleep(2)
        for _ in range(12):
            if fc.armed:
                break
            fc.arm()
            time.sleep(0.5)

    print("YAW ONLY: vx=0 vy=0, yaw from line angle_deg. Ctrl+C to stop.", flush=True)
    running = True

    def stop(*_):
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, stop)
    last = time.time()

    try:
        while running:
            now = time.time()
            dt = now - last
            last = now
            st = ld.get_line_state()
            yaw = 0.0

            if st["valid"] and fc.mode.upper() in GUIDED and fc.armed:
                ang = st["angle_deg"]
                if abs(ang) < config.ANGLE_DEADBAND_DEG:
                    ang = 0.0
                yaw = yaw_pid.update(-ang, dt)
                yaw = max(-yaw_max, min(yaw_max, yaw))

            fc.send_velocity(0.0, 0.0, 0.0, yaw)

            print(
                f"valid={'Y' if st['valid'] else 'N'} "
                f"ang={st['angle_deg']:+6.1f} yaw_cmd={yaw:+.3f} "
                f"mode={fc.mode} armed={fc.armed}   ",
                end="\r", flush=True,
            )
            time.sleep(0.03)
    finally:
        for _ in range(10):
            fc.send_velocity(0, 0, 0, 0)
            time.sleep(0.02)
        if args.auto:
            fc.disarm()
        fc.close()
        ld.release()
        print("\nDone.", flush=True)


if __name__ == "__main__":
    main()
