#!/usr/bin/env python3
"""
Pure FC yaw-rate test — NO camera, NO vision PID.
Use this FIRST to verify MAVLink / GUIDED / yaw_rate path.

Prerequisites:
  - pkill mavlink_relay / other programs on /dev/ttyS8
  - RC: take off in AltHold, hover, manually switch GUIDED
  - Props clear, small yaw rate only

Usage (on board):
  python3 test_yaw_comm.py --yaw-rate 0.10 --seconds 4
  python3 test_yaw_comm.py --yaw-rate -0.10 --seconds 4   # opposite direction
"""
import argparse
import sys
import time

from mavlink_comm import MAVLinkComm

GUIDED_MODES = ("GUIDED", "GUIDED_NOGPS", "AUTO")


def main():
    parser = argparse.ArgumentParser(description="Pure MAVLink yaw-rate comm test")
    parser.add_argument("--yaw-rate", type=float, default=0.10,
                        help="Fixed yaw rate rad/s (+ = ArduPilot CW from above)")
    parser.add_argument("--seconds", type=float, default=4.0)
    parser.add_argument("--rate-hz", type=float, default=10.0)
    parser.add_argument("--skip-confirm", action="store_true")
    args = parser.parse_args()

    print("=" * 60)
    print("YAW COMM TEST (no camera)")
    print("=" * 60)
    print("Stop mavlink_relay / flight_controller on /dev/ttyS8 first.")
    print()

    fc = MAVLinkComm()
    if not fc.connect():
        print("FAIL: no MAVLink heartbeat")
        sys.exit(1)

    time.sleep(0.5)
    print(f"Mode={fc.mode}  Armed={fc.armed}  Heading={fc.heading:.1f}°")
    print()
    print("Take off (AltHold), hover, switch GUIDED on RC, then continue.")
    if not args.skip_confirm:
        try:
            input("Press Enter when hovering in GUIDED (armed)... ")
        except EOFError:
            pass

    if fc.mode.upper() not in GUIDED_MODES:
        print(f"ABORT: mode is {fc.mode}, need GUIDED (switch on RC, not auto)")
        fc.close()
        sys.exit(1)
    if not fc.armed:
        print("WARN: FC not armed — may not yaw")

    yr = args.yaw_rate
    print(f"Sending yaw_rate={yr:+.3f} rad/s for {args.seconds:.1f}s ...")
    print("(ArduPilot: +yaw_rate = clockwise when viewed from above)")
    print()

    dt = 1.0 / max(args.rate_hz, 1.0)
    h0 = fc.heading
    t_end = time.time() + args.seconds
    n = 0
    try:
        while time.time() < t_end:
            fc.send_velocity(0.0, 0.0, 0.0, yr)
            n += 1
            if n % max(1, int(args.rate_hz)) == 0:
                print(
                    f"  tx yaw={yr:+.3f}  heading={fc.heading:6.1f}°  "
                    f"mode={fc.mode}  armed={fc.armed}",
                    flush=True,
                )
            time.sleep(dt)
    finally:
        for _ in range(15):
            fc.send_velocity(0.0, 0.0, 0.0, 0.0)
            time.sleep(0.05)
        h1 = fc.heading
        fc.close()

    dh = ((h1 - h0 + 180) % 360) - 180
    print()
    print(f"Done. commands={n}  heading {h0:.1f}° -> {h1:.1f}°  (delta {dh:+.1f}°)")
    if fc.armed and abs(dh) < 2.0 and abs(yr) > 0.03:
        print("WARN: heading barely changed — check GUIDED, arm, or serial conflict")
    else:
        print("If heading moved, MAVLink yaw path OK — next test vision yaw.")


if __name__ == "__main__":
    main()
