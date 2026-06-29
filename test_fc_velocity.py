#!/usr/bin/env python3
"""
Verify FC accepts velocity commands from the board (before line-following tuning).

Prerequisites:
  - Stop mavlink_relay.py (only one program on /dev/ttyS8)
  - Mission Planner disconnected OR use MP only to watch (not relay at same time)
  - Outdoor / clear area, props on only when ready

Usage:
  # 1) Link + mode check only
  python3 test_fc_velocity.py

  # 2) Send zero velocity at 10Hz (GUIDED, disarmed) - proves command path
  python3 test_fc_velocity.py --send --seconds 5

  # 3) Armed hover test: YOU arm + takeoff via RC first, then:
  python3 test_fc_velocity.py --send --require-armed --vy 0.08 --seconds 3
"""
import argparse
import sys
import time

import config
from mavlink_comm import MAVLinkComm


def wait_mode(fc, want, timeout=8.0):
    t0 = time.time()
    while time.time() - t0 < timeout:
        if fc.mode.upper() == want:
            return True
        time.sleep(0.2)
    return False


def main():
    parser = argparse.ArgumentParser(description="FC velocity command test")
    parser.add_argument("--send", action="store_true", help="Actually send velocity commands")
    parser.add_argument("--seconds", type=float, default=5.0, help="Send duration")
    parser.add_argument("--rate", type=float, default=10.0, help="Command rate Hz")
    parser.add_argument("--vx", type=float, default=0.0, help="Forward m/s (body)")
    parser.add_argument("--vy", type=float, default=0.0, help="Right m/s (body)")
    parser.add_argument("--vz", type=float, default=0.0, help="Down m/s (body)")
    parser.add_argument("--yaw-rate", type=float, default=0.0, help="Yaw rate rad/s")
    parser.add_argument(
        "--require-armed",
        action="store_true",
        help="Only send motion when FC is armed",
    )
    parser.add_argument(
        "--request-guided",
        action="store_true",
        help="Request GUIDED mode before sending",
    )
    args = parser.parse_args()

    print("=" * 60)
    print("FC VELOCITY COMMAND TEST")
    print("=" * 60)
    print("Ensure mavlink_relay.py is STOPPED before running this.")
    print()

    fc = MAVLinkComm()
    if not fc.connect():
        print("FAIL: no MAVLink heartbeat")
        sys.exit(1)

    time.sleep(0.5)
    print(f"Mode={fc.mode}  Armed={fc.armed}  Alt={fc.altitude:.2f}m  GS={fc.groundspeed:.2f}m/s")

    if args.request_guided:
        fc.set_guided_mode()
        if wait_mode(fc, "GUIDED"):
            print("OK: GUIDED mode active")
        else:
            print(f"WARN: still in {fc.mode} - switch GUIDED in Mission Planner / RC")

    if not args.send:
        print()
        print("Link OK. To test command path (disarmed, GUIDED):")
        print("  python3 test_fc_velocity.py --request-guided --send --seconds 5")
        print()
        print("To test small lateral motion (armed + hovering first):")
        print("  python3 test_fc_velocity.py --send --require-armed --vy 0.08 --seconds 3")
        fc.close()
        return

    if fc.mode.upper() not in ("GUIDED", "AUTO"):
        print(f"ABORT: mode is {fc.mode}, need GUIDED (use --request-guided or MP)")
        fc.close()
        sys.exit(1)

    if args.require_armed and not fc.armed:
        print("ABORT: --require-armed but FC is not armed")
        fc.close()
        sys.exit(1)

    if any(abs(v) > 0 for v in (args.vx, args.vy, args.vz, args.yaw_rate)):
        print()
        print(f"Motion in {args.seconds:.1f}s: vx={args.vx} vy={args.vy} vz={args.vz} yaw={args.yaw_rate}")
        if not args.require_armed:
            print("WARN: disarmed - FC may ignore velocity (this still tests the link)")
        for i in range(5, 0, -1):
            print(f"  starting in {i}...", flush=True)
            time.sleep(1)

    dt = 1.0 / max(args.rate, 1.0)
    gs0 = fc.groundspeed
    t_end = time.time() + args.seconds
    n = 0
    try:
        while time.time() < t_end:
            fc.send_velocity(args.vx, args.vy, args.vz, args.yaw_rate)
            n += 1
            if n % int(max(args.rate, 1)) == 0:
                print(
                    f"  sent={n} mode={fc.mode} armed={fc.armed} "
                    f"gs={fc.groundspeed:.2f}m/s alt={fc.altitude:.2f}m",
                    flush=True,
                )
            time.sleep(dt)
    finally:
        for _ in range(10):
            fc.send_velocity(0, 0, 0, 0)
            time.sleep(0.05)
        fc.close()

    print()
    print(f"Done. commands={n}  groundspeed {gs0:.2f} -> {fc.groundspeed:.2f} m/s")
    if args.require_armed and abs(fc.groundspeed - gs0) < 0.05 and any(
        abs(v) > 0.02 for v in (args.vx, args.vy)
    ):
        print("WARN: little speed change - check GUIDED, arm, GPS/EKF, or command direction")
    else:
        print("If armed with motion cmd, you should see/sense movement or groundspeed change.")


if __name__ == "__main__":
    main()
