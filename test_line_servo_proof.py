#!/usr/bin/env python3
"""
Prove line offset changes FC motor PWM (SERVO_OUTPUT_RAW).

  python3 test_line_servo_proof.py --auto --seconds 30
"""
import argparse
import sys
import time

import config
from line_detector import LineDetector
from mavlink_comm import MAVLinkComm
from pid import PID

GUIDED = ("GUIDED", "GUIDED_NOGPS", "AUTO")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--auto", action="store_true")
    parser.add_argument("--seconds", type=float, default=30.0)
    args = parser.parse_args()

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

    pid = PID(
        kp=config.LINE_KP, ki=config.LINE_KI, kd=config.LINE_KD,
        max_i=config.LINE_MAX_I, max_out=config.LINE_MAX_OUT,
    )

    print("Move tape L/R under camera. spread = max(PWM)-min(PWM)", flush=True)
    print(f"{'off':>7} {'vy':>7} {'armed':>5} {'servos':>28} {'spread':>6}", flush=True)
    print("-" * 58, flush=True)

    t0 = time.time()
    last = t0
    try:
        while time.time() - t0 < args.seconds:
            now = time.time()
            dt = now - last
            last = now
            st = ld.get_line_state()
            vy = 0.0
            can_send = fc.armed and fc.mode.upper() in GUIDED
            if st["valid"] and can_send:
                vy = pid.update(st["offset_cm"], dt)
                vy = max(-config.MAX_LATERAL_SPEED, min(config.MAX_LATERAL_SPEED, vy))
                fc.send_velocity(0, vy, 0, 0)
            else:
                fc.send_velocity(0, 0, 0, 0)

            servos = fc.get_servo_raw()
            if servos is None:
                servos = ["?", "?", "?", "?"]
                spread = 0
            else:
                spread = max(servos) - min(servos)

            print(
                f"{st['offset_cm']:+7.1f} {vy:+7.3f} "
                f"{str(int(fc.armed)):>5} {str(servos):>28} {spread:6d}",
                flush=True,
            )
            time.sleep(0.5)
    finally:
        for _ in range(5):
            fc.send_velocity(0, 0, 0, 0)
            time.sleep(0.02)
        if args.auto:
            fc.disarm()
        fc.close()
        ld.release()
    print("Done.", flush=True)


if __name__ == "__main__":
    main()
