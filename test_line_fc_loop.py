#!/usr/bin/env python3
"""
End-to-end: blue tape offset -> PID -> MAVLink -> FC motors.

  python3 test_line_fc_loop.py --auto          # auto GUIDED + arm (no props OK)
  python3 test_line_fc_loop.py --armed-only    # manual RC arm/mode
"""
import argparse
import signal
import sys
import time

import config
from line_detector import LineDetector
from mavlink_comm import MAVLinkComm
from pid import PID

GUIDED_MODES = ("GUIDED", "GUIDED_NOGPS", "AUTO")


class LineFCLoopTest:
    def __init__(self, armed_only: bool, auto: bool, duration: float, log_every: float):
        self.armed_only = armed_only
        self.auto = auto
        self.duration = duration
        self.log_every = log_every
        self.running = True
        self.ld = None
        self.fc = None
        self.line_pid = PID(
            kp=config.LINE_KP, ki=config.LINE_KI, kd=config.LINE_KD,
            max_i=config.LINE_MAX_I, max_out=config.LINE_MAX_OUT,
        )
        self.yaw_pid = PID(
            kp=config.YAW_KP, ki=config.YAW_KI, kd=config.YAW_KD,
            max_i=config.YAW_MAX_I, max_out=config.YAW_MAX_OUT,
        )
        self._filtered_offset = 0.0
        self._last_log = 0.0
        self._last_mode_req = 0.0
        self._t0 = time.time()
        self._disarm_notified = False

    def setup(self):
        self.ld = LineDetector()
        if not self.ld.open():
            return False
        self.fc = MAVLinkComm()
        if not self.fc.connect():
            return False
        return True

    def auto_prepare(self):
        print("[AUTO] Requesting GUIDED_NOGPS then GUIDED...", flush=True)
        for name in ("GUIDED_NOGPS", "GUIDED"):
            for _ in range(12):
                self.fc.set_mode(name)
                time.sleep(0.4)
                if self.fc.mode.upper() in GUIDED_MODES:
                    print(f"[AUTO] Mode OK: {self.fc.mode}", flush=True)
                    break
            if self.fc.mode.upper() in GUIDED_MODES:
                break

        if self.fc.mode.upper() not in GUIDED_MODES:
            print(f"[AUTO] WARN: still {self.fc.mode}", flush=True)

        print("[AUTO] Disable auto-disarm on ground (DISARM_DELAY=0)...", flush=True)
        self.fc.bench_disable_auto_disarm(0)

        print("[AUTO] Arming in 3s (NO PROPS assumed)...", flush=True)
        for i in range(3, 0, -1):
            print(f"  {i}...", flush=True)
            time.sleep(1)

        for _ in range(15):
            if self.fc.armed:
                print("[AUTO] Armed OK - will NOT repeat arm commands", flush=True)
                return
            self.fc.arm()
            time.sleep(0.5)
        print(f"[AUTO] WARN: arm failed, armed={self.fc.armed}", flush=True)

    def stop(self):
        self.running = False
        if self.fc:
            for _ in range(10):
                self.fc.send_velocity(0, 0, 0, 0)
                time.sleep(0.02)
            if self.auto:
                self.fc.disarm()
            self.fc.close()
        if self.ld:
            self.ld.release()

    def _maybe_auto_fix(self, now):
        if not self.auto:
            return
        if now - self._last_mode_req > 3.0 and self.fc.mode.upper() not in GUIDED_MODES:
            self.fc.set_guided_nogps_mode()
            self._last_mode_req = now
        if self.auto and not self.fc.armed and not self._disarm_notified:
            print("[AUTO] WARN: FC disarmed - hold still, not re-arming (avoid beep loop)", flush=True)
            self._disarm_notified = True

    def _log_line(self, st, vy, yaw, reason):
        line = (
            f"valid={'Y' if st['valid'] else 'N'} "
            f"off={st['offset_cm']:+.1f}cm "
            f"vy={vy:+.3f} yaw={yaw:+.3f} "
            f"gs={self.fc.groundspeed:.2f} "
            f"mode={self.fc.mode} armed={self.fc.armed} "
            f"[{reason}]"
        )
        print(line, flush=True)

    def run(self):
        print("=" * 65, flush=True)
        print("LINE -> FC CLOSED LOOP TEST  (vx=0)", flush=True)
        print("=" * 65, flush=True)
        if self.auto:
            self.auto_prepare()

        last = time.time()
        self._t0 = time.time()

        while self.running:
            now = time.time()
            if self.duration > 0 and now - self._t0 >= self.duration:
                print("[DONE] duration reached", flush=True)
                break

            dt = now - last
            last = now
            if dt <= 0:
                dt = 0.001

            self._maybe_auto_fix(now)
            st = self.ld.get_line_state()
            vy = 0.0
            yaw = 0.0
            send = True
            reason = "OK"

            if not self.fc.mode_allows_velocity():
                send = False
                reason = f"mode={self.fc.mode}"

            if self.armed_only and not self.fc.armed:
                send = False
                reason = "need armed"

            if self.auto and not self.fc.armed:
                send = False
                reason = "disarmed"

            if send:
                alpha = config.OFFSET_FILTER_ALPHA
                raw = st["offset_cm"]
                self._filtered_offset = alpha * raw + (1 - alpha) * self._filtered_offset
                off = 0.0
                if abs(self._filtered_offset * config.PIXELS_PER_CM) >= config.OFFSET_DEADBAND_PX:
                    off = self._filtered_offset

                if st["valid"]:
                    vy = self.line_pid.update(off, dt)
                    ang = st["angle_deg"]
                    if abs(ang) < config.ANGLE_DEADBAND_DEG:
                        ang = 0.0
                    yaw = self.yaw_pid.update(-ang, dt)

                vy = max(-config.MAX_LATERAL_SPEED, min(config.MAX_LATERAL_SPEED, vy))
                self.fc.send_velocity(0.0, vy, 0.0, yaw)
            else:
                self.fc.send_velocity(0, 0, 0, 0)
                if not st["valid"]:
                    self.line_pid.reset()
                    self.yaw_pid.reset()

            if now - self._last_log >= self.log_every:
                self._log_line(st, vy, yaw, reason)
                self._last_log = now

            time.sleep(0.03)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--armed-only", action="store_true")
    parser.add_argument(
        "--auto",
        action="store_true",
        help="Auto switch GUIDED/GUIDED_NOGPS and arm via MAVLink",
    )
    parser.add_argument("--duration", type=float, default=0.0, help="Stop after N seconds (0=forever)")
    parser.add_argument("--log-every", type=float, default=0.5, help="Log line interval seconds")
    args = parser.parse_args()

    if args.auto:
        args.armed_only = False

    t = LineFCLoopTest(args.armed_only, args.auto, args.duration, args.log_every)
    if not t.setup():
        print("Setup failed", flush=True)
        sys.exit(1)

    def on_sig(*_):
        print("\nStopping...", flush=True)
        t.stop()
        sys.exit(0)

    signal.signal(signal.SIGINT, on_sig)
    signal.signal(signal.SIGTERM, on_sig)
    try:
        t.run()
    finally:
        t.stop()


if __name__ == "__main__":
    main()
