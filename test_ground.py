# Ground test: validate line detection + control pipeline without arming
# Place blue tape on floor, run this, walk tape left/right to verify readings

import time
import config
from pid import PID
from line_detector import LineDetector
from mavlink_comm import MAVLinkComm

print("=" * 55)
print("GROUND TEST — Line Following Pipeline Validation")
print("=" * 55)

# Camera
print("[1/3] Opening camera...")
ld = LineDetector()
if not ld.open():
    print("FAIL: Camera not available")
    exit(1)

# FC connection (optional, test line even without FC)
print("[2/3] Connecting FC...")
fc = MAVLinkComm()
fc_ok = fc.connect()
if fc_ok:
    print(f"      FC: mode={fc.mode}, armed={fc.armed}")
    if fc.mode.upper() != "GUIDED":
        print("      WARN: Not in GUIDED mode, velocity cmds will be blocked")
else:
    print("      WARN: FC not connected, testing line detection only")

# PID (just for display)
pid = PID(kp=config.LINE_KP, ki=config.LINE_KI, kd=config.LINE_KD,
          max_i=config.LINE_MAX_I, max_out=config.LINE_MAX_OUT)

print("[3/3] Starting line detection loop...")
print("      Place blue tape under camera, move it around.")
print("      Ctrl+C to stop.")
print()
print(f"{'Off(cm)':>8} {'Ang(deg)':>8} {'Valid':>6} {'PID vy':>8} {'FPS':>5} {'FC mode':>10}")
print("-" * 55)

last_t = time.time()
try:
    while True:
        now = time.time()
        dt = now - last_t
        last_t = now
        if dt <= 0:
            dt = 0.001

        state = ld.get_line_state()
        vy = 0.0
        if state["valid"]:
            vy = pid.update(state["offset_cm"], dt)

        fc_mode = fc.mode if fc_ok else "N/A"
        print(
            f"{state['offset_cm']:>+8.1f} "
            f"{state['angle_deg']:>+8.1f} "
            f"{'YES' if state['valid'] else '  NO':>6} "
            f"{vy:>+8.3f} "
            f"{ld.get_fps():>5.0f} "
            f"{fc_mode:>10}",
            end="\r"
        )

except KeyboardInterrupt:
    pass
finally:
    ld.release()
    if fc_ok:
        fc.close()
    print("\nDone.")
