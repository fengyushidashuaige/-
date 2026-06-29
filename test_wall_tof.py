#!/usr/bin/env python3
"""Test left-side laser TOF on wall UART. Ctrl+C to stop."""
import sys
import time

import config
from tof_reader import TFMiniReader


def main():
    port = config.WALL_TOF_PORT
    if len(sys.argv) > 1:
        port = sys.argv[1]
    print(f"Wall TOF test on {port} @ {config.TOF_BAUD}", flush=True)
    tof = TFMiniReader(port, config.TOF_BAUD)
    if not tof.open():
        print("FAIL: cannot open port. Check wiring and WALL_TOF_PORT in config.py")
        sys.exit(1)
    print("Reading... move hand/wall in front of left sensor.", flush=True)
    try:
        while True:
            d = tof.read_distance()
            if d is None:
                d = tof.get_last_distance()
            age = tof.get_elapsed()
            if d is not None:
                flag = "CLOSE!" if d < config.WALL_MIN_CM else "ok"
                print(f"distance={d:4d} cm  age={age:.2f}s  setpoint={config.WALL_SETPOINT_CM}  [{flag}]   ", end="\r", flush=True)
            else:
                print(f"no frame yet (TFMini 0x59 0x59 protocol?)     ", end="\r", flush=True)
            time.sleep(0.05)
    except KeyboardInterrupt:
        print("\nDone.", flush=True)
    finally:
        tof.close()


if __name__ == "__main__":
    main()
