#!/usr/bin/env python3
"""Scan RK3588 UARTs for a MAVLink heartbeat without sending control commands."""

import glob
import time
from pymavlink import mavutil


PORTS = ["/dev/ttyS8", "/dev/ttyS7", "/dev/ttyS6", "/dev/ttyS3"]
PORTS += [p for p in sorted(glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*")) if p not in PORTS]
BAUDS = [115200, 57600, 921600, 460800]


def try_port(port, baud):
    try:
        mav = mavutil.mavlink_connection(port, baud=baud, autoreconnect=False)
        msg = mav.wait_heartbeat(timeout=2)
        mav.close()
        if msg is None:
            return None
        mode = mavutil.mode_string_v10(msg)
        armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
        return mode, armed, msg.get_srcSystem(), msg.get_srcComponent()
    except Exception as exc:
        return f"ERR: {exc}"


def main():
    print("Scanning MAVLink heartbeat candidates...")
    for port in PORTS:
        for baud in BAUDS:
            t0 = time.time()
            result = try_port(port, baud)
            elapsed = time.time() - t0
            if isinstance(result, tuple):
                mode, armed, sysid, compid = result
                print(f"FOUND {port} @ {baud}: mode={mode} armed={armed} sys={sysid} comp={compid}")
                return
            if result:
                print(f"{port} @ {baud}: {result}")
            else:
                print(f"{port} @ {baud}: no heartbeat ({elapsed:.1f}s)")
    print("No MAVLink heartbeat found.")


if __name__ == "__main__":
    main()
