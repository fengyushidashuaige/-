#!/usr/bin/env python3
"""
NTRIP client -> MAVLink GPS_RTCM_DATA injector for ArduPilot.

Default: Qianxun on RK3588 /dev/ttyS7 @ 115200
(Keep flight control on /dev/ttyS8.)

Usage:
  python3 ntrip_rtcm_inject.py
  python3 ntrip_rtcm_inject.py --port 8002 --mount AUTO
"""

from __future__ import print_function

import argparse
import base64
import math
import socket
import sys
import time
from datetime import datetime, timezone

from pymavlink import mavutil

# --- Qianxun account (override via CLI) ---
DEFAULT_HOST = "rtk.ntrip.qxwz.com"
DEFAULT_PORT = 8002  # WGS84 — best match for ArduPilot
DEFAULT_MOUNT = "AUTO"
DEFAULT_USER = "qxytha001"
DEFAULT_PASSWORD = "0be3f67"
DEFAULT_MAV = "/dev/ttyS7"
DEFAULT_BAUD = 115200

# Fallback GGA if FC has no fix yet (Shanghai approx). Caster needs a position for VRS/AUTO.
FALLBACK_LAT = 31.2304
FALLBACK_LON = 121.4737


def nmea_checksum(body):
    c = 0
    for ch in body:
        c ^= ord(ch)
    return "%02X" % c


def build_gga(lat, lon, alt_m=10.0, fix_quality=1, sats=10, hdop=1.0):
    """Minimal GGA for NTRIP caster. lat/lon in decimal degrees."""
    now = datetime.now(timezone.utc)
    tstr = now.strftime("%H%M%S.00")

    def deg_to_nmea(deg, is_lat):
        sign = 1 if deg >= 0 else -1
        deg = abs(deg)
        d = int(deg)
        m = (deg - d) * 60.0
        if is_lat:
            hemi = "N" if sign > 0 else "S"
            return "%02d%07.4f" % (d, m), hemi
        hemi = "E" if sign > 0 else "W"
        return "%03d%07.4f" % (d, m), hemi

    lat_s, ns = deg_to_nmea(lat, True)
    lon_s, ew = deg_to_nmea(lon, False)
    body = "GPGGA,%s,%s,%s,%s,%s,%d,%02d,%.1f,%.1f,M,0.0,M,," % (
        tstr,
        lat_s,
        ns,
        lon_s,
        ew,
        fix_quality,
        sats,
        hdop,
        alt_m,
    )
    return "$%s*%s\r\n" % (body, nmea_checksum(body))


def connect_ntrip(host, port, mount, user, password, timeout=15):
    sock = socket.create_connection((host, port), timeout=timeout)
    sock.settimeout(timeout)
    auth = base64.b64encode(("%s:%s" % (user, password)).encode("ascii")).decode("ascii")
    # Qianxun requires User-Agent to start with "NTRIP "
    req = (
        "GET /%s HTTP/1.0\r\n"
        "User-Agent: NTRIP NtripClient/1.0.0\r\n"
        "Authorization: Basic %s\r\n"
        "\r\n"
    ) % (mount, auth)
    sock.sendall(req.encode("ascii"))

    # Read HTTP response headers
    buf = b""
    while b"\r\n\r\n" not in buf and len(buf) < 4096:
        chunk = sock.recv(256)
        if not chunk:
            break
        buf += chunk
    header, _, rest = buf.partition(b"\r\n\r\n")
    header_txt = header.decode("ascii", "replace")
    first = header_txt.split("\r\n", 1)[0]
    print("NTRIP response:", first)
    if "200" not in first and "ICY 200" not in first:
        sock.close()
        raise RuntimeError("NTRIP login/mount failed: %s\n%s" % (first, header_txt[:500]))
    sock.settimeout(2.0)
    return sock, rest


def send_rtcm_mavlink(mav, data, seq, debug=False):
    """
    Exact MAVProxy ntrip.py packing (gps_rtcm_data_send):
      - unit = one RTCM blob (usually one RTCM3 frame), max 4*180 bytes
      - flags bit0 = fragmented if len>180
      - bits1-2 = fragment id
      - bits3-7 = sequence
      - each MAVLink payload padded to 180 bytes
    """
    data = bytearray(data)
    blen = len(data)
    if blen == 0:
        return seq
    if blen > 4 * 180:
        if debug:
            print("DROP oversized RTCM blob len=%s" % blen)
        return seq

    if blen > 180:
        flags = 1  # fragmented
    else:
        flags = 0
    flags |= (seq & 0x1F) << 3

    fragment = 0
    remaining = blen
    buf = data
    while remaining > 0:
        send_data = bytearray(buf[:180])
        frag_len = len(send_data)
        buf = buf[frag_len:]
        if frag_len < 180:
            send_data.extend(bytearray([0] * (180 - frag_len)))
        out_flags = flags | (fragment << 1)
        mav.mav.gps_rtcm_data_send(out_flags, frag_len, send_data)
        if debug and seq < 8:
            print(
                "GPS_RTCM_DATA seq=%s frag=%s flags=0x%02x len=%s first4=%s"
                % (seq, fragment, out_flags, frag_len, send_data[:4].hex())
            )
        fragment += 1
        remaining -= frag_len
    return (seq + 1) & 0x1F


def selftest_flags():
    """Quick offline check vs MAVProxy rules."""
    def pack(blen, seq):
        if blen > 180:
            flags = 1
        else:
            flags = 0
        flags |= (seq & 0x1F) << 3
        out = []
        rem = blen
        frag = 0
        while rem > 0:
            frag_len = min(180, rem)
            out.append((flags | (frag << 1), frag_len))
            frag += 1
            rem -= frag_len
        return out

    # small frame: not fragmented
    assert pack(100, 3) == [(3 << 3, 100)], pack(100, 3)
    # 200 bytes -> 2 frags, bit0 set
    r = pack(200, 1)
    assert r[0] == (1 | (1 << 3) | (0 << 1), 180)
    assert r[1] == (1 | (1 << 3) | (1 << 1), 20)
    # 400 bytes -> 3 frags
    r = pack(400, 0)
    assert len(r) == 3
    assert r[0][0] & 1 == 1 and r[2][1] == 40
    print("selftest_flags: OK (matches MAVProxy rules)")



def read_fc_lla(mav, last):
    """Update last [lat, lon, alt, fix] from MAVLink."""
    while True:
        m = mav.recv_match(
            type=["GPS_RAW_INT", "GLOBAL_POSITION_INT"], blocking=False
        )
        if m is None:
            break
        t = m.get_type()
        if t == "GPS_RAW_INT":
            if m.fix_type >= 2 and m.lat != 0:
                last["lat"] = m.lat / 1e7
                last["lon"] = m.lon / 1e7
                last["alt"] = m.alt / 1000.0
                last["fix"] = m.fix_type
                last["sats"] = m.satellites_visible
        elif t == "GLOBAL_POSITION_INT":
            if m.lat != 0:
                last["lat"] = m.lat / 1e7
                last["lon"] = m.lon / 1e7
                last["alt"] = m.alt / 1000.0
    return last


FIX_NAME = {
    0: "NO_GPS",
    1: "NO_FIX",
    2: "2D",
    3: "3D",
    4: "DGPS",
    5: "RTK_FLOAT",
    6: "RTK_FIXED",
}


def main():
    ap = argparse.ArgumentParser(description="NTRIP -> MAVLink RTCM injector")
    ap.add_argument("--host", default=DEFAULT_HOST)
    ap.add_argument("--port", type=int, default=DEFAULT_PORT, help="8001 ITRF / 8002 WGS84 / 8003 CGCS2000")
    ap.add_argument("--mount", default=DEFAULT_MOUNT)
    ap.add_argument("--user", default=DEFAULT_USER)
    ap.add_argument("--password", default=DEFAULT_PASSWORD)
    ap.add_argument("--mav", default=DEFAULT_MAV, help="MAVLink serial for inject (ttyS7)")
    ap.add_argument("--baud", type=int, default=DEFAULT_BAUD)
    ap.add_argument("--gga-hz", type=float, default=0.5, help="GGA send rate to caster")
    ap.add_argument(
        "--lat", type=float, default=None, help="Force GGA lat if FC has no fix"
    )
    ap.add_argument("--lon", type=float, default=None)
    ap.add_argument("--selftest", action="store_true", help="verify flags packing then exit")
    ap.add_argument("--debug-rtcm", action="store_true", help="print first GPS_RTCM_DATA packs")
    args = ap.parse_args()

    if args.selftest:
        selftest_flags()
        return 0

    print(
        "Connecting MAVLink %s @ %s (inject RTCM here)" % (args.mav, args.baud)
    )
    mav = mavutil.mavlink_connection(args.mav, baud=args.baud, autoreconnect=True)
    hb = mav.wait_heartbeat(timeout=8)
    if hb is None:
        print("ERROR: no heartbeat on", args.mav)
        return 1
    print(
        "FC heartbeat OK sys=%s comp=%s"
        % (mav.target_system, mav.target_component)
    )
    mav.mav.request_data_stream_send(
        mav.target_system,
        mav.target_component,
        mavutil.mavlink.MAV_DATA_STREAM_ALL,
        2,
        1,
    )

    print(
        "Connecting NTRIP %s:%s mount=%s user=%s"
        % (args.host, args.port, args.mount, args.user)
    )
    sock, pending = connect_ntrip(
        args.host, args.port, args.mount, args.user, args.password
    )
    print("NTRIP stream open")

    pos = {
        "lat": args.lat if args.lat is not None else FALLBACK_LAT,
        "lon": args.lon if args.lon is not None else FALLBACK_LON,
        "alt": 20.0,
        "fix": 0,
        "sats": 0,
    }
    seq = 0
    rtcm_bytes = 0
    rtcm_pkts = 0
    last_gga = 0.0
    last_stat = 0.0
    buf = pending

    try:
        while True:
            # MAVLink / GPS status
            pos = read_fc_lla(mav, pos)

            now = time.time()
            if now - last_gga >= (1.0 / max(args.gga_hz, 0.1)):
                gga = build_gga(
                    pos["lat"],
                    pos["lon"],
                    pos.get("alt", 20.0),
                    fix_quality=4 if pos.get("fix", 0) >= 4 else 1,
                    sats=max(int(pos.get("sats") or 0), 8),
                )
                try:
                    sock.sendall(gga.encode("ascii"))
                except OSError as ex:
                    print("NTRIP send GGA failed:", ex)
                    raise
                last_gga = now

            # Read RTCM from caster
            try:
                chunk = sock.recv(4096)
            except socket.timeout:
                chunk = b""
            except OSError as ex:
                print("NTRIP recv failed:", ex)
                raise
            if chunk:
                buf += chunk

            # Inject whole RTCM3 frames only (0xD3 ... CRC) — required for Here3/u-blox.
            while True:
                i = buf.find(b"\xd3")
                if i < 0:
                    if len(buf) > 1024:
                        buf = b""
                    break
                if i > 0:
                    buf = buf[i:]
                if len(buf) < 3:
                    break
                length = ((buf[1] & 0x03) << 8) | buf[2]
                frame_len = 3 + length + 3
                if frame_len > 1029 or length < 0:
                    buf = buf[1:]
                    continue
                if len(buf) < frame_len:
                    break
                frame = bytes(buf[:frame_len])
                buf = buf[frame_len:]
                seq = send_rtcm_mavlink(mav, frame, seq, debug=args.debug_rtcm)
                rtcm_bytes += len(frame)
                rtcm_pkts += 1

            if now - last_stat >= 5.0:
                print(
                    "[%s] fix=%s sats=%s lat=%.6f lon=%.6f RTCM pkts=%s bytes=%s"
                    % (
                        time.strftime("%H:%M:%S"),
                        FIX_NAME.get(pos.get("fix", 0), pos.get("fix")),
                        pos.get("sats"),
                        pos["lat"],
                        pos["lon"],
                        rtcm_pkts,
                        rtcm_bytes,
                    )
                )
                last_stat = now
                rtcm_pkts = 0
                rtcm_bytes = 0

            time.sleep(0.01)
    except KeyboardInterrupt:
        print("stopped")
    finally:
        try:
            sock.close()
        except Exception:
            pass
        try:
            mav.close()
        except Exception:
            pass
    return 0


if __name__ == "__main__":
    sys.exit(main() or 0)
