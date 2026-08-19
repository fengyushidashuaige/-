#!/usr/bin/env python3
"""
Bridge FC UART <-> TCP so Mission Planner can use RK3588 as telemetry.

Default: /dev/ttyS7 @ 115200  <-->  TCP 0.0.0.0:5760

Mission Planner:
  Connection type: TCP
  Remote host: 192.168.137.12
  Remote Port: 5760
  (or: tcp:192.168.137.12:5760 depending on MP version)

Do NOT run ntrip_rtcm_inject on the same UART while this bridge is up.
Use Mission Planner NTRIP inject instead.
"""

from __future__ import print_function

import argparse
import select
import socket
import sys
import time

import serial


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--uart", default="/dev/ttyS7")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--listen", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=5760)
    args = ap.parse_args()

    print("Opening %s @ %s" % (args.uart, args.baud))
    ser = serial.Serial(args.uart, args.baud, timeout=0)
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((args.listen, args.port))
    srv.listen(1)
    srv.settimeout(1.0)
    print("TCP listening on %s:%s — connect Mission Planner via TCP" % (args.listen, args.port))
    print("Example: host=192.168.137.12 port=%s" % args.port)

    client = None
    last_log = 0.0
    rx_uart = tx_uart = 0

    try:
        while True:
            # accept client
            if client is None:
                try:
                    client, addr = srv.accept()
                    client.setblocking(False)
                    print("GCS connected from", addr)
                    rx_uart = tx_uart = 0
                except socket.timeout:
                    pass

            rlist = [ser, srv]
            if client is not None:
                rlist.append(client)

            readable, _, _ = select.select(rlist, [], [], 0.2)

            if srv in readable:
                # another connection while busy: reject or replace
                try:
                    c2, addr2 = srv.accept()
                    if client is None:
                        client = c2
                        client.setblocking(False)
                        print("GCS connected from", addr2)
                    else:
                        print("reject extra GCS", addr2)
                        c2.close()
                except Exception:
                    pass

            if ser in readable:
                data = ser.read(4096)
                if data:
                    rx_uart += len(data)
                    if client is not None:
                        try:
                            client.sendall(data)
                        except Exception as ex:
                            print("client send fail:", ex)
                            try:
                                client.close()
                            except Exception:
                                pass
                            client = None

            if client is not None and client in readable:
                try:
                    data = client.recv(4096)
                except Exception:
                    data = b""
                if not data:
                    print("GCS disconnected")
                    try:
                        client.close()
                    except Exception:
                        pass
                    client = None
                else:
                    tx_uart += len(data)
                    try:
                        ser.write(data)
                    except Exception as ex:
                        print("uart write fail:", ex)

            now = time.time()
            if now - last_log >= 5.0:
                print(
                    "[%s] client=%s uart->tcp=%sB tcp->uart=%sB"
                    % (
                        time.strftime("%H:%M:%S"),
                        "yes" if client else "no",
                        rx_uart,
                        tx_uart,
                    )
                )
                rx_uart = tx_uart = 0
                last_log = now
    except KeyboardInterrupt:
        print("stop")
    finally:
        try:
            if client:
                client.close()
        except Exception:
            pass
        try:
            srv.close()
        except Exception:
            pass
        try:
            ser.close()
        except Exception:
            pass


if __name__ == "__main__":
    sys.exit(main() or 0)
