#!/usr/bin/env python3
"""
Relay MAVLink between flight controller UART and network (UDP + TCP).

Mission Planner (PC 192.168.137.1):
  UDP Client -> 192.168.137.12:14550
  TCP        -> 192.168.137.12:5760

Stop flight_controller before starting (one UART user).
"""
import argparse
import os
import socket
import sys
import threading
import time

import serial

import config


class Relay:
    def __init__(self, ser, gcs_host, udp_port, tcp_port, listen):
        self.ser = ser
        self.gcs = (gcs_host, udp_port)
        self.udp_port = udp_port
        self.tcp_port = tcp_port
        self.listen = listen
        self.gcs_addr = None
        self.tcp_client = None
        self.tcp_lock = threading.Lock()
        self.stats = {"s2u": 0, "u2s": 0}
        self.stats_lock = threading.Lock()

    def _note(self, n):
        with self.stats_lock:
            self.stats["s2u"] += n

    def _note_in(self, n):
        with self.stats_lock:
            self.stats["u2s"] += n

    def send_to_gcs(self, data):
        if not data:
            return
        # UDP
        try:
            self.udp_sock.sendto(data, self.gcs_addr or self.gcs)
            self._note(len(data))
        except OSError as exc:
            print(f"[RELAY] UDP send error: {exc}", flush=True)
        # TCP
        with self.tcp_lock:
            client = self.tcp_client
        if client is not None:
            try:
                client.sendall(data)
                self._note(len(data))
            except OSError as exc:
                print(f"[RELAY] TCP send error: {exc}", flush=True)
                with self.tcp_lock:
                    if self.tcp_client is client:
                        self.tcp_client = None

    def write_uart(self, data):
        if not data:
            return
        try:
            self.ser.write(data)
            self._note_in(len(data))
        except serial.SerialException as exc:
            print(f"[RELAY] UART write error: {exc}", flush=True)

    def uart_loop(self):
        while True:
            try:
                n = self.ser.in_waiting
                data = self.ser.read(n if n else 1)
            except serial.SerialException as exc:
                print(f"[RELAY] UART read error: {exc}", flush=True)
                time.sleep(0.5)
                continue
            if data:
                self.send_to_gcs(data)

    def udp_loop(self):
        while True:
            try:
                data, addr = self.udp_sock.recvfrom(4096)
            except OSError as exc:
                print(f"[RELAY] UDP recv error: {exc}", flush=True)
                time.sleep(0.5)
                continue
            if not data:
                continue
            if self.gcs_addr != addr:
                self.gcs_addr = addr
                print(f"[RELAY] UDP GCS linked {addr[0]}:{addr[1]}", flush=True)
            self.write_uart(data)

    def tcp_accept_loop(self):
        while True:
            try:
                client, addr = self.tcp_srv.accept()
            except OSError as exc:
                print(f"[RELAY] TCP accept error: {exc}", flush=True)
                time.sleep(0.5)
                continue
            with self.tcp_lock:
                if self.tcp_client is not None:
                    try:
                        self.tcp_client.close()
                    except OSError:
                        pass
                self.tcp_client = client
            print(f"[RELAY] TCP client connected {addr[0]}:{addr[1]}", flush=True)
            threading.Thread(target=self.tcp_client_loop, args=(client, addr), daemon=True).start()

    def tcp_client_loop(self, client, addr):
        try:
            while True:
                data = client.recv(4096)
                if not data:
                    break
                self.write_uart(data)
        except OSError:
            pass
        finally:
            with self.tcp_lock:
                if self.tcp_client is client:
                    self.tcp_client = None
            try:
                client.close()
            except OSError:
                pass
            print(f"[RELAY] TCP client disconnected {addr[0]}:{addr[1]}", flush=True)

    def setup_udp(self):
        self.udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.udp_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.udp_sock.bind((self.listen, self.udp_port))

    def setup_tcp(self):
        self.tcp_srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.tcp_srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.tcp_srv.bind((self.listen, self.tcp_port))
        self.tcp_srv.listen(1)

    def run(self):
        threading.Thread(target=self.uart_loop, daemon=True).start()
        threading.Thread(target=self.udp_loop, daemon=True).start()
        if self.tcp_port:
            threading.Thread(target=self.tcp_accept_loop, daemon=True).start()
        print("[RELAY] Running. Ctrl+C to stop.", flush=True)
        while True:
            time.sleep(5)
            with self.stats_lock:
                u2s, s2u = self.stats["u2s"], self.stats["s2u"]
                self.stats["u2s"] = self.stats["s2u"] = 0
            tcp_on = self.tcp_client is not None
            print(
                f"[RELAY] 5s: UART->net {s2u} B, net->UART {u2s} B, "
                f"udp_peer={self.gcs_addr} tcp_active={tcp_on}",
                flush=True,
            )


def main():
    parser = argparse.ArgumentParser(description="MAVLink UART <-> UDP/TCP relay")
    parser.add_argument("--port", default=config.FC_PORT)
    parser.add_argument("--baud", type=int, default=config.FC_BAUD)
    parser.add_argument("--gcs", default=os.getenv("GCS_HOST", "192.168.137.1"))
    parser.add_argument("--udp-port", type=int, default=int(os.getenv("MAVLINK_UDP_PORT", "14550")))
    parser.add_argument("--tcp-port", type=int, default=int(os.getenv("MAVLINK_TCP_PORT", "5760")))
    parser.add_argument("--no-tcp", action="store_true")
    parser.add_argument("--listen", default="0.0.0.0")
    args = parser.parse_args()
    tcp_port = 0 if args.no_tcp else args.tcp_port

    print(f"[RELAY] UART {args.port} @ {args.baud}", flush=True)
    print(
        f"[RELAY] UDP {args.listen}:{args.udp_port} -> {args.gcs}:{args.udp_port}",
        flush=True,
    )
    if tcp_port:
        print(f"[RELAY] TCP listen {args.listen}:{tcp_port}", flush=True)

    try:
        ser = serial.Serial(args.port, args.baud, timeout=0.05, write_timeout=0.5)
    except serial.SerialException as exc:
        print(f"[RELAY] Cannot open {args.port}: {exc}", flush=True)
        sys.exit(1)

    relay = Relay(ser, args.gcs, args.udp_port, tcp_port, args.listen)
    try:
        relay.setup_udp()
        if tcp_port:
            relay.setup_tcp()
    except OSError as exc:
        print(f"[RELAY] Bind failed: {exc}", flush=True)
        sys.exit(1)

    try:
        relay.run()
    except KeyboardInterrupt:
        print("\n[RELAY] Stopped.", flush=True)
    finally:
        ser.close()
        relay.udp_sock.close()
        if tcp_port:
            relay.tcp_srv.close()


if __name__ == "__main__":
    main()
