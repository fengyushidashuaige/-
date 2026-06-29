#!/usr/bin/env python3
"""Simple HTTP/HTTPS proxy server for sharing PC internet with the board."""
import socket
import threading
import select
import sys

HOST = '127.0.0.1'
PORT = 18888
BUFSIZE = 65536


def handle_client(client_sock):
    """Handle a single client connection."""
    try:
        # Read the request
        request = client_sock.recv(BUFSIZE)
        if not request:
            client_sock.close()
            return

        # Parse the first line to determine if it's CONNECT (HTTPS) or regular HTTP
        first_line = request.split(b'\n')[0].decode('utf-8', errors='ignore')
        print(f"[*] {first_line.strip()}")

        if first_line.startswith('CONNECT'):
            # HTTPS tunnel
            handle_connect(client_sock, first_line, request)
        else:
            # Regular HTTP
            handle_http(client_sock, request)
    except Exception as e:
        print(f"[!] Error: {e}")
    finally:
        try:
            client_sock.close()
        except Exception:
            pass


def handle_http(client_sock, request):
    """Forward HTTP request to remote server."""
    try:
        # Extract host from Host header
        host = None
        port = 80
        for line in request.split(b'\r\n'):
            if line.lower().startswith(b'host:'):
                host = line.split(b':')[1].strip().decode()
                if ':' in host:
                    host, port_str = host.rsplit(':', 1)
                    port = int(port_str)
                break

        if not host:
            client_sock.sendall(b'HTTP/1.1 400 Bad Request\r\n\r\n')
            return

        # Connect to remote server
        remote = socket.create_connection((host, port), timeout=10)
        remote.sendall(request)

        # Bidirectional relay
        relay(client_sock, remote)
    except Exception as e:
        print(f"[!] HTTP error: {e}")


def handle_connect(client_sock, first_line, request):
    """Handle HTTPS CONNECT tunnel."""
    try:
        # Parse the CONNECT line: CONNECT host:port HTTP/1.1
        parts = first_line.split()
        if len(parts) < 2:
            client_sock.sendall(b'HTTP/1.1 400 Bad Request\r\n\r\n')
            return

        host_port = parts[1]
        if ':' in host_port:
            host, port = host_port.rsplit(':', 1)
            port = int(port)
        else:
            host, port = host_port, 443

        # Connect to remote server
        remote = socket.create_connection((host, port), timeout=10)

        # Tell client the tunnel is established
        client_sock.sendall(b'HTTP/1.1 200 Connection Established\r\n\r\n')

        # Bidirectional relay (encrypted traffic passes through untouched)
        relay(client_sock, remote)
    except Exception as e:
        print(f"[!] CONNECT error: {e}")
        try:
            client_sock.sendall(b'HTTP/1.1 502 Bad Gateway\r\n\r\n')
        except Exception:
            pass


def relay(a, b):
    """Bidirectional relay between two sockets."""
    sockets = [a, b]
    try:
        while True:
            r, _, _ = select.select(sockets, [], [], 30)
            if not r:
                break
            for sock in r:
                data = sock.recv(BUFSIZE)
                if not data:
                    return
                dest = b if sock is a else a
                dest.sendall(data)
    except Exception:
        pass
    finally:
        try:
            a.close()
        except Exception:
            pass
        try:
            b.close()
        except Exception:
            pass


def main():
    print(f"Starting HTTP/HTTPS proxy on {HOST}:{PORT}")
    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind((HOST, PORT))
    server.listen(50)
    print(f"Proxy listening on {HOST}:{PORT}")
    print("Press Ctrl+C to stop")

    try:
        while True:
            client, addr = server.accept()
            print(f"[+] Connection from {addr}")
            t = threading.Thread(target=handle_client, args=(client,), daemon=True)
            t.start()
    except KeyboardInterrupt:
        print("\nShutting down...")
    finally:
        server.close()


if __name__ == '__main__':
    main()
