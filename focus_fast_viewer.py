#!/usr/bin/env python3
"""Low-latency focus viewer that serves camera MJPEG frames without re-encoding."""

import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer
from socketserver import ThreadingMixIn

import config


WIDTH = config.CAMERA_WIDTH
HEIGHT = config.CAMERA_HEIGHT
FPS = 60
PORT = 8080
CAMERA = f"/dev/video{config.CAMERA_DEVICE}"
BOUNDARY = b"--frame\r\n"

latest_frame = None
latest_fps = 0.0
frame_lock = threading.Lock()


def ffmpeg_worker():
    global latest_frame, latest_fps

    while True:
        cmd = [
            "ffmpeg",
            "-hide_banner",
            "-loglevel", "error",
            "-f", "v4l2",
            "-input_format", "mjpeg",
            "-video_size", f"{WIDTH}x{HEIGHT}",
            "-framerate", str(FPS),
            "-i", CAMERA,
            "-c", "copy",
            "-f", "mjpeg",
            "pipe:1",
        ]
        proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        buf = b""
        count = 0
        t0 = time.time()

        try:
            while True:
                chunk = proc.stdout.read(16384)
                if not chunk:
                    break
                buf += chunk

                while True:
                    start = buf.find(b"\xff\xd8")
                    end = buf.find(b"\xff\xd9", start + 2)
                    if start < 0 or end < 0:
                        if len(buf) > 2_000_000:
                            buf = buf[-1024:]
                        break

                    jpg = buf[start:end + 2]
                    buf = buf[end + 2:]
                    count += 1
                    now = time.time()
                    if now - t0 >= 1.0:
                        latest_fps = count / (now - t0)
                        count = 0
                        t0 = now

                    with frame_lock:
                        latest_frame = jpg
        finally:
            try:
                proc.kill()
                proc.wait(timeout=1)
            except Exception:
                pass
        time.sleep(0.5)


class ThreadingHTTPServer(ThreadingMixIn, HTTPServer):
    daemon_threads = True


class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path in ("/", "/index.html"):
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.end_headers()
            self.wfile.write(
                b"""<!doctype html><html><head><meta charset="utf-8">
<title>Fast Focus Viewer</title>
<style>body{margin:0;background:#111;color:#eee;font-family:monospace;text-align:center}
img{max-width:100vw;max-height:94vh}</style></head>
<body><div>Fast Focus Viewer - MJPEG passthrough</div><img src="/stream"></body></html>"""
            )
            return

        if self.path == "/status":
            self.send_response(200)
            self.send_header("Content-Type", "text/plain")
            self.end_headers()
            with frame_lock:
                has_frame = latest_frame is not None
            self.wfile.write(f"camera={CAMERA} fps={latest_fps:.1f} frame={has_frame}\n".encode())
            return

        if self.path != "/stream":
            self.send_error(404)
            return

        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-cache")
        self.end_headers()

        while True:
            with frame_lock:
                frame = latest_frame
            if frame is None:
                time.sleep(0.02)
                continue
            try:
                self.wfile.write(BOUNDARY)
                self.wfile.write(b"Content-Type: image/jpeg\r\n")
                self.wfile.write(f"Content-Length: {len(frame)}\r\n\r\n".encode())
                self.wfile.write(frame)
                self.wfile.write(b"\r\n")
                time.sleep(1.0 / FPS)
            except (BrokenPipeError, ConnectionResetError):
                break

    def log_message(self, fmt, *args):
        return


def main():
    threading.Thread(target=ffmpeg_worker, daemon=True).start()
    print(f"Fast focus viewer: http://0.0.0.0:{PORT}/ using {CAMERA} {WIDTH}x{HEIGHT}@{FPS}", flush=True)
    ThreadingHTTPServer(("0.0.0.0", PORT), Handler).serve_forever()


if __name__ == "__main__":
    main()
