#!/usr/bin/env python3
"""Lightweight MJPEG focus viewer for the USB camera."""

import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer
from socketserver import ThreadingMixIn

import cv2

import config


WIDTH = config.CAMERA_WIDTH
HEIGHT = config.CAMERA_HEIGHT
FPS = 30
PORT = 8080
CAMERA = f"/dev/video{config.CAMERA_DEVICE}"
BOUNDARY = b"--frame\r\n"

latest_jpg = None
latest_info = "starting"
lock = threading.Lock()


def capture_worker():
    global latest_jpg, latest_info

    cap = cv2.VideoCapture(CAMERA, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)
    cap.set(cv2.CAP_PROP_FPS, FPS)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

    if not cap.isOpened():
        with lock:
            latest_info = f"failed to open {CAMERA}"
        return

    frame_count = 0
    fps_value = 0
    t0 = time.time()

    while True:
        ok, frame = cap.read()
        if not ok:
            time.sleep(0.02)
            continue

        frame_count += 1
        now = time.time()
        if now - t0 >= 1.0:
            fps_value = frame_count / (now - t0)
            frame_count = 0
            t0 = now

        cv2.putText(
            frame,
            f"{CAMERA} {WIDTH}x{HEIGHT} fps:{fps_value:.0f}",
            (10, 24),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            (0, 255, 255),
            2,
        )
        ok, jpg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 75])
        if ok:
            with lock:
                latest_jpg = jpg.tobytes()
                latest_info = f"ok fps={fps_value:.0f}"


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
<title>Focus Viewer</title>
<style>body{margin:0;background:#111;color:#eee;font-family:monospace;text-align:center}
img{max-width:100vw;max-height:92vh}</style></head>
<body><h3>Focus Viewer - refresh if stream stops</h3><img src="/stream"></body></html>"""
            )
            return

        if self.path != "/stream":
            self.send_error(404)
            return

        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-cache")
        self.end_headers()

        while True:
            with lock:
                frame = latest_jpg
            if frame is None:
                time.sleep(0.05)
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
    threading.Thread(target=capture_worker, daemon=True).start()
    print(f"Focus viewer starting on http://0.0.0.0:{PORT}/ using {CAMERA}", flush=True)
    ThreadingHTTPServer(("0.0.0.0", PORT), Handler).serve_forever()


if __name__ == "__main__":
    main()
