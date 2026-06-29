# MJPEG HTTP streamer for camera focus adjustment
# Run on RK3588 board, view on Windows browser via ADB port forward

import subprocess
import sys
import os
from http.server import HTTPServer, BaseHTTPRequestHandler
import config

WIDTH = config.CAMERA_WIDTH
HEIGHT = config.CAMERA_HEIGHT
FPS = min(config.CAMERA_FPS, 30)
PORT = 8080
CAMERA = f"/dev/video{config.CAMERA_DEVICE}"

BOUNDARY = b"--boundary\r\n"

class MJPEGHandler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path == "/":
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=--boundary")
            self.end_headers()

            cmd = [
                "ffmpeg",
                "-f", "v4l2",
                "-input_format", "mjpeg",
                "-video_size", f"{WIDTH}x{HEIGHT}",
                "-framerate", str(FPS),
                "-i", CAMERA,
                "-c", "copy",
                "-f", "mjpeg",
                "-q:v", "2",
                "pipe:1"
            ]

            proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
            buf = b""

            try:
                while True:
                    chunk = proc.stdout.read(4096)
                    if not chunk:
                        break
                    buf += chunk

                    # Find complete JPEG frames (FF D8 ... FF D9)
                    while True:
                        start = buf.find(b"\xff\xd8")
                        end = buf.find(b"\xff\xd9", start)
                        if start == -1 or end == -1:
                            break
                        jpg = buf[start:end + 2]
                        buf = buf[end + 2:]

                        self.wfile.write(BOUNDARY)
                        self.wfile.write(b"Content-Type: image/jpeg\r\n")
                        self.wfile.write(f"Content-Length: {len(jpg)}\r\n\r\n".encode())
                        self.wfile.write(jpg)
                        self.wfile.write(b"\r\n")
            except (BrokenPipeError, ConnectionResetError):
                pass
            finally:
                proc.kill()
                proc.wait()
        else:
            self.send_error(404)

print(f"Starting MJPEG stream: {WIDTH}x{HEIGHT}@{FPS}fps on port {PORT}")
server = HTTPServer(("0.0.0.0", PORT), MJPEGHandler)
try:
    server.serve_forever()
except KeyboardInterrupt:
    server.shutdown()
