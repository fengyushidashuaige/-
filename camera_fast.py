# Minimal low-latency MJPEG server
# Single-threaded, one ffmpeg instance reused for all clients

import subprocess
import socketserver
import threading
import time
import config

WIDTH = config.CAMERA_WIDTH
HEIGHT = config.CAMERA_HEIGHT
PORT = 8080
CAMERA = f"/dev/video{config.CAMERA_DEVICE}"

BOUNDARY = b"--boundary\r\n"
HEADER = (
    b"HTTP/1.0 200 OK\r\n"
    b"Content-Type: multipart/x-mixed-replace; boundary=--boundary\r\n"
    b"Cache-Control: no-cache\r\n"
    b"Pragma: no-cache\r\n"
    b"Connection: close\r\n"
    b"\r\n"
)

# Shared ffmpeg output buffer
frame_buf = b""
frame_lock = threading.Lock()
latest_frame = None

def ffmpeg_worker():
    global latest_frame
    cmd = [
        "ffmpeg", "-f", "v4l2", "-input_format", "mjpeg",
        "-video_size", f"{WIDTH}x{HEIGHT}", "-framerate", "30",
        "-i", CAMERA, "-c", "copy", "-f", "mjpeg",
        "-q:v", "8", "pipe:1"
    ]
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
    buf = b""
    while True:
        chunk = proc.stdout.read(4096)
        if not chunk:
            break
        buf += chunk
        while True:
            start = buf.find(b"\xff\xd8")
            end = buf.find(b"\xff\xd9", start)
            if start == -1 or end == -1:
                break
            jpg = buf[start:end + 2]
            buf = buf[end + 2:]
            with frame_lock:
                latest_frame = jpg
    proc.kill()
    proc.wait()

# Start ffmpeg in background
worker = threading.Thread(target=ffmpeg_worker, daemon=True)
worker.start()

# Wait for first frame
print("Waiting for first frame...")
while latest_frame is None:
    time.sleep(0.1)
print(f"MJPEG stream ready: {WIDTH}x{HEIGHT} on port {PORT}")

class Handler(socketserver.BaseRequestHandler):
    def handle(self):
        self.request.sendall(HEADER)
        while True:
            with frame_lock:
                frame = latest_frame
            if frame:
                self.request.sendall(BOUNDARY)
                self.request.sendall(b"Content-Type: image/jpeg\r\n")
                self.request.sendall(f"Content-Length: {len(frame)}\r\n\r\n".encode())
                self.request.sendall(frame)
                self.request.sendall(b"\r\n")
            time.sleep(0.03)  # ~30fps cap

server = socketserver.TCPServer(("0.0.0.0", PORT), Handler)
server.serve_forever()
