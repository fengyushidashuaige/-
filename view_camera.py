# Real-time camera viewer for RK3588 focus adjustment
# Connects to MJPEG TCP stream forwarded via ADB
# Usage: python view_camera.py

import socket
import cv2
import numpy as np

HOST = "localhost"
PORT = 8080

print(f"Connecting to {HOST}:{PORT}... Press 'q' to quit.")

sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
sock.settimeout(5)

try:
    sock.connect((HOST, PORT))
except Exception as e:
    print(f"Failed to connect: {e}")
    print("Make sure: adb forward tcp:8080 tcp:8080 && camera-stream service is running on board")
    exit(1)

sock.settimeout(None)
print("Connected. Camera preview window should open...")

buf = b""
jpg_start = b"\xff\xd8"
jpg_end = b"\xff\xd9"

cv2.namedWindow("Camera - Focus Adjustment (q to quit)", cv2.WINDOW_NORMAL)
cv2.resizeWindow("Camera - Focus Adjustment (q to quit)", 1280, 720)

try:
    while True:
        data = sock.recv(4096)
        if not data:
            break
        buf += data

        while True:
            start = buf.find(jpg_start)
            end = buf.find(jpg_end, start)
            if start == -1 or end == -1:
                break
            jpg = buf[start:end + 2]
            buf = buf[end + 2:]

            img = cv2.imdecode(np.frombuffer(jpg, dtype=np.uint8), cv2.IMREAD_COLOR)
            if img is not None:
                cv2.imshow("Camera - Focus Adjustment (q to quit)", img)
                if cv2.waitKey(1) & 0xFF == ord('q'):
                    raise KeyboardInterrupt
except KeyboardInterrupt:
    pass
finally:
    sock.close()
    cv2.destroyAllWindows()
    print("Done.")
