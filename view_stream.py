# MJPEG TCP viewer - displays camera stream from RK3588 for focus adjustment
# Usage: python view_stream.py
# Requires: ADB port forward: adb forward tcp:8080 tcp:8080

import socket
import cv2
import numpy as np

HOST = "localhost"
PORT = 8080

print(f"Connecting to {HOST}:{PORT}...")
sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
sock.connect((HOST, PORT))
print("Connected. Press 'q' to quit.")

buf = b""
jpg_start = b"\xff\xd8"
jpg_end = b"\xff\xd9"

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
            cv2.imshow("Camera - Focus Adjustment", img)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                sock.close()
                cv2.destroyAllWindows()
                exit(0)
