#!/usr/bin/env python3
"""Quick camera capture test."""
import cv2
import time
import config

DEVICE = f"/dev/video{config.CAMERA_DEVICE}"

cap = cv2.VideoCapture(DEVICE, cv2.CAP_V4L2)
if not cap.isOpened():
    print(f"FAIL: cannot open {DEVICE}")
    exit(1)

cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"BGR3"))
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
cap.set(cv2.CAP_PROP_FPS, 30)

w = cap.get(cv2.CAP_PROP_FRAME_WIDTH)
h = cap.get(cv2.CAP_PROP_FRAME_HEIGHT)
fps = cap.get(cv2.CAP_PROP_FPS)
fmt = cap.get(cv2.CAP_PROP_FOURCC)
print(f"Camera opened: {int(w)}x{int(h)} @ {int(fps)}fps, fourcc={int(fmt):08x}")

t0 = time.time()
frames = 0
while frames < 30:
    ok, frame = cap.read()
    if not ok:
        print(f"Frame {frames}: read failed")
        continue
    frames += 1
    if frames == 1:
        print(f"First frame: {frame.shape}, dtype={frame.dtype}")

elapsed = time.time() - t0
print(f"Captured {frames} frames in {elapsed:.2f}s ({frames/elapsed:.1f} fps)")
print("OK")
cap.release()
