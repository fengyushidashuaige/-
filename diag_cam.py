#!/usr/bin/env python3
"""Camera diagnostic: try devices, resolutions, exposure."""
import subprocess
import cv2
import numpy as np

def snap(dev, w, h, exp=None):
    if exp is not None:
        subprocess.run(
            ["v4l2-ctl", "-d", dev, "-c", "exposure_auto=1",
             "-c", f"exposure_absolute={exp}"],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        )
    cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
    for _ in range(10):
        cap.grab()
    ok, fr = cap.read()
    aw, ah = cap.get(cv2.CAP_PROP_FRAME_WIDTH), cap.get(cv2.CAP_PROP_FRAME_HEIGHT)
    cap.release()
    if not ok or fr is None:
        return None, aw, ah
    return fr, aw, ah


print("=== formats 640x480 ===")
subprocess.run(
    ["sh", "-c", "v4l2-ctl -d /dev/video0 --list-formats-ext | grep -A2 640x480"],
)

for dev in ["/dev/video0", "/dev/video1"]:
    print(f"\n=== {dev} ===")
    for exp in [None, 5, 10, 20, 30, 50, 80, 150, 260]:
        fr, aw, ah = snap(dev, 640, 480, exp)
        label = f"exp={exp}" if exp else "default"
        if fr is None:
            print(f"  {label}: FAIL read  reported={aw}x{ah}")
        else:
            print(f"  {label}: shape={fr.shape} mean={fr.mean():.1f} min={fr.min()} max={fr.max()}")
            if fr.mean() < 250:
                cv2.imwrite(f"/tmp/diag_{dev.replace('/','_')}_{exp or 'def'}.jpg", fr)

for res in [(1280, 720), (1920, 1080), (640, 480)]:
    fr, aw, ah = snap("/dev/video0", res[0], res[1], 150)
    if fr is None:
        print(f"res {res}: FAIL reported={aw}x{ah}")
    else:
        print(f"res {res}: got {fr.shape} mean={fr.mean():.1f}")

# auto exposure
subprocess.run(
    ["v4l2-ctl", "-d", "/dev/video0", "-c", "exposure_auto=3"],
    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
)
fr, aw, ah = snap("/dev/video0", 640, 480, None)
if fr is not None:
    print(f"auto_exp: mean={fr.mean():.1f}")
    cv2.imwrite("/tmp/diag_auto.jpg", fr)
