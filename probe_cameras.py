#!/usr/bin/env python3
"""Probe V4L2 nodes and report which one OpenCV can read."""

import glob
import os
import subprocess

import cv2


def node_name(path):
    name_path = f"/sys/class/video4linux/{os.path.basename(path)}/name"
    try:
        return open(name_path, "r", encoding="utf-8").read().strip()
    except OSError:
        return "unknown"


def main():
    nodes = [
        p for p in sorted(glob.glob("/dev/video*"))
        if os.path.basename(p).replace("video", "").isdigit()
    ]
    print("V4L2 nodes:")
    for path in nodes:
        print(f"  {path}: {node_name(path)}")
        try:
            info = subprocess.check_output(["v4l2-ctl", "-d", path, "-D"], text=True, errors="ignore")
            for line in info.splitlines()[:6]:
                print(f"    {line}")
        except Exception as exc:
            print(f"    v4l2-ctl failed: {exc}")

    print("\nOpenCV read test:")
    for path in nodes:
        cap = cv2.VideoCapture(path, cv2.CAP_V4L2)
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        cap.set(cv2.CAP_PROP_FPS, 30)
        opened = cap.isOpened()
        ret, frame = (False, None)
        if opened:
            ret, frame = cap.read()
        shape = None if frame is None else frame.shape
        print(f"  {path}: opened={opened} read={ret} shape={shape}")
        cap.release()


if __name__ == "__main__":
    main()
