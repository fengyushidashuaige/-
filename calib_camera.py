#!/usr/bin/env python3
"""Camera calibration — auto-capture when checkerboard detected at new angles.
Print a checkerboard (8x6 inner corners, 25mm squares).
Run on RK3588: python3 calib_camera.py
"""

import cv2
import numpy as np
import time
import config

CHESSBOARD = (7, 5)  # 8x6 squares → 7x5 inner corners
SQUARE_SIZE = 0.025   # 25mm — measure your printout!
DEVICE = f"/dev/video{config.CAMERA_DEVICE}"
WIDTH, HEIGHT = config.CAMERA_WIDTH, config.CAMERA_HEIGHT

criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
objp = np.zeros((CHESSBOARD[1] * CHESSBOARD[0], 3), np.float32)
objp[:, :2] = np.mgrid[0:CHESSBOARD[0], 0:CHESSBOARD[1]].T.reshape(-1, 2)
objp *= SQUARE_SIZE

obj_points = []
img_points = []
saved = 0
need = 18
last_capture = 0

cap = cv2.VideoCapture(DEVICE, cv2.CAP_V4L2)
cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
cap.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)
if not cap.isOpened():
    raise SystemExit(f"FAIL: cannot open {DEVICE}")

print("=" * 50)
print(f"Camera Calibration — need {need} frames")
print(f"Checkerboard: {CHESSBOARD[0]}x{CHESSBOARD[1]}, {SQUARE_SIZE*1000:.0f}mm squares")
print("Move the checkerboard to different angles/positions")
print("=" * 50)

while saved < need:
    ret, frame = cap.read()
    if not ret:
        continue

    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    found, corners = cv2.findChessboardCorners(gray, CHESSBOARD,
        cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_FAST_CHECK)

    if found and time.time() - last_capture > 1.0:
        corners2 = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
        obj_points.append(objp)
        img_points.append(corners2)
        saved += 1
        last_capture = time.time()
        print(f"\n  [{saved}/{need}] CAPTURED! Move board to new angle")

    if time.time() - last_capture < 0.3:
        print(f"\r  board found, waiting...         ", end="")
    elif found:
        print(f"\r  board DETECTED — hold still...  ", end="")
    else:
        print(f"\r  searching for board...          ", end="")

    time.sleep(0.1)

cap.release()
print(f"\nGot {saved} frames. Calibrating...\n")

ret, mtx, dist, rvecs, tvecs = cv2.calibrateCamera(
    obj_points, img_points, (WIDTH, HEIGHT), None, None)

if not ret:
    print("Calibration FAILED.")
    exit(1)

# Reprojection error
mean_err = 0
for i in range(len(obj_points)):
    proj, _ = cv2.projectPoints(obj_points[i], rvecs[i], tvecs[i], mtx, dist)
    mean_err += cv2.norm(img_points[i], proj, cv2.NORM_L2) / len(proj)
mean_err /= len(obj_points)

print(f"RMS reprojection error: {mean_err:.4f} px  {'OK' if mean_err < 0.5 else 'HIGH - add more angles'}")
print(f"\ncamera_matrix:\n  fx={mtx[0,0]:.1f}  fy={mtx[1,1]:.1f}  cx={mtx[0,2]:.1f}  cy={mtx[1,2]:.1f}")
print(f"distortion: {dist.ravel()}")

# Save YAML for VINS-Fusion
with open("/home/camera.yaml", "w") as f:
    f.write("%YAML:1.0\n---\n")
    f.write(f"image_width: {WIDTH}\nimage_height: {HEIGHT}\n")
    f.write(f"camera_name: downward_cam\n")
    f.write("camera_matrix:\n   rows: 3\n   cols: 3\n")
    f.write(f"   data: [{mtx[0,0]:.6f}, 0.0, {mtx[0,2]:.6f}, 0.0, {mtx[1,1]:.6f}, {mtx[1,2]:.6f}, 0.0, 0.0, 1.0]\n")
    f.write("distortion_model: radtan\n")
    f.write("distortion_coefficients:\n   rows: 1\n   cols: 4\n")
    f.write(f"   data: [{dist[0,0]:.8f}, {dist[0,1]:.8f}, {dist[0,2]:.8f}, {dist[0,3]:.8f}]\n")

print(f"\nSaved to /home/camera.yaml")
