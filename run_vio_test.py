"""Quick VIO test: camera-only visual odometry.
Point camera at floor, move it around, watch trajectory.
Press Ctrl+C to stop.
"""

import cv2
import numpy as np
import time
import config

# Camera
cap = cv2.VideoCapture(f"/dev/video{config.CAMERA_DEVICE}", cv2.CAP_V4L2)
cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
cap.set(cv2.CAP_PROP_FRAME_WIDTH, config.CAMERA_WIDTH)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, config.CAMERA_HEIGHT)
cap.set(cv2.CAP_PROP_FPS, config.CAMERA_FPS)

# Camera intrinsics (default, calibrate later)
fx = 400.0; fy = 400.0
cx = 320.0; cy = 240.0
K = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]], dtype=np.float32)

MIN_FEATURES = 150
MIN_PARALLAX = 3   # pixels, minimum motion to accept

prev_gray = None
prev_pts = None
prev_descs = None
R_total = np.eye(3, dtype=np.float64)
t_total = np.zeros((3, 1), dtype=np.float64)
trajectory = []
frame_id = 0
keyframe_pending = False
prev_kf_id = 0
keyframe_count = 0

print("VIO Test — move camera slowly over textured floor")
print("%8s %8s %8s %10s %10s %10s" % ("fps", "features", "kf", "x(cm)", "y(cm)", "z(cm)"))

t0 = time.time()
fc = 0

while True:
    ret, frame = cap.read()
    if not ret:
        continue
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    fc += 1
    frame_id += 1

    motion = False
    R_inc, t_inc = None, None

    if prev_gray is not None and prev_pts is not None and len(prev_pts) >= 8:
        # KLT tracking
        curr_pts, status, _ = cv2.calcOpticalFlowPyrLK(
            prev_gray, gray, prev_pts, None,
            winSize=(21, 21), maxLevel=3,
            criteria=(cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_COUNT, 30, 0.01))

        if curr_pts is not None:
            status = status.ravel()
            good_curr = curr_pts[status == 1].reshape(-1, 2).astype(np.float64)
            good_prev = prev_pts[status == 1].reshape(-1, 2).astype(np.float64)

            if len(good_curr) >= 8:
                # Check parallax
                diff = good_curr - good_prev
                parallax = np.mean(np.sqrt(diff[:, 0]**2 + diff[:, 1]**2))

                if parallax > MIN_PARALLAX:
                    E, mask = cv2.findEssentialMat(
                        good_prev, good_curr, K,
                        cv2.RANSAC, 0.999, 1.0)
                    if E is not None and E.shape[0] >= 3:
                        _, R_inc, t_inc, mask_pose = cv2.recoverPose(E, good_prev, good_curr, K)
                        if R_inc is not None:
                            t_total = t_total + R_total.dot(t_inc)
                            R_total = R_inc.dot(R_total)
                            motion = True
                            keyframe_count += 1

            # Keep only successfully tracked points for next frame
            prev_pts = curr_pts[status == 1].reshape(-1, 1, 2).astype(np.float32)

    # Re-detect features when low
    if prev_pts is None or len(prev_pts) < MIN_FEATURES:
        corners = cv2.goodFeaturesToTrack(gray, MIN_FEATURES, 0.01, 15)
        if corners is not None:
            prev_pts = corners
        print("  re-detected features")

    prev_gray = gray.copy()

    if motion:
        trajectory.append((t_total[0, 0], t_total[1, 0], t_total[2, 0]))

    # Log
    if fc >= 30:
        dt = time.time() - t0
        fps_val = fc / dt
        pts = len(prev_pts) if prev_pts is not None else 0
        scale = 100  # arbitrary scale for display
        print("%8.0f %8d %8d %+10.1f %+10.1f %+10.1f" % (
            fps_val, pts, keyframe_count,
            t_total[0, 0] * scale,
            t_total[1, 0] * scale,
            t_total[2, 0] * scale))
        fc = 0
        t0 = time.time()

cap.release()
