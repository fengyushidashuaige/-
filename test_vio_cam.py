import cv2, numpy as np, time
import config

device = f"/dev/video{config.CAMERA_DEVICE}"
cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
cap.set(cv2.CAP_PROP_FRAME_WIDTH, config.CAMERA_WIDTH)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, config.CAMERA_HEIGHT)
cap.set(cv2.CAP_PROP_FPS, config.CAMERA_FPS)
if not cap.isOpened():
    raise SystemExit(f"FAIL: cannot open {device}")

MIN_FEATURES = 150
prev_gray = None
prev_pts = None
fc = 0
t0 = time.time()

while fc < 120:
    ret, frame = cap.read()
    if not ret:
        continue
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    fc += 1

    tracked = 0
    if prev_gray is not None and prev_pts is not None and len(prev_pts) > 0:
        curr_pts, status, _ = cv2.calcOpticalFlowPyrLK(
            prev_gray, gray, prev_pts, None,
            winSize=(21, 21), maxLevel=3)
        if curr_pts is not None:
            good = curr_pts[status.ravel() == 1]
            tracked = len(good)
            prev_pts = good.reshape(-1, 1, 2)

    if prev_pts is None or len(prev_pts) < MIN_FEATURES:
        corners = cv2.goodFeaturesToTrack(gray, MIN_FEATURES, 0.01, 15)
        if corners is not None:
            prev_pts = corners

    prev_gray = gray.copy()

    if fc % 30 == 0:
        fps_val = 30 / (time.time() - t0)
        t0 = time.time()
        pts = len(prev_pts) if prev_pts is not None else 0
        print("fps=%d features=%d tracked=%d" % (fps_val, pts, tracked))

cap.release()
print("VIO camera test done!")
