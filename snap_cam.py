#!/usr/bin/env python3
"""Save one JPEG from current camera for diagnosis."""
import sys
import cv2
from line_detector import LineDetector, apply_camera_tuning

out = sys.argv[1] if len(sys.argv) > 1 else "/tmp/cam_test.jpg"
ld = LineDetector()
apply_camera_tuning(ld.device)
if not ld.open():
    print("FAIL open")
    sys.exit(1)
st = ld.get_line_state()
frame = ld.get_last_frame()
if frame is None:
    print("FAIL no frame")
    sys.exit(1)
print(f"device=/dev/video{ld.device} valid={st['valid']} mean={frame.mean():.1f}")
cv2.imwrite(out, frame)
print(f"saved {out}")
ld.release()
