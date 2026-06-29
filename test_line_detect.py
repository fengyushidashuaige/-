# Standalone line detection test — no MAVLink or TOF needed
# Shows camera feed with detected line overlay for calibration
# Run on RK3588: python3 test_line_detect.py [--device 23]

import argparse
import cv2
import numpy as np
import time
import sys
sys.path.insert(0, '/home')
import config
from line_detector import LineDetector


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--device", type=int, default=config.CAMERA_DEVICE)
    parser.add_argument("--width", type=int, default=config.CAMERA_WIDTH)
    parser.add_argument("--height", type=int, default=config.CAMERA_HEIGHT)
    parser.add_argument("--save", type=str, default=None, help="Save test image to file")
    args = parser.parse_args()

    ld = LineDetector(device=args.device, width=args.width, height=args.height)
    if not ld.open():
        print("Failed to open camera. Check device number.")
        sys.exit(1)

    roi_top = int(args.height * (1 - config.ROI_BOTTOM_RATIO))

    print("Line detection test running. Press Ctrl+C to stop.")
    print(f"ROI: rows {roi_top}-{args.height}, center x={args.width // 2}")
    print(f"{'Offset(px)':>10} {'Offset(cm)':>10} {'Angle':>8} {'Valid':>6} {'FPS':>6}")
    print("-" * 56)

    saved = False
    try:
        while True:
            state = ld.get_line_state()
            print(
                f"{state['offset_px']:>10} "
                f"{state['offset_cm']:>+10.1f} "
                f"{state['angle_deg']:>+8.1f} "
                f"{'YES' if state['valid'] else '  NO':>6} "
                f"{ld.get_fps():>6.0f}",
                end="\r"
            )

            if args.save and state['valid'] and not saved:
                # Grab a raw frame for saving
                cap = ld.cap
                cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                ret, frame = cap.read()
                if ret:
                    roi = frame[roi_top:, :]
                    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
                    lower = np.array([config.BLUE_H_LO, config.BLUE_S_LO, config.BLUE_V_LO])
                    upper = np.array([config.BLUE_H_HI, config.BLUE_S_HI, config.BLUE_V_HI])
                    mask = cv2.inRange(hsv, lower, upper)
                    mask = cv2.dilate(mask, None, iterations=1)
                    # Draw overlay
                    h, w = roi.shape[:2]
                    overlay = roi.copy()
                    if state['offset_px'] != 0:
                        cx = state['offset_px'] + args.width // 2
                        cv2.line(overlay, (w // 2, 0), (w // 2, h), (0, 255, 0), 1)
                        cv2.line(overlay, (cx, 0), (cx, h), (0, 0, 255), 2)
                    combo = np.hstack([cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR), overlay])
                    cv2.putText(combo, f"Offset: {state['offset_cm']:+.1f}cm", (10, 30),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
                    cv2.imwrite(args.save, combo)
                    print(f"\nSaved test image to {args.save}")
                    saved = True

    except KeyboardInterrupt:
        pass
    finally:
        ld.release()
        print("\nDone.")


if __name__ == "__main__":
    main()
