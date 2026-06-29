#!/usr/bin/env python3
"""Standalone aluminium gutter detection test.

Run on RK3588:
  python3 test_gutter_detect.py --frames 120 --save /tmp/gutter_overlay.jpg

It prints center offset/angle/confidence and optionally saves an annotated frame.
"""

import argparse
import sys
import time

import cv2

import config
from gutter_detector import GutterDetector


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--device", type=int, default=None, help="Camera device number, e.g. 0 for /dev/video0")
    parser.add_argument("--width", type=int, default=config.CAMERA_WIDTH)
    parser.add_argument("--height", type=int, default=config.CAMERA_HEIGHT)
    parser.add_argument("--fps", type=int, default=config.CAMERA_FPS)
    parser.add_argument("--frames", type=int, default=180, help="Number of frames to process before exit; 0 = forever")
    parser.add_argument("--save", type=str, default="/tmp/gutter_overlay.jpg", help="Save annotated frame path")
    parser.add_argument("--raw", type=str, default="/tmp/gutter_raw.jpg", help="Save raw frame path")
    args = parser.parse_args()

    gd = GutterDetector(device=args.device, width=args.width, height=args.height, fps=args.fps)
    if not gd.open():
        print("Failed to open camera. Check /dev/video* and CAMERA_DEVICE.")
        sys.exit(1)

    print("Gutter detection running. Press Ctrl+C to stop.")
    print(f"ROI rows: {gd.roi_top}-{gd.roi_bottom}, image center x={gd.cx}")
    print(f"{'Frame':>6} {'Valid':>6} {'Off(px)':>8} {'Off(cm)':>8} {'Angle':>8} {'Width':>7} {'Conf':>6} {'FPS':>6}")
    print("-" * 72)

    best = None
    frame_idx = 0
    try:
        while args.frames == 0 or frame_idx < args.frames:
            frame_idx += 1
            state = gd.get_gutter_state()
            if state["valid"] and (best is None or state["confidence"] > best["confidence"]):
                best = dict(state)
                if args.save:
                    overlay = gd.get_last_overlay()
                    if overlay is not None:
                        cv2.imwrite(args.save, overlay)
                if args.raw:
                    raw = gd.get_last_frame()
                    if raw is not None:
                        cv2.imwrite(args.raw, raw)

            print(
                f"{frame_idx:>6} "
                f"{'YES' if state['valid'] else 'NO':>6} "
                f"{state['offset_px']:>8} "
                f"{state['offset_cm']:>+8.1f} "
                f"{state['angle_deg']:>+8.1f} "
                f"{state['gutter_width_px']:>7} "
                f"{state['confidence']:>6.2f} "
                f"{gd.get_fps():>6.1f}",
                end="\r",
                flush=True,
            )
            time.sleep(0.001)
    except KeyboardInterrupt:
        pass
    finally:
        print()
        if best is not None:
            print(
                "Best detection: "
                f"offset={best['offset_px']}px ({best['offset_cm']:+.1f}cm), "
                f"angle={best['angle_deg']:+.1f}deg, "
                f"width={best['gutter_width_px']}px, conf={best['confidence']:.2f}"
            )
            if args.save:
                print(f"Saved annotated image: {args.save}")
            if args.raw:
                print(f"Saved raw image: {args.raw}")
        else:
            raw = gd.get_last_frame()
            overlay = gd.get_last_overlay()
            if raw is not None and args.raw:
                cv2.imwrite(args.raw, raw)
                print(f"No valid gutter found. Saved raw image: {args.raw}")
            if overlay is not None and args.save:
                cv2.imwrite(args.save, overlay)
                print(f"No valid gutter found. Saved debug overlay: {args.save}")
        gd.release()


if __name__ == "__main__":
    main()
