#!/usr/bin/env python3
"""Realtime blue tape detection viewer with overlay."""

import json
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer
from socketserver import ThreadingMixIn

import cv2
import numpy as np

import config


WIDTH = config.CAMERA_WIDTH
HEIGHT = config.CAMERA_HEIGHT
FPS = 24
STREAM_WIDTH = 480
STREAM_HEIGHT = 360
PORT = 8080
CAMERA = f"/dev/video{config.CAMERA_DEVICE}"
CX = WIDTH // 2
ROI_TOP = int(HEIGHT * (1 - config.ROI_BOTTOM_RATIO))
BOUNDARY = b"--frame\r\n"

latest_jpg = None
state = {"valid": False, "held": False, "offset_px": 0, "offset_cm": 0.0, "angle_deg": 0.0, "fps": 0.0}
last_valid_state = None
smooth_bbox = None
smooth_bottom_x = None
smooth_offset_cm = 0.0
smooth_angle_deg = 0.0
smooth_ready = False
lock = threading.Lock()


def smooth_detection(det):
    global smooth_bbox, smooth_bottom_x, smooth_offset_cm, smooth_angle_deg, smooth_ready
    alpha = getattr(config, "LINE_SMOOTH_ALPHA", 0.38)
    x, y, w, h = det["bbox"]
    if not smooth_ready:
        smooth_bbox = (float(x), float(y), float(w), float(h))
        smooth_bottom_x = float(det["bottom_x"])
        smooth_offset_cm = det["offset_cm"]
        smooth_angle_deg = det["angle_deg"]
        smooth_ready = True
    else:
        ox, oy, ow, oh = smooth_bbox
        smooth_bbox = (
            alpha * x + (1 - alpha) * ox,
            alpha * y + (1 - alpha) * oy,
            alpha * w + (1 - alpha) * ow,
            alpha * h + (1 - alpha) * oh,
        )
        smooth_bottom_x = alpha * det["bottom_x"] + (1 - alpha) * smooth_bottom_x
        smooth_offset_cm = alpha * det["offset_cm"] + (1 - alpha) * smooth_offset_cm
        smooth_angle_deg = alpha * det["angle_deg"] + (1 - alpha) * smooth_angle_deg
    return {
        "bbox": tuple(int(round(v)) for v in smooth_bbox),
        "bottom_x": int(round(smooth_bottom_x)),
        "offset_cm": smooth_offset_cm,
        "angle_deg": smooth_angle_deg,
        "area": det["area"],
    }


def draw_overlay_box(overlay, det):
    x, y, w, h = det["bbox"]
    cv2.rectangle(overlay, (x, y), (x + w, y + h), (0, 255, 255), 2)
    cv2.line(overlay, (det["bottom_x"], ROI_TOP), (det["bottom_x"], HEIGHT - 1), (0, 0, 255), 2)


def detect_blue(frame):
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    lower = np.array([config.BLUE_H_LO, config.BLUE_S_LO, config.BLUE_V_LO], dtype=np.uint8)
    upper = np.array([config.BLUE_H_HI, config.BLUE_S_HI, config.BLUE_V_HI], dtype=np.uint8)
    mask = cv2.inRange(hsv, lower, upper)
    kernel = np.ones((3, 3), dtype=np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=2)
    mask = cv2.dilate(mask, None, iterations=1)
    roi_mask = mask[ROI_TOP:, :]

    contours, _ = cv2.findContours(roi_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    valid = [c for c in contours if cv2.contourArea(c) >= config.MIN_CONTOUR_AREA]
    if not valid:
        return mask, None

    best = max(valid, key=cv2.contourArea)
    area = cv2.contourArea(best)

    x_coords = []
    y_coords = []
    bx, by, bw, bh = cv2.boundingRect(best)
    seg_h = max(bh // 8, 1)
    for s in range(8):
        y0 = by + s * seg_h
        y1 = min(by + bh, y0 + seg_h)
        seg = roi_mask[y0:y1, bx:bx + bw]
        if seg.size == 0:
            continue
        col_sums = seg.sum(axis=0)
        total = col_sums.sum()
        if total == 0:
            continue
        cols = np.arange(col_sums.shape[0])
        x_coords.append(float(np.average(cols, weights=col_sums) + bx))
        y_coords.append(float((y0 + y1) / 2.0))

    if len(x_coords) >= 3:
        coeffs = np.polyfit(y_coords, x_coords, 1)
        slope = coeffs[0]
        angle_deg = float(np.degrees(np.arctan(slope)))
        bottom_x = int(round(x_coords[-1]))
    else:
        moments = cv2.moments(best)
        if moments["m00"] == 0:
            return mask, None
        bottom_x = int(round(moments["m10"] / moments["m00"]))
        rect = cv2.minAreaRect(best)
        rw, rh = rect[1]
        angle = rect[2]
        angle_deg = 90 + angle if rw > rh else -angle

    if angle_deg > 90:
        angle_deg -= 180
    elif angle_deg < -90:
        angle_deg += 180

    offset_px = int(bottom_x - CX)
    offset_cm = offset_px / config.PIXELS_PER_CM if config.PIXELS_PER_CM > 0 else 0.0
    return mask, {
        "contour": best,
        "bbox": (bx, by + ROI_TOP, bw, bh),
        "bottom_x": bottom_x,
        "offset_px": offset_px,
        "offset_cm": float(offset_cm),
        "angle_deg": float(angle_deg),
        "area": float(area),
    }


def apply_camera_tuning():
    subprocess.run(
        [
            "v4l2-ctl", "-d", CAMERA,
            "-c", "exposure_auto=1",
            "-c", "exposure_absolute=260",
            "-c", "brightness=18",
            "-c", "gain=145",
            "-c", "backlight_compensation=105",
            "-c", "focus_auto=0",
            "-c", "focus_absolute=350",
        ],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )


def capture_worker():
    global latest_jpg, state, last_valid_state

    apply_camera_tuning()
    cap = cv2.VideoCapture(CAMERA, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)
    cap.set(cv2.CAP_PROP_FPS, FPS)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    if not cap.isOpened():
        print(f"Failed to open {CAMERA}", flush=True)
        return

    count = 0
    fps_value = 0.0
    t0 = time.time()
    while True:
        ok, frame = cap.read()
        if not ok:
            time.sleep(0.02)
            continue

        count += 1
        now = time.time()
        if now - t0 >= 1.0:
            fps_value = count / (now - t0)
            count = 0
            t0 = now

        mask, det = detect_blue(frame)
        overlay = frame.copy()
        cv2.rectangle(overlay, (0, ROI_TOP), (WIDTH - 1, HEIGHT - 1), (60, 60, 60), 1)
        cv2.line(overlay, (CX, ROI_TOP), (CX, HEIGHT - 1), (0, 255, 0), 1)

        cur_state = {
            "valid": False,
            "held": False,
            "offset_px": 0,
            "offset_cm": 0.0,
            "angle_deg": 0.0,
            "fps": fps_value,
            "timestamp": now,
        }
        if det is not None:
            sdet = smooth_detection(det)
            draw_overlay_box(overlay, sdet)
            cur_state.update({
                "valid": True,
                "held": False,
                "offset_px": int(round(sdet["offset_cm"] * config.PIXELS_PER_CM)),
                "offset_cm": sdet["offset_cm"],
                "angle_deg": sdet["angle_deg"],
                "area": sdet["area"],
            })
            last_valid_state = dict(cur_state)
            last_valid_state["bbox"] = sdet["bbox"]
            last_valid_state["bottom_x"] = sdet["bottom_x"]
        elif last_valid_state is not None and now - last_valid_state["timestamp"] <= config.LINE_HOLD_SEC:
            cur_state.update({
                "valid": True,
                "held": True,
                "offset_px": last_valid_state["offset_px"],
                "offset_cm": last_valid_state["offset_cm"],
                "angle_deg": last_valid_state["angle_deg"],
                "area": last_valid_state.get("area", 0.0),
            })
            if "bbox" in last_valid_state:
                draw_overlay_box(overlay, last_valid_state)

        status = "BLUE HOLD" if cur_state["held"] else ("BLUE OK" if cur_state["valid"] else "NO BLUE")
        color = (0, 200, 255) if cur_state["held"] else ((0, 255, 255) if cur_state["valid"] else (0, 0, 255))
        cv2.putText(
            overlay,
            f"{status} off={cur_state['offset_cm']:+.1f}cm ang={cur_state['angle_deg']:+.1f} fps={fps_value:.0f}",
            (10, 26),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.65,
            color,
            2,
        )

        mask_small = cv2.resize(mask, (160, 120))
        mask_bgr = cv2.cvtColor(mask_small, cv2.COLOR_GRAY2BGR)
        overlay[HEIGHT - 120:HEIGHT, WIDTH - 160:WIDTH] = mask_bgr
        cv2.rectangle(overlay, (WIDTH - 160, HEIGHT - 120), (WIDTH - 1, HEIGHT - 1), (255, 255, 255), 1)

        stream_frame = cv2.resize(overlay, (STREAM_WIDTH, STREAM_HEIGHT))
        ok, jpg = cv2.imencode(".jpg", stream_frame, [cv2.IMWRITE_JPEG_QUALITY, 50])
        if ok:
            with lock:
                latest_jpg = jpg.tobytes()
                state = cur_state


class ThreadingHTTPServer(ThreadingMixIn, HTTPServer):
    daemon_threads = True


class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path in ("/", "/index.html"):
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.end_headers()
            self.wfile.write(
                b"""<!doctype html><html><head><meta charset="utf-8">
<title>Blue Line Viewer Low Delay</title>
<style>body{margin:0;background:#111;color:#eee;font-family:monospace;text-align:center}
img{max-width:100vw;max-height:92vh}</style></head>
<body><h3>Blue Line Viewer - low delay 480x360</h3><img src="/stream"></body></html>"""
            )
            return

        if self.path == "/state":
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.end_headers()
            with lock:
                payload = dict(state)
            self.wfile.write(json.dumps(payload).encode())
            return

        if self.path != "/stream":
            self.send_error(404)
            return

        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-cache")
        self.send_header("Pragma", "no-cache")
        self.end_headers()
        while True:
            with lock:
                frame = latest_jpg
            if frame is None:
                time.sleep(0.03)
                continue
            try:
                self.wfile.write(BOUNDARY)
                self.wfile.write(b"Content-Type: image/jpeg\r\n")
                self.wfile.write(f"Content-Length: {len(frame)}\r\n\r\n".encode())
                self.wfile.write(frame)
                self.wfile.write(b"\r\n")
                time.sleep(1.0 / FPS)
            except (BrokenPipeError, ConnectionResetError):
                break

    def log_message(self, fmt, *args):
        return


def main():
    threading.Thread(target=capture_worker, daemon=True).start()
    print(f"Blue line viewer: http://0.0.0.0:{PORT}/ using {CAMERA}", flush=True)
    ThreadingHTTPServer(("0.0.0.0", PORT), Handler).serve_forever()


if __name__ == "__main__":
    main()
