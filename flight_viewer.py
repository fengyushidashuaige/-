#!/usr/bin/env python3
"""Flight viewer: low-latency MJPEG video plus lightweight line status."""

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
VIDEO_FPS = 60
DETECT_FPS = 12
PORT = 8080
CAMERA = f"/dev/video{config.CAMERA_DEVICE}"
BOUNDARY = b"--frame\r\n"

latest_frame = None
video_fps = 0.0
line_state = {
    "valid": False,
    "held": False,
    "offset_px": 0,
    "offset_cm": 0.0,
    "angle_deg": 0.0,
    "fps": 0.0,
    "timestamp": 0.0,
}
frame_lock = threading.Lock()
state_lock = threading.Lock()
last_valid_line = None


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


def detect_line_from_frame(frame):
    now = time.time()
    result = {
        "valid": False,
        "held": False,
        "offset_px": 0,
        "offset_cm": 0.0,
        "angle_deg": 0.0,
        "line_width_px": 0,
        "timestamp": now,
    }

    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    lower = np.array([config.BLUE_H_LO, config.BLUE_S_LO, config.BLUE_V_LO], dtype=np.uint8)
    upper = np.array([config.BLUE_H_HI, config.BLUE_S_HI, config.BLUE_V_HI], dtype=np.uint8)
    mask = cv2.inRange(hsv, lower, upper)
    kernel = np.ones((3, 3), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=2)
    mask = cv2.dilate(mask, None, iterations=1)

    roi_top = int(HEIGHT * (1 - config.ROI_BOTTOM_RATIO))
    roi_mask = mask[roi_top:, :]
    contours, _ = cv2.findContours(roi_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    valid = [c for c in contours if cv2.contourArea(c) >= config.MIN_CONTOUR_AREA]
    if not valid:
        return result

    best = max(valid, key=cv2.contourArea)
    bx, by, bw, bh = cv2.boundingRect(best)
    seg_h = max(bh // 8, 1)
    x_coords, y_coords = [], []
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
        angle_deg = float(np.degrees(np.arctan(coeffs[0])))
        bottom_x = int(round(x_coords[-1]))
    else:
        moments = cv2.moments(best)
        if moments["m00"] == 0:
            return result
        bottom_x = int(round(moments["m10"] / moments["m00"]))
        rect = cv2.minAreaRect(best)
        rw, rh = rect[1]
        angle = rect[2]
        angle_deg = 90 + angle if rw > rh else -angle

    if angle_deg > 90:
        angle_deg -= 180
    elif angle_deg < -90:
        angle_deg += 180

    offset_px = int(bottom_x - (WIDTH // 2))
    offset_cm = offset_px / config.PIXELS_PER_CM if config.PIXELS_PER_CM > 0 else 0.0
    result.update({
        "valid": True,
        "held": False,
        "offset_px": offset_px,
        "offset_cm": float(offset_cm),
        "angle_deg": float(angle_deg),
        "line_width_px": int(np.sqrt(cv2.contourArea(best))),
        "timestamp": now,
    })
    return result


def ffmpeg_worker():
    global latest_frame, video_fps

    while True:
        cmd = [
            "ffmpeg",
            "-hide_banner",
            "-loglevel", "error",
            "-f", "v4l2",
            "-input_format", "mjpeg",
            "-video_size", f"{WIDTH}x{HEIGHT}",
            "-framerate", str(VIDEO_FPS),
            "-i", CAMERA,
            "-c", "copy",
            "-f", "mjpeg",
            "pipe:1",
        ]
        proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
        buf = b""
        count = 0
        t0 = time.time()
        try:
            while True:
                chunk = proc.stdout.read(16384)
                if not chunk:
                    break
                buf += chunk
                while True:
                    start = buf.find(b"\xff\xd8")
                    end = buf.find(b"\xff\xd9", start + 2)
                    if start < 0 or end < 0:
                        if len(buf) > 2_000_000:
                            buf = buf[-1024:]
                        break
                    jpg = buf[start:end + 2]
                    buf = buf[end + 2:]
                    count += 1
                    now = time.time()
                    if now - t0 >= 1.0:
                        video_fps = count / (now - t0)
                        count = 0
                        t0 = now
                    with frame_lock:
                        latest_frame = jpg
        finally:
            try:
                proc.kill()
                proc.wait(timeout=1)
            except Exception:
                pass
        time.sleep(0.3)


def detector_worker():
    global line_state, last_valid_line

    interval = 1.0 / DETECT_FPS
    count = 0
    fps_value = 0.0
    fps_t0 = time.time()
    while True:
        t0 = time.time()
        with frame_lock:
            jpg = latest_frame

        if jpg is None:
            time.sleep(0.02)
            continue

        frame = cv2.imdecode(np.frombuffer(jpg, dtype=np.uint8), cv2.IMREAD_COLOR)
        if frame is None:
            time.sleep(0.02)
            continue

        state = detect_line_from_frame(frame)
        now = time.time()
        count += 1
        if now - fps_t0 >= 1.0:
            fps_value = count / (now - fps_t0)
            count = 0
            fps_t0 = now

        if state["valid"]:
            last_valid_line = dict(state)
        elif last_valid_line is not None and now - last_valid_line["timestamp"] <= config.LINE_HOLD_SEC:
            state = dict(last_valid_line)
            state["timestamp"] = now
            state["held"] = True

        state["fps"] = fps_value
        with state_lock:
            line_state = state
        elapsed = time.time() - t0
        if elapsed < interval:
            time.sleep(interval - elapsed)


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
<title>Flight Viewer</title>
<style>
body{margin:0;background:#111;color:#eee;font-family:monospace;overflow:hidden}
img{width:100vw;height:100vh;object-fit:contain}
#hud{position:fixed;left:10px;top:10px;background:rgba(0,0,0,.62);padding:8px 12px;border-radius:6px;font-size:18px;line-height:1.35}
.ok{color:#00ff99}.hold{color:#ffd24d}.bad{color:#ff5555}
</style></head><body>
<img src="/stream">
<div id="hud">loading...</div>
<script>
async function tick(){
  try{
    const s=await (await fetch('/state?ts='+Date.now(), {cache:'no-store'})).json();
    const cls=s.valid?(s.held?'hold':'ok'):'bad';
    const text=s.valid?(s.held?'BLUE HOLD':'BLUE OK'):'NO BLUE';
    document.getElementById('hud').innerHTML =
      `<span class="${cls}">${text}</span><br>`+
      `off=${Number(s.offset_cm||0).toFixed(1)}cm ang=${Number(s.angle_deg||0).toFixed(1)}deg<br>`+
      `det=${Number(s.det_fps||0).toFixed(0)}fps video=${Number(s.video_fps||0).toFixed(0)}fps`;
  }catch(e){document.getElementById('hud').textContent='state error';}
}
setInterval(tick, 150); tick();
</script></body></html>"""
            )
            return

        if self.path.startswith("/state"):
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Cache-Control", "no-cache")
            self.end_headers()
            with state_lock:
                payload = dict(line_state)
            payload["det_fps"] = payload.pop("fps", 0.0)
            payload["video_fps"] = video_fps
            self.wfile.write(json.dumps(payload).encode())
            return

        if self.path != "/stream":
            self.send_error(404)
            return

        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-cache")
        self.end_headers()
        while True:
            with frame_lock:
                frame = latest_frame
            if frame is None:
                time.sleep(0.01)
                continue
            try:
                self.wfile.write(BOUNDARY)
                self.wfile.write(b"Content-Type: image/jpeg\r\n")
                self.wfile.write(f"Content-Length: {len(frame)}\r\n\r\n".encode())
                self.wfile.write(frame)
                self.wfile.write(b"\r\n")
                time.sleep(1.0 / VIDEO_FPS)
            except (BrokenPipeError, ConnectionResetError):
                break

    def log_message(self, fmt, *args):
        return


def main():
    apply_camera_tuning()
    threading.Thread(target=ffmpeg_worker, daemon=True).start()
    threading.Thread(target=detector_worker, daemon=True).start()
    print(f"Flight viewer: http://0.0.0.0:{PORT}/ using {CAMERA}", flush=True)
    ThreadingHTTPServer(("0.0.0.0", PORT), Handler).serve_forever()


if __name__ == "__main__":
    main()
