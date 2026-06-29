"""HTTP MJPEG preview for flight_controller (low-latency, own encode thread)."""
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer
from socketserver import ThreadingMixIn

import cv2

import config

PORT = 8080
BOUNDARY = b"--frame\r\n"
WIDTH = config.CAMERA_WIDTH
HEIGHT = config.CAMERA_HEIGHT
CX = WIDTH // 2
ROI_TOP = int(HEIGHT * (1 - config.ROI_BOTTOM_RATIO))
STREAM_W = getattr(config, "PREVIEW_WIDTH", 480)
STREAM_H = getattr(config, "PREVIEW_HEIGHT", 360)
JPEG_Q = getattr(config, "PREVIEW_JPEG_QUALITY", 48)
ENCODE_FPS = getattr(config, "PREVIEW_FPS", 24)


class FlightPreview:
    def __init__(self):
        self._state_lock = threading.Lock()
        self._jpg_lock = threading.Lock()
        self._jpg = None
        self._jpg_seq = 0
        self._line_detector = None
        self._running = False
        self.state = {
            "valid": False,
            "offset_cm": 0.0,
            "angle_deg": 0.0,
            "vx": 0.0,
            "vy": 0.0,
            "yaw": 0.0,
            "mode": "",
            "armed": False,
            "status": "starting",
            "line_status": "NO BLUE",
            "fps": 0.0,
            "preview_fps": 0.0,
            "alt_m": 0.0,
            "wall_cm": -1,
        }
        self._server = None

    def update(self, **kwargs):
        with self._state_lock:
            self.state.update(kwargs)

    def _encode_frame(self, line_detector):
        frame = line_detector.get_last_frame()
        if frame is None:
            return
        mask = line_detector.get_last_mask()
        with self._state_lock:
            st = dict(self.state)

        overlay = frame.copy()
        cv2.rectangle(overlay, (0, ROI_TOP), (WIDTH - 1, HEIGHT - 1), (60, 60, 60), 1)
        cv2.line(overlay, (CX, ROI_TOP), (CX, HEIGHT - 1), (0, 255, 0), 1)

        det = line_detector.get_last_detection()
        if det:
            x, y, w, h = det["bbox"]
            cv2.rectangle(overlay, (x, y), (x + w, y + h), (0, 255, 255), 2)
            cv2.line(overlay, (det["bottom_x"], ROI_TOP), (det["bottom_x"], HEIGHT - 1), (0, 0, 255), 2)

        line_status = st.get("line_status", "NO BLUE")
        cv2.putText(
            overlay,
            f"{line_status} off={st.get('offset_cm', 0):+.1f}cm ang={st.get('angle_deg', 0):+.1f}",
            (10, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.65,
            (0, 255, 255) if st.get("valid") else (0, 0, 255), 2,
        )
        wall = st.get("wall_cm", -1)
        wall_txt = f"wall={wall}cm" if wall and wall > 0 else "wall=--"
        cv2.putText(
            overlay,
            f"vx={st.get('vx', 0):+.2f} vy={st.get('vy', 0):+.2f} yaw={st.get('yaw', 0):+.3f} {wall_txt}",
            (10, 52), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (0, 220, 255), 1,
        )
        cv2.putText(
            overlay,
            f"[{st.get('status', '')}] mode={st.get('mode', '')} armed={st.get('armed')}",
            (10, 74), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (180, 255, 180), 1,
        )

        small = cv2.resize(overlay, (STREAM_W, STREAM_H))
        ok, jpg = cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, JPEG_Q])
        if ok:
            with self._jpg_lock:
                self._jpg = jpg.tobytes()
                self._jpg_seq += 1

    def _encoder_loop(self):
        interval = 1.0 / max(ENCODE_FPS, 1)
        enc_n, enc_t = 0, time.time()
        while self._running:
            t0 = time.time()
            if self._line_detector is not None:
                self._encode_frame(self._line_detector)
            enc_n += 1
            now = time.time()
            if now - enc_t >= 1.0:
                with self._state_lock:
                    self.state["preview_fps"] = enc_n / (now - enc_t)
                enc_n, enc_t = 0, now
            elapsed = time.time() - t0
            if elapsed < interval:
                time.sleep(interval - elapsed)

    def start(self, line_detector):
        self._line_detector = line_detector
        self._running = True
        threading.Thread(target=self._encoder_loop, daemon=True).start()

        preview = self
        state_lock = self._state_lock
        jpg_lock = self._jpg_lock

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):
                if self.path in ("/", "/index.html"):
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html; charset=utf-8")
                    self.end_headers()
                    self.wfile.write(
                        b"""<!doctype html><html><head><meta charset="utf-8">
<title>Flight</title>
<style>body{margin:0;background:#111;color:#eee;font-family:sans-serif;text-align:center}
#h{font-size:15px;padding:8px;line-height:1.5}img{max-width:100vw;max-height:78vh}</style></head>
<body><div id="h">loading...</div><img src="/stream">
<script>setInterval(()=>fetch('/state').then(r=>r.json()).then(j=>{
document.getElementById('h').innerHTML=
'<b>'+(j.line_status||'')+'</b> off='+j.offset_cm?.toFixed(1)+'cm ang='+j.angle_deg?.toFixed(1)+'deg<br>'+
'vx='+j.vx?.toFixed(2)+' vy='+j.vy?.toFixed(2)+' yaw='+j.yaw?.toFixed(3)+
' wall='+(j.wall_cm>0?j.wall_cm:'--')+'cm pv='+j.preview_fps?.toFixed(0)+'fps ['+j.status+']';}),300);</script></body></html>"""
                    )
                    return
                if self.path == "/state":
                    self.send_response(200)
                    self.send_header("Content-Type", "application/json")
                    self.end_headers()
                    with state_lock:
                        self.wfile.write(json.dumps(preview.state).encode())
                    return
                if self.path != "/stream":
                    self.send_error(404)
                    return
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-cache, no-store, must-revalidate")
                self.end_headers()
                last_seq = -1
                while True:
                    with jpg_lock:
                        frame = preview._jpg
                        seq = preview._jpg_seq
                    if frame is None or seq == last_seq:
                        time.sleep(0.01)
                        continue
                    last_seq = seq
                    try:
                        self.wfile.write(BOUNDARY)
                        self.wfile.write(b"Content-Type: image/jpeg\r\n")
                        self.wfile.write(f"Content-Length: {len(frame)}\r\n\r\n".encode())
                        self.wfile.write(frame)
                        self.wfile.write(b"\r\n")
                    except (BrokenPipeError, ConnectionResetError):
                        break

            def log_message(self, fmt, *args):
                return

        class Server(ThreadingMixIn, HTTPServer):
            daemon_threads = True

        self._server = Server(("0.0.0.0", PORT), Handler)
        threading.Thread(target=self._server.serve_forever, daemon=True).start()
        print(f"[CTRL] Preview: http://0.0.0.0:{PORT}/ (encode {ENCODE_FPS}fps)", flush=True)

    def stop(self):
        self._running = False
