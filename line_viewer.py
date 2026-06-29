# Blue tape line detector — HSV color masking
# Run: python3 line_viewer.py  |  View: http://<ip>:8080/

import threading, time, sys, json, cv2, numpy as np
from http.server import HTTPServer, BaseHTTPRequestHandler
from socketserver import ThreadingMixIn
from urllib.parse import urlparse
import config

W, H, PORT = config.CAMERA_WIDTH, config.CAMERA_HEIGHT, 8080
CAMERA = f"/dev/video{config.CAMERA_DEVICE}"
CX = W // 2
PIXELS_PER_CM = config.PIXELS_PER_CM
BOUNDARY = b'--boundary\r\n'

# Blue HSV range (tune if needed)
BLUE_H_LO, BLUE_H_HI = config.BLUE_H_LO, config.BLUE_H_HI
BLUE_S_LO, BLUE_S_HI = config.BLUE_S_LO, config.BLUE_S_HI
BLUE_V_LO, BLUE_V_HI = config.BLUE_V_LO, config.BLUE_V_HI
MIN_AREA = config.MIN_CONTOUR_AREA

HTML = r"""<!DOCTYPE html>
<html><head><meta charset="utf-8"><title>Blue Tape Detector</title>
<style>
body{background:#111;display:flex;flex-direction:column;align-items:center;font-family:monospace;margin:0;padding:10px}
img{width:640px;height:480px;display:block;border:1px solid #333}
#info{color:#fff;margin:8px;text-align:center;font-size:14px}
</style></head><body>
<h2>Blue Tape Detector</h2>
<img id="vid" src="/stream">
<div id="info"><span id="msg">---</span></div>
<script>
setInterval(function(){
  fetch('/state').then(r=>r.json()).then(d=>{
    var m=document.getElementById('msg');
    if(d.line_found){
      m.innerHTML='<b style=color:#0ff>BLUE</b> offset:'+d.offset_cm.toFixed(1)+
        'cm | angle:'+d.angle_deg.toFixed(1)+'deg | fps:'+d.fps;
    }else{
      m.innerHTML='<b style=color:#f00>NO BLUE</b> | fps:'+d.fps;
    }
  });
},200);
</script></body></html>"""

latest_jpg = None
lock = threading.Lock()
state = {'line_found': False, 'offset_cm': 0.0, 'angle_deg': 0.0, 'fps': 0}
frame_id = 0


def detector_worker():
    global latest_jpg, state, frame_id

    while True:
        try:
            cap = cv2.VideoCapture(CAMERA, cv2.CAP_V4L2)
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, W)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, H)
            cap.set(cv2.CAP_PROP_FPS, 60)
            if not cap.isOpened():
                time.sleep(1)
                continue

            fc, t0 = 0, time.time()
            fps_val = 0

            while True:
                ret, frame = cap.read()
                if not ret:
                    break

                frame_id += 1
                fc += 1
                now_t = time.time()
                if now_t - t0 >= 1.0:
                    fps_val = fc; fc = 0; t0 = now_t

                # --- Blue tape detection via HSV color mask ---
                hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
                lower = np.array([BLUE_H_LO, BLUE_S_LO, BLUE_V_LO])
                upper = np.array([BLUE_H_HI, BLUE_S_HI, BLUE_V_HI])
                mask = cv2.inRange(hsv, lower, upper)

                # Noise removal
                mask = cv2.erode(mask, None, iterations=1)
                mask = cv2.dilate(mask, None, iterations=2)

                contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                valid = [c for c in contours if cv2.contourArea(c) >= MIN_AREA]

                line_found = False
                offset_cm = 0.0
                angle_deg = 0.0

                if valid:
                    best = max(valid, key=cv2.contourArea)
                    x, y, bw, bh = cv2.boundingRect(best)

                    # Center position: use contour centroid
                    M = cv2.moments(best)
                    if M['m00'] > 0:
                        cx_centroid = int(M['m10'] / M['m00'])
                        cy_centroid = int(M['m01'] / M['m00'])
                    else:
                        cx_centroid = x + bw // 2
                        cy_centroid = y + bh // 2

                    offset_cm = (cx_centroid - CX) / PIXELS_PER_CM

                    # Angle: use minAreaRect for orientation
                    rect = cv2.minAreaRect(best)
                    angle = rect[2]
                    # minAreaRect angle: 0 = horizontal, -90 = vertical (approx)
                    # Convert to angle from vertical
                    if rect[1][1] > rect[1][0]:  # height > width = vertical-ish
                        angle_deg = -angle
                    else:
                        angle_deg = 90 - angle
                    # Normalize to [-45, 45]
                    if angle_deg > 45:
                        angle_deg -= 90
                    elif angle_deg < -45:
                        angle_deg += 90
                    line_found = True

                    # Draw
                    cv2.drawContours(frame, [best], -1, (255, 0, 0), 2)
                    box = cv2.boxPoints(rect)
                    box = np.intp(box)
                    cv2.drawContours(frame, [box], 0, (0, 255, 255), 2)
                    # Line from centroid to bottom of image
                    dy_bottom = H - 1 - cy_centroid
                    dx_bottom = int(np.tan(angle_deg * np.pi / 180) * dy_bottom)
                    x_bottom = cx_centroid + dx_bottom
                    cv2.line(frame, (cx_centroid, cy_centroid), (x_bottom, H - 1), (0, 255, 255), 2)
                    cv2.circle(frame, (cx_centroid, cy_centroid), 5, (0, 255, 255), -1)

                # HUD
                cv2.line(frame, (CX, 0), (CX, H), (255, 0, 0), 1)
                col = (255, 255, 0) if line_found else (0, 0, 255)
                txt = f'OFF:{offset_cm:+.1f}cm ANG:{angle_deg:.0f}deg' if line_found else 'NO BLUE'
                cv2.putText(frame, txt, (10, H - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 2)
                cv2.putText(frame, f'fps:{fps_val}', (10, 18),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.35, (200, 200, 200), 1)

                # Mask preview (bottom-right)
                tw, th = 160, 120
                prev = cv2.resize(mask, (tw, th))
                prev_c = cv2.cvtColor(prev, cv2.COLOR_GRAY2BGR)
                frame[H-th:H, W-tw:W] = prev_c
                cv2.rectangle(frame, (W-tw, H-th), (W, H), (255, 255, 255), 1)
                cv2.putText(frame, 'BLUE MASK', (W-tw+3, H-3),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.3, (255, 255, 255), 1)

                _, jpg = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 60])
                with lock:
                    latest_jpg = jpg.tobytes()
                    state = {'line_found': line_found, 'offset_cm': offset_cm,
                             'angle_deg': angle_deg, 'fps': fps_val}

            cap.release()
        except Exception as e:
            print(f'[DET] {e}', file=sys.stderr, flush=True)
        time.sleep(0.5)


class ThreadingHTTPServer(ThreadingMixIn, HTTPServer):
    daemon_threads = True


class RequestHandler(BaseHTTPRequestHandler):
    def do_GET(self):
        path = urlparse(self.path).path
        if path == '/':
            self.send_response(200)
            self.send_header('Content-Type', 'text/html; charset=utf-8')
            self.end_headers()
            self.wfile.write(HTML.encode())
        elif path == '/stream':
            self.send_response(200)
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=--boundary')
            self.send_header('Cache-Control', 'no-cache')
            self.end_headers()
            last_id = -1
            try:
                while True:
                    with lock:
                        jpg, cur_id = latest_jpg, frame_id
                    if jpg and cur_id != last_id:
                        last_id = cur_id
                        self.wfile.write(BOUNDARY)
                        self.wfile.write(b'Content-Type: image/jpeg\r\n')
                        self.wfile.write(f'Content-Length: {len(jpg)}\r\n\r\n'.encode())
                        self.wfile.write(jpg)
                        self.wfile.write(b'\r\n')
                    time.sleep(0.01)
            except (BrokenPipeError, ConnectionResetError):
                pass
        elif path == '/state':
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.end_headers()
            with lock:
                s = dict(state)
            self.wfile.write(json.dumps(s).encode())
        else:
            self.send_error(404)
    def log_message(self, format, *args):
        pass


threading.Thread(target=detector_worker, daemon=True).start()
while latest_jpg is None:
    time.sleep(0.1)

print(f'Blue tape detector ready: http://192.168.137.233:{PORT}/', flush=True)
ThreadingHTTPServer(('0.0.0.0', PORT), RequestHandler).serve_forever()
