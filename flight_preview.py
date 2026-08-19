"""HTTP MJPEG preview for flight_controller (video + MASK sidebar)."""
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer
from socketserver import ThreadingMixIn

import cv2
import numpy as np

import config

PORT = 8080
BOUNDARY = b"--frame\r\n"
WIDTH = config.CAMERA_WIDTH
HEIGHT = config.CAMERA_HEIGHT
CX = WIDTH // 2
ROI_TOP = int(HEIGHT * (1 - config.ROI_BOTTOM_RATIO))
STREAM_W = getattr(config, "PREVIEW_WIDTH", 480)
STREAM_H = getattr(config, "PREVIEW_HEIGHT", 360)
MASK_W = getattr(config, "PREVIEW_MASK_W", 128)
MASK_H = getattr(config, "PREVIEW_MASK_H", 96)
JPEG_Q = getattr(config, "PREVIEW_JPEG_QUALITY", 48)
ENCODE_FPS = getattr(config, "PREVIEW_FPS", 24)
PREVIEW_CLAHE = getattr(config, "PREVIEW_CLAHE", True)

_PREVIEW_HTML = """<!doctype html><html><head><meta charset="utf-8">
<title>Line Flight</title>
<style>
body{margin:0;background:#101010;color:#eee;font-family:"Microsoft YaHei",sans-serif}
.panel{max-width:920px;margin:0 auto;padding:8px 10px;text-align:left}
.row{display:flex;gap:12px;align-items:flex-start}
.txt{flex:1;min-width:0}
#h{font-size:15px;line-height:1.55;font-weight:bold;margin-bottom:4px}
#fc{font-size:14px;line-height:1.5;color:#9cf;margin-bottom:6px}
.bat{color:#9df;font-weight:bold}
.mask img{width:128px;height:96px;border:1px solid #555;background:#000;display:block}
.mask div{font-size:11px;color:#777;text-align:center;margin-top:2px}
#stream{display:block;width:480px;max-width:100%;margin:0 auto}
.ok{color:#6f6}.bad{color:#f66}
</style></head><body>
<div class="panel"><div class="row">
<div class="txt"><div id="h">loading...</div><div id="fc"></div></div>
<div class="mask"><img id="maskimg" src="/mask" alt="mask"><div>MASK</div></div>
</div></div>
<img id="stream" src="/stream">
<script>
function refresh(){
 fetch('/state?_='+Date.now()).then(r=>r.json()).then(j=>{
  var bat=(Number(j.battery_v||0)>0)?(Number(j.battery_v).toFixed(1)+'V'+(Number(j.battery_pct||-1)>=0?' ('+j.battery_pct+'%)':'')):'--V';
  document.getElementById('h').innerHTML=
   '<span class="'+(j.valid?'ok':'bad')+'"><b>'+(j.line_status||'')+'</b></span> '+
   'off='+Number(j.offset_cm||0).toFixed(1)+'cm raw_off='+Number(j.raw_offset_cm||0).toFixed(1)+'cm filt='+Number(j.filt_offset_cm||0).toFixed(1)+'cm ang='+Number(j.angle_deg||0).toFixed(1)+'\u00b0 raw='+Number(j.raw_angle_deg||0).toFixed(1)+'\u00b0 '+
   'yawErr='+Number(j.yaw_err||0).toFixed(1)+'\u00b0 '+
   'vx='+Number(j.vx||0).toFixed(2)+' vy='+Number(j.vy||0).toFixed(2)+
   ' yaw='+Number(j.yaw||0).toFixed(3)+' pv='+Number(j.preview_fps||0).toFixed(0)+'fps '+
   'cam='+Number(j.fps||0).toFixed(0)+'fps ['+(j.status||'')+'] mode='+(j.mode||'')+' armed='+j.armed;
  var tx='TX vy='+Number(j.tx_vy||0).toFixed(3)+' yaw='+Number(j.tx_yaw||0).toFixed(3);
  if(j.tx_active){tx='<span class="ok">'+tx+' FC执行中</span>';}
  else if(j.tx_streaming&&!j.fc_accepts){tx='<span class="warn">'+tx+' 已发(等GUIDED)</span>';}
  else if(j.tx_streaming){tx='<span class="ok">'+tx+' 发送中</span>';}
  else if((j.status||'').indexOf('disarmed')>=0){tx='<span class="bad">'+tx+' 未解锁</span>';}
  else{tx='<span class="warn">'+tx+' cmd=0</span>';}
  document.getElementById('fc').innerHTML=
   '<span class="bat">BAT '+bat+'</span> alt='+Number(j.alt_m||0).toFixed(2)+'m<br>'+tx;
  document.getElementById('maskimg').src='/mask?_='+Date.now();
 }).catch(()=>{});
}
setInterval(refresh,300);refresh();
</script></body></html>"""


class FlightPreview:
    def __init__(self):
        self._state_lock = threading.Lock()
        self._jpg_lock = threading.Lock()
        self._jpg = None
        self._mask_jpg = None
        self._jpg_seq = 0
        self._line_detector = None
        self._running = False
        self.state = {
            "valid": False,
            "offset_cm": 0.0,
            "raw_offset_cm": 0.0,
            "filt_offset_cm": 0.0,
            "angle_deg": 0.0,
            "raw_angle_deg": 0.0,
            "yaw_err": 0.0,
            "vx": 0.0,
            "vy": 0.0,
            "yaw": 0.0,
            "tx_vx": 0.0,
            "tx_vy": 0.0,
            "tx_yaw": 0.0,
            "tx_active": False,
            "tx_streaming": False,
            "fc_accepts": False,
            "filt_offset_cm": 0.0,
            "ctrl_auth": 0.0,
            "mode": "",
            "armed": False,
            "status": "starting",
            "line_status": "NO BLUE",
            "fps": 0.0,
            "preview_fps": 0.0,
            "alt_m": 0.0,
            "wall_cm": -1,
            "battery_v": 0.0,
            "battery_pct": -1,
        }
        self._server = None

    def update(self, **kwargs):
        with self._state_lock:
            self.state.update(kwargs)

    def _enhance_preview(self, img):
        if not PREVIEW_CLAHE or img is None:
            return img
        if float(img.mean()) >= 70:
            return img
        lab = cv2.cvtColor(img, cv2.COLOR_BGR2LAB)
        l, a, b = cv2.split(lab)
        clahe = cv2.createCLAHE(clipLimit=2.2, tileGridSize=(8, 8))
        l = clahe.apply(l)
        return cv2.cvtColor(cv2.merge([l, a, b]), cv2.COLOR_LAB2BGR)

    def _placeholder_jpg(self):
        img = np.zeros((STREAM_H, STREAM_W, 3), dtype=np.uint8)
        cv2.putText(img, "camera starting...", (40, STREAM_H // 2),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (180, 180, 180), 2)
        ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, JPEG_Q])
        return jpg.tobytes() if ok else None

    def _draw_overlay(self, frame, mask, det, st):
        overlay = frame.copy()
        cv2.rectangle(overlay, (0, ROI_TOP), (WIDTH - 1, HEIGHT - 1), (80, 80, 80), 1)
        cv2.line(overlay, (CX, ROI_TOP), (CX, HEIGHT - 1), (0, 255, 0), 2)

        if det:
            x, y, w, h = det["bbox"]
            cv2.rectangle(overlay, (x, y), (x + w, y + h), (0, 255, 255), 1)
            pts = det.get("line_pts") or []
            for px, py in pts[::2]:
                cv2.circle(overlay, (px, py), 2, (255, 200, 0), -1)
            if len(pts) >= 2:
                # Red line only on measured tape rows — no extrapolation outside bbox
                pts_sorted = sorted(pts, key=lambda p: p[1])
                arr = np.array(pts_sorted, dtype=np.int32).reshape(-1, 1, 2)
                cv2.polylines(overlay, [arr], False, (0, 0, 255), 2)
            elif det.get("bbox"):
                x, y, w, h = det["bbox"]
                cx_line = det.get("center_x", det.get("bottom_x", CX))
                cv2.line(overlay, (cx_line, y), (cx_line, y + h - 1), (0, 0, 255), 2)

        if mask is not None:
            mh, mw = 120, 160
            mask_small = cv2.resize(mask, (mw, mh), interpolation=cv2.INTER_NEAREST)
            mask_bgr = cv2.cvtColor(mask_small, cv2.COLOR_GRAY2BGR)
            h, w = overlay.shape[:2]
            overlay[h - mh:h, w - mw:w] = mask_bgr
            cv2.rectangle(overlay, (w - mw, h - mh), (w - 1, h - 1), (255, 255, 255), 1)
            cv2.putText(overlay, "MASK", (w - mw + 6, h - 8),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1)

        bat_v = float(st.get("battery_v", 0) or 0)
        bat_txt = f"BAT {bat_v:.1f}V" if bat_v > 0 else "BAT --V"
        pct = int(st.get("battery_pct", -1))
        if pct >= 0:
            bat_txt += f" {pct}%"
        cv2.putText(overlay, bat_txt, (10, HEIGHT - 12),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (150, 220, 255), 2)

        status = str(st.get("status", ""))
        tx_vy = float(st.get("tx_vy", 0) or 0)
        tx_yaw = float(st.get("tx_yaw", 0) or 0)
        if st.get("tx_active"):
            tx_line = f"TX vy={tx_vy:+.3f} yaw={tx_yaw:+.3f}"
            tx_color = (0, 255, 120)
        elif "need GUIDED" in status or "LOITER" in str(st.get("mode", "")).upper():
            tx_line = f"TX BLOCKED - need GUIDED (now {st.get('mode','')})"
            tx_color = (0, 80, 255)
        elif not st.get("armed"):
            tx_line = "TX BLOCKED - disarmed"
            tx_color = (0, 180, 255)
        else:
            tx_line = f"TX vy={tx_vy:+.3f} yaw={tx_yaw:+.3f}"
            tx_color = (0, 140, 255)
        cv2.putText(overlay, tx_line, (10, ROI_TOP + 22),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, tx_color, 2)
        raw_ang = float(st.get("raw_angle_deg", st.get("angle_deg", 0)) or 0)
        ang = float(st.get("angle_deg", 0) or 0)
        cv2.putText(overlay, f"ang={ang:+.1f} raw={raw_ang:+.1f}",
                    (10, ROI_TOP + 48), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 220, 0), 2)

        return overlay

    def _encode_frame(self, line_detector):
        with self._state_lock:
            st = dict(self.state)
        frame = line_detector.get_last_frame()
        if frame is None:
            ph = self._placeholder_jpg()
            if ph:
                with self._jpg_lock:
                    self._jpg = ph
                    self._jpg_seq += 1
            return
        mask = line_detector.get_last_mask()
        det = line_detector.get_last_detection()

        overlay = self._draw_overlay(frame, mask, det, st)
        overlay = self._enhance_preview(overlay)
        small = cv2.resize(overlay, (STREAM_W, STREAM_H), interpolation=cv2.INTER_AREA)
        ok, jpg = cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, JPEG_Q])
        if ok:
            with self._jpg_lock:
                self._jpg = jpg.tobytes()
                self._jpg_seq += 1

        if mask is not None:
            roi = mask[ROI_TOP:, :]
            msmall = cv2.resize(roi, (MASK_W, MASK_H), interpolation=cv2.INTER_NEAREST)
            okm, mjpg = cv2.imencode(".jpg", msmall, [cv2.IMWRITE_JPEG_QUALITY, 40])
            if okm:
                with self._jpg_lock:
                    self._mask_jpg = mjpg.tobytes()

    def _encoder_loop(self):
        interval = 1.0 / max(ENCODE_FPS, 1)
        enc_n, enc_t = 0, time.time()
        while self._running:
            t0 = time.time()
            try:
                if self._line_detector is not None:
                    self._encode_frame(self._line_detector)
            except Exception as exc:
                print(f"[PREVIEW] encode error: {exc}", flush=True)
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
        with self._jpg_lock:
            ph = self._placeholder_jpg()
            if ph:
                self._jpg = ph
        threading.Thread(target=self._encoder_loop, daemon=True).start()

        preview = self
        state_lock = self._state_lock
        jpg_lock = self._jpg_lock

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):
                path = self.path.split("?", 1)[0]
                if path in ("/", "/index.html"):
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html; charset=utf-8")
                    self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    self.wfile.write(_PREVIEW_HTML.encode("utf-8"))
                    return
                if path == "/state":
                    self.send_response(200)
                    self.send_header("Content-Type", "application/json")
                    self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    with state_lock:
                        self.wfile.write(json.dumps(preview.state).encode())
                    return
                if path == "/mask":
                    self.send_response(200)
                    self.send_header("Content-Type", "image/jpeg")
                    self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    with jpg_lock:
                        m = preview._mask_jpg
                    if m:
                        self.wfile.write(m)
                    return
                if path != "/stream":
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
        print(f"[CTRL] Preview: http://0.0.0.0:{PORT}/ (encode {ENCODE_FPS}fps + /mask)", flush=True)

    def stop(self):
        self._running = False
