#!/usr/bin/env python3
"""Flight-loop preview: text/MMASK above video; smooth MJPEG on worker thread."""

import json
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer
from socketserver import ThreadingMixIn

import cv2
import numpy as np

import config


def _encode_jpg(img, quality):
    ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, quality])
    return jpg.tobytes() if ok else None


def _encode_gray_jpg(gray, quality=35):
    if gray is None:
        return None
    ok, jpg = cv2.imencode(".jpg", gray, [cv2.IMWRITE_JPEG_QUALITY, quality])
    return jpg.tobytes() if ok else None


def _placeholder_jpg(w, h, q):
    img = np.zeros((max(h, 1), max(w, 1), 3), dtype=np.uint8)
    cv2.putText(img, "starting...", (12, max(h // 2, 24)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (180, 180, 180), 2)
    return _encode_jpg(img, q)


def build_flight_ctrl(state, vx, vy, yaw, yaw_only=False, center_only=False):
    deadband = getattr(config, "OFFSET_DEADBAND_PX", 9)
    ang_db = (
        getattr(config, "YAW_ONLY_ANGLE_DEADBAND_DEG", config.ANGLE_DEADBAND_DEG)
        if yaw_only
        else getattr(config, "ANGLE_DEADBAND_DEG", 3.0)
    )
    off = float(state.get("offset_px", 0))
    ang = float(state.get("angle_deg", 0))
    valid = bool(state.get("valid"))

    if not valid:
        la, ya, arr, yar = "none", "none", 0, 0
        pos, lat, yaw_t = "NO GUTTER", "LAT: hold", "YAW: hold"
    elif center_only:
        la, arr, lat = "hold", 0, "YAW: off (center-only)"
        pos = f"CENTER red line off={off:+.0f}px ({float(state.get('offset_cm', 0)):+.1f}cm)"
        if abs(off) <= deadband:
            ya, yar, yaw_t = "hold", 0, "CENTER: aligned"
        elif off > 0:
            ya, yar, yaw_t = "hold", 0, "CENTER: move RIGHT (vy>0)"
        else:
            ya, yar, yaw_t = "hold", 0, "CENTER: move LEFT (vy<0)"
    elif yaw_only:
        la, arr, lat = "hold", 0, "LAT: off (yaw-only)"
        stage = str(state.get("align_stage", "") or "")
        off_cm = float(state.get("offset_cm", 0) or 0)
        active = bool(state.get("yaw_align_active", False))
        if stage == "YAW_WAIT_CENTER":
            pos = f"YAW blocked: off={off_cm:+.1f}cm and ang={abs(ang):.1f} deg too small"
        else:
            tag = "ACTIVE" if active else "hold (<6.5 deg)"
            pos = f"YAW ang={ang:+.1f} deg {tag}"
        if abs(ang) < ang_db:
            ya, yar, yaw_t = "hold", 0, "YAW: aligned"
        elif ang > 0:
            ya, yar, yaw_t = "ccw", -1, "YAW: CCW (red line tilted right)"
        else:
            ya, yar, yaw_t = "cw", 1, "YAW: CW (red line tilted left)"
    elif abs(off) <= deadband:
        la, arr, pos, lat = "hold", 0, "GUTTER CENTERED", "LAT: hold"
        if abs(ang) < ang_db:
            ya, yar, yaw_t = "hold", 0, "YAW: hold"
        elif ang > 0:
            ya, yar, yaw_t = "ccw", -1, "YAW: CCW"
        else:
            ya, yar, yaw_t = "cw", 1, "YAW: CW"
    elif off > 0:
        la, arr, pos, lat = "right", 1, f"LEFT OF CENTER {off:+.0f}px", "ROLL/LAT: -> RIGHT"
        if abs(ang) < ang_db:
            ya, yar, yaw_t = "hold", 0, "YAW: hold"
        elif ang > 0:
            ya, yar, yaw_t = "ccw", -1, "YAW: CCW"
        else:
            ya, yar, yaw_t = "cw", 1, "YAW: CW"
    else:
        la, arr, pos, lat = "left", -1, f"RIGHT OF CENTER {off:+.0f}px", "ROLL/LAT: <- LEFT"
        if abs(ang) < ang_db:
            ya, yar, yaw_t = "hold", 0, "YAW: hold"
        elif ang > 0:
            ya, yar, yaw_t = "ccw", -1, "YAW: CCW"
        else:
            ya, yar, yaw_t = "cw", 1, "YAW: CW"

    pre = "FLICKER " if state.get("flicker") else ("HELD " if state.get("held") else "")
    return {
        "lat_action": la,
        "yaw_action": ya,
        "lateral_arrow": arr,
        "yaw_arrow": yar,
        "vx_cmd": float(vx),
        "vy_cmd": float(vy),
        "yaw_cmd": float(yaw),
        "hud_lines": [
            f"{pre}{pos}",
            f"vx={vx:+.3f}  {lat}  vy={vy:+.3f} m/s",
            f"{yaw_t}  yaw={yaw:+.3f} rad/s",
            f"angle={ang:+.1f}deg  conf={state.get('confidence', 0.0):.2f}",
        ],
    }


_PREVIEW_HTML = """<!doctype html><html><head><meta charset="utf-8">
<title>Gutter Preview</title>
<style>
body{margin:0;background:#101010;color:#eee;font-family:"Microsoft YaHei",Arial,sans-serif}
.panel{max-width:980px;margin:0 auto;padding:8px 10px 6px;text-align:left}
.row{display:flex;gap:12px;align-items:flex-start}
.txt{flex:1;min-width:0}
#h{font-size:15px;line-height:1.55;font-weight:bold;margin-bottom:4px}
#hud{font:13px/1.5 Consolas,"Microsoft YaHei",monospace;color:#ddd;margin:2px 0 6px;padding:6px 8px;background:#1a1a1a;border-left:3px solid #555}
#hud div{margin:1px 0}
#fc{font-size:14px;line-height:1.5;color:#9cf;margin:4px 0}
#ctrl{font-size:14px;line-height:1.55;color:#ddd;margin:0 0 10px}
.mask img{width:128px;height:96px;border:1px solid #555;background:#000;display:block}
.mask div{font-size:11px;color:#777;text-align:center;margin-top:2px}
#stream{display:block;width:480px;max-width:100%;margin:0 auto}
.ok{color:#6f6}.bad{color:#f66}.warn{color:#fa4}
.pos{color:#7fd}.lat{color:#7f9}.yaw{color:#fd7}.bat{color:#9df}.fwd{color:#f9a}
</style></head><body>
<div class="panel">
<div class="row">
<div class="txt">
<div id="h">Loading...</div>
<div id="hud"></div>
<div id="fc"></div>
<div id="ctrl"></div>
</div>
<div class="mask"><img id="maskimg" src="/mask" alt="mask"><div>MASK</div></div>
</div>
</div>
<img id="stream" src="/stream">
<script>
function posHint(j){
 if(!j.valid)return"\u672a\u68c0\u6d4b\u5230\u69fd";
 if(j.held&&j.flicker)return"\u77ed\u6682\u6296\u52a8\uff0c\u7ee7\u7eed\u8ddf\u8e2a";
 if(j.held)return"\u77ed\u6682\u4e22\u5931\uff0c\u7ee7\u7eed\u4e0a\u6b21\u69fd\u5fc3";
 var p=Number(j.offset_px||0);
 if(Math.abs(p)<=9)return"\u69fd\u5fc3\u5c45\u4e2d";
 if(p>0)return"\u98de\u673a\u504f\u5de6\u4e8e\u69fd\u5fc3 "+p.toFixed(0)+"px";
 return"\u98de\u673a\u504f\u53f3\u4e8e\u69fd\u5fc3 "+Math.abs(p).toFixed(0)+"px";
}
function latHint(j){
 if(!j.valid)return"-";
 if(j.lat_action==="left")return"\u2190 \u5411\u5de6\u4fee\u6b63";
 if(j.lat_action==="right")return"\u2192 \u5411\u53f3\u4fee\u6b63";
 return"\u65e0\u9700\u6a2a\u79fb";
}
function yawHint(j){
 if(!j.valid)return"-";
 if(j.yaw_action==="cw")return"\u987a\u65f6\u9488\u504f\u822a (CW)";
 if(j.yaw_action==="ccw")return"\u9006\u65f6\u9488\u504f\u822a (CCW)";
 return"\u65e0\u9700\u504f\u822a";
}
function refresh(){
 fetch('/state?_='+Date.now()).then(r=>r.json()).then(j=>{
  document.getElementById('h').innerHTML=
   (j.yaw_only?'<span class="yaw">YAW-ONLY</span> ':
   (j.center_only?'<span class="lat">CENTER-ONLY</span> ':
   (!j.yaw_only&&!j.center_only?'<span class="yaw">DUAL-ALIGN</span> ':'')))+
   '<span class="'+(j.valid?'ok':'bad')+'">'+(j.status||'')+'</span> '+
   'off='+Number(j.offset_px||0).toFixed(0)+'px / '+Number(j.offset_cm||0).toFixed(1)+'cm '+
   'ang='+Number(j.angle_deg||0).toFixed(1)+'\u00b0'+
   (j.yaw_only&&Number(j.filtered_angle_deg||0)!==0?' filt='+Number(j.filtered_angle_deg).toFixed(1)+'\u00b0':'')+' '+
   'w='+Number(j.gutter_width_px||0).toFixed(0)+'px '+
   'conf='+Number(j.confidence||0).toFixed(2)+' '+
   'cam='+Number(j.fps||0).toFixed(1)+' prev='+Number(j.preview_fps||0).toFixed(1);
  var hud=j.hud_lines||[];
  document.getElementById('hud').innerHTML=hud.length
   ?hud.map(function(l){return '<div>'+l+'</div>';}).join('')
   :'<div>\u2014</div>';
  var bat=(Number(j.battery_v||0)>0)?(Number(j.battery_v).toFixed(1)+'V'+(Number(j.battery_pct||-1)>=0?' ('+j.battery_pct+'%)':'')):'--V';
  var rngFresh=!!j.rangefinder_fresh;
  var rng=rngFresh&&Number(j.rangefinder_m||0)>0?('rng='+Number(j.rangefinder_m).toFixed(2)+'m'):'rng=--';
  var rel='rel='+Number(j.relative_alt_m||j.altitude_m||0).toFixed(2)+'m';
  var tgt=(j.alt_hold&&Number(j.alt_target_m||0)>0)?(' tgt='+Number(j.alt_target_m).toFixed(2)+'m'):'';
  var leftCm=Number(j.left_tof_cm||0);
  var leftFresh=!!j.left_tof_fresh;
  var propCm=Number(j.left_prop_cm||0);
  var pushCm=Number(j.left_tof_push_cm||70);
  var blockCm=Number(j.left_tof_block_cm||60);
  var emergCm=Number(j.left_tof_emergency_cm||50);
  var leftCls='';
  if(leftFresh&&leftCm>0){
   if(leftCm<=emergCm)leftCls='bad';
   else if(leftCm<=blockCm)leftCls='warn';
   else if(leftCm<=pushCm)leftCls='warn';
   else leftCls='ok';
  }
  var left=leftFresh&&leftCm>0?('<span class="'+leftCls+'">left='+leftCm.toFixed(0)+'cm prop~'+propCm.toFixed(0)+'cm</span>'):'left=--';
  var fcLink=j.dry_run?'<span class="warn">PREVIEW-ONLY</span>':
   (j.fc_sending?'<span class="ok">LIVE-FC \u2192\u53d1\u6307\u4ee4</span>':
   (j.fc_live&&(j.fc_mode||'').toUpperCase().indexOf('GUIDED')<0?
    '<span class="warn">LIVE \u7b49RC\u5207GUIDED</span>':
   (j.fc_live?'<span class="warn">LIVE-FC \u7b49\u89e3\u9501</span>':'<span class="bad">NO-FC</span>')));
  document.getElementById('fc').innerHTML=
   fcLink+' '+
   '<span class="'+(j.armed?'ok':'bad')+'">'+(j.armed?'ARMED':'DISARM')+'</span> '+
   'mode='+(j.fc_mode||'-')+' '+
   '<span class="bat">'+bat+'</span> '+rng+tgt+' '+rel+' '+left+
   (j.flight_reason?' <span class="warn">'+j.flight_reason+'</span>':'');
  document.getElementById('ctrl').innerHTML=
   '<span class="pos">'+posHint(j)+'</span><br>'+
   '<span class="lat">\u6a2a\u5411: '+latHint(j)+' &nbsp; vy='+Number(j.vy_cmd||0).toFixed(3)+' m/s</span><br>'+
   '<span class="yaw">\u504f\u822a: '+yawHint(j)+' &nbsp; yaw='+Number(j.yaw_cmd||0).toFixed(3)+' rad/s</span> '+
   '<span class="fwd">vx='+Number(j.vx_cmd||0).toFixed(3)+' vz='+Number(j.vz_cmd||0).toFixed(3)+'</span>';
  document.getElementById('maskimg').src='/mask?_='+Date.now();
 }).catch(function(e){
	  document.getElementById('h').innerHTML='<span class=\"bad\">FETCH ERROR</span> '+e;
	 });
}
setInterval(refresh,80);
refresh();
</script></body></html>""".encode("utf-8")


class GutterFlightPreview:
    BOUNDARY = b"--frame\r\n"

    def __init__(self, port=8080, preview_width=None, preview_height=None, preview_fps=None, jpeg_quality=None):
        self.port = port
        self.preview_width = preview_width or getattr(config, "PREVIEW_WIDTH", 480)
        self.preview_height = preview_height or getattr(config, "PREVIEW_HEIGHT", 360)
        self.preview_fps = max(preview_fps or getattr(config, "PREVIEW_FPS", 30), 1)
        self.jpeg_quality = jpeg_quality or getattr(config, "PREVIEW_JPEG_QUALITY", 40)
        self.lock = threading.Lock()
        self._data_lock = threading.Lock()
        self.latest_jpg = _placeholder_jpg(self.preview_width, self.preview_height, self.jpeg_quality)
        self.latest_mask_jpg = None
        self.latest_state = {"status": "starting"}
        self._shared = {"detector": None, "state": {}, "ctrl": {}, "detect_gen": -1}
        self._worker_running = False
        self._preview_fps_value = 0.0
        self._enc_count = 0
        self._enc_t0 = time.time()

    def _pick_frame(self, detector):
        if detector is None:
            return None
        overlay = detector.get_last_overlay()
        if overlay is not None:
            return overlay.copy()
        frame = detector.get_last_frame()
        return frame.copy() if frame is not None else None

    def _worker(self):
        interval = 1.0 / self.preview_fps
        while self._worker_running:
            t0 = time.time()
            with self._data_lock:
                snap = dict(self._shared)
            det = snap.get("detector")
            img = self._pick_frame(det)
            if img is not None:
                pw, ph = self.preview_width, self.preview_height
                if pw > 0 and ph > 0 and (img.shape[1] != pw or img.shape[0] != ph):
                    img = cv2.resize(img, (pw, ph), interpolation=cv2.INTER_AREA)
                jpg = _encode_jpg(img, self.jpeg_quality)
                if jpg:
                    with self.lock:
                        self.latest_jpg = jpg
                        self._enc_count += 1
                        now = time.time()
                        if now - self._enc_t0 >= 1.0:
                            self._preview_fps_value = self._enc_count / (now - self._enc_t0)
                            self._enc_count = 0
                            self._enc_t0 = now
                            self.latest_state["preview_fps"] = self._preview_fps_value
                if det is not None:
                    mask = det.get_last_mask()
                    if mask is not None:
                        small = cv2.resize(mask, (128, 96), interpolation=cv2.INTER_NEAREST)
                        mj = _encode_gray_jpg(small, 32)
                        if mj:
                            with self.lock:
                                self.latest_mask_jpg = mj
            time.sleep(max(interval - (time.time() - t0), 0.001))

    def start(self):
        preview = self

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):
                if self.path.split("?", 1)[0] in ("/", "/index.html"):
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html; charset=utf-8")
                    self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    self.wfile.write(_PREVIEW_HTML)
                    return
                if self.path.split("?", 1)[0] == "/state":
                    self.send_response(200)
                    self.send_header("Content-Type", "application/json; charset=utf-8")
                    self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    with preview.lock:
                        self.wfile.write(json.dumps(preview.latest_state, ensure_ascii=False).encode("utf-8"))
                    return
                if self.path.split("?", 1)[0] == "/mask":
                    self.send_response(200)
                    self.send_header("Content-Type", "image/jpeg")
                    self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    with preview.lock:
                        m = preview.latest_mask_jpg
                    if m:
                        self.wfile.write(m)
                    return
                if self.path.split("?", 1)[0] != "/stream":
                    self.send_error(404)
                    return
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                iv = 1.0 / max(preview.preview_fps, 1)
                while True:
                    with preview.lock:
                        frame = preview.latest_jpg
                    if not frame:
                        time.sleep(iv)
                        continue
                    try:
                        self.wfile.write(preview.BOUNDARY)
                        self.wfile.write(b"Content-Type: image/jpeg\r\n")
                        self.wfile.write(f"Content-Length: {len(frame)}\r\n\r\n".encode())
                        self.wfile.write(frame)
                        self.wfile.write(b"\r\n")
                        time.sleep(iv)
                    except (BrokenPipeError, ConnectionResetError):
                        break

            def log_message(self, fmt, *args):
                return

        class Server(ThreadingMixIn, HTTPServer):
            daemon_threads = True
            allow_reuse_address = True

        self._server = Server(("0.0.0.0", self.port), Handler)
        threading.Thread(target=self._server.serve_forever, daemon=True).start()
        self._worker_running = True
        threading.Thread(target=self._worker, daemon=True).start()
        print(f"[PREVIEW] worker {self.preview_fps}fps http://0.0.0.0:{self.port}/", flush=True)

    def update(self, detector, state, vx, vy, yaw, extra=None):
        extra = extra or {}
        state = dict(state)
        state["align_stage"] = extra.get("align_stage", state.get("align_stage", ""))
        state["yaw_align_active"] = bool(extra.get("yaw_align_active", False))
        ctrl = build_flight_ctrl(
            state, vx, vy, yaw,
            yaw_only=bool(extra.get("yaw_only", False)),
            center_only=bool(extra.get("center_only", False)),
        )
        state["fps"] = float(state.get("fps", detector.get_fps() if detector else 0.0))
        state["status"] = (
            "GUTTER FLICKER" if state.get("flicker")
            else ("GUTTER HELD" if state.get("held")
            else ("GUTTER OK" if state.get("valid") else "NO GUTTER"))
        )
        if state.get("blue_mode"):
            state["status"] += f" ({state['blue_mode']})"
        state.update({
            "lat_action": ctrl["lat_action"],
            "yaw_action": ctrl["yaw_action"],
            "vx_cmd": ctrl["vx_cmd"],
            "vy_cmd": ctrl["vy_cmd"],
            "yaw_cmd": ctrl["yaw_cmd"],
            "hud_lines": ctrl["hud_lines"],
            "armed": bool(extra.get("armed", False)),
            "fc_mode": extra.get("mode", ""),
            "altitude_m": float(extra.get("relative_alt_m", extra.get("altitude_m", 0.0)) or 0.0),
            "relative_alt_m": float(extra.get("relative_alt_m", extra.get("altitude_m", 0.0)) or 0.0),
            "rangefinder_m": float(extra.get("rangefinder_m", 0.0) or 0.0),
            "rangefinder_fresh": bool(extra.get("rangefinder_fresh", False)),
            "alt_target_m": float(extra.get("alt_target_m", 0.0) or 0.0),
            "alt_hold": bool(extra.get("alt_hold", False)),
            "vz_cmd": float(extra.get("vz_cmd", 0.0) or 0.0),
            "battery_v": float(extra.get("battery_v", 0.0) or 0.0),
            "battery_pct": int(extra.get("battery_pct", -1)),
            "left_tof_cm": float(extra.get("left_tof_cm", 0.0) or 0.0),
            "left_tof_fresh": bool(extra.get("left_tof_fresh", False)),
            "left_prop_cm": float(extra.get("left_prop_cm", 0.0) or 0.0),
            "left_tof_push_cm": float(extra.get("left_tof_push_cm", 70) or 70),
            "left_tof_block_cm": float(extra.get("left_tof_block_cm", 60) or 60),
            "left_tof_emergency_cm": float(extra.get("left_tof_emergency_cm", 50) or 50),
            "flight_reason": extra.get("reason", ""),
            "preview_fps": float(self._preview_fps_value),
            "align_stage": extra.get("align_stage", ""),
            "filtered_angle_deg": float(extra.get("filtered_angle_deg", 0.0) or 0.0),
            "yaw_align_active": bool(extra.get("yaw_align_active", False)),
            "dry_run": bool(extra.get("dry_run", False)),
            "fc_live": bool(extra.get("fc_live", False)),
            "fc_sending": bool(extra.get("fc_sending", False)),
            "yaw_only": bool(extra.get("yaw_only", False)),
            "filtered_angle_deg": float(extra.get("filtered_angle_deg", 0.0) or 0.0),
            "yaw_align_active": bool(extra.get("yaw_align_active", False)),
        })
        with self.lock:
            self.latest_state = dict(state)
        with self._data_lock:
            self._shared = {
                "detector": detector,
                "state": state,
                "ctrl": ctrl,
                "detect_gen": int(state.get("detect_gen", 0)),
            }
