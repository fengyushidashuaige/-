#!/usr/bin/env python3
"""Live MJPEG preview for aluminium gutter detection.

Run on RK3588:
  python3 /home/gutter_preview.py

Open from PC after forwarding:
  adb forward tcp:8080 tcp:8080
  http://127.0.0.1:8080/
"""

import argparse
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer
from socketserver import ThreadingMixIn

import cv2

import config
from gutter_detector import GutterDetector
from pid import PID, SlewLimiter, CommandCoast


BOUNDARY = b"--frame\r\n"

latest_jpg = None
latest_state = {
    "valid": False,
    "offset_px": 0,
    "offset_cm": 0.0,
    "angle_deg": 0.0,
    "gutter_width_px": 0,
    "confidence": 0.0,
    "fps": 0.0,
    "status": "starting",
    "lat_action": "none",
    "yaw_action": "none",
    "vy_cmd": 0.0,
    "yaw_cmd": 0.0,
}
lock = threading.Lock()


class PreviewController:
    """Mirror flight_controller PID for on-screen correction hints."""

    def __init__(self):
        self.line_pid = PID(
            kp=config.LINE_KP, ki=config.LINE_KI, kd=config.LINE_KD,
            max_i=config.LINE_MAX_I, max_out=config.LINE_MAX_OUT,
        )
        self.yaw_pid = PID(
            kp=config.YAW_KP, ki=config.YAW_KI, kd=config.YAW_KD,
            max_i=config.YAW_MAX_I, max_out=config.YAW_MAX_OUT,
        )
        self._filtered_offset = 0.0
        self._smooth_vy = 0.0
        self._smooth_yaw = 0.0
        self._last_t = None
        self._vy_slew = SlewLimiter(getattr(config, "CMD_SLEW_VY", 0.42))
        self._yaw_slew = SlewLimiter(getattr(config, "CMD_SLEW_YAW", 0.48))
        self._coast = CommandCoast(getattr(config, "CMD_COAST_SEC", 0.90))

    def reset(self):
        self.line_pid.reset()
        self.yaw_pid.reset()
        self._filtered_offset = 0.0
        self._smooth_vy = 0.0
        self._smooth_yaw = 0.0
        self._last_t = None
        self._vy_slew.reset(0.0)
        self._yaw_slew.reset(0.0)
        self._coast.reset()

    def compute(self, state: dict):
        now = time.time()
        if self._last_t is None:
            self._last_t = now
        dt = max(now - self._last_t, 0.001)
        self._last_t = now

        offset_px = float(state.get("offset_px", 0))
        offset_cm = float(state.get("offset_cm", 0.0))
        angle_deg = float(state.get("angle_deg", 0.0))
        valid = bool(state.get("valid"))
        held = bool(state.get("held"))

        deadband_px = getattr(config, "OFFSET_DEADBAND_PX", 9)
        angle_deadband = getattr(config, "ANGLE_DEADBAND_DEG", 3.0)

        if not valid:
            vy, yaw_cmd = self._coast.update(False, 0.0, 0.0, dt)
            coasting = abs(vy) > 0.001 or abs(yaw_cmd) > 0.001
            if not coasting:
                self.line_pid.reset()
                self._filtered_offset = 0.0
                self._smooth_vy = 0.0
                self._smooth_yaw = 0.0
            return {
                "lat_action": "none",
                "yaw_action": "none",
                "vy_cmd": float(vy),
                "yaw_cmd": float(yaw_cmd),
                "offset_px": offset_px,
                "angle_deg": angle_deg,
                "lateral_arrow": 0,
                "yaw_arrow": 0,
                "held": False,
                "hud_lines": [
                    "COASTING" if coasting else "NO GUTTER",
                    f"LAT: {'coast' if coasting else 'hold'}  vy={vy:+.3f} m/s",
                    f"YAW: {'coast' if coasting else 'hold'}  yaw={yaw_cmd:+.3f} rad/s",
                    f"angle={angle_deg:+.1f}deg",
                ],
            }

        alpha = getattr(config, "OFFSET_FILTER_ALPHA", 0.42)
        self._filtered_offset = alpha * offset_cm + (1.0 - alpha) * self._filtered_offset
        if abs(self._filtered_offset * config.PIXELS_PER_CM) < deadband_px:
            offset_for_pid = 0.0
        else:
            offset_for_pid = self._filtered_offset

        if abs(offset_px) <= deadband_px:
            lat_action = "hold"
            lateral_arrow = 0
            hud_pos = "GUTTER CENTERED"
            hud_lat = "LAT: hold"
        elif offset_px > 0:
            lat_action = "right"
            lateral_arrow = 1
            hud_pos = f"LEFT OF CENTER {offset_px:+.0f}px"
            hud_lat = "ROLL/LAT: -> move RIGHT"
        else:
            lat_action = "left"
            lateral_arrow = -1
            hud_pos = f"RIGHT OF CENTER {offset_px:+.0f}px"
            hud_lat = "ROLL/LAT: <- move LEFT"

        ang = angle_deg
        if abs(ang) < angle_deadband:
            ang = 0.0
            yaw_action = "hold"
            yaw_arrow = 0
            hud_yaw = "YAW: hold"
        elif ang > 0:
            yaw_action = "ccw"
            yaw_arrow = -1
            hud_yaw = "YAW: CCW (nose right -> turn left)"
        else:
            yaw_action = "cw"
            yaw_arrow = 1
            hud_yaw = "YAW: CW (nose left -> turn right)"

        # offset -> vy (lateral centering); angle -> yaw (heading alignment)
        vy = 0.0
        yaw_cmd = 0.0
        if offset_for_pid != 0.0:
            line_err = -offset_for_pid if getattr(config, "LINE_PID_NEGATE", True) else offset_for_pid
            vy_raw = self.line_pid.update(line_err, dt)
            angle_scale = max(
                0.3,
                1.0 - abs(angle_deg) / getattr(config, "VY_ANGLE_SCALE_DEG", 28.0),
            )
            vy = vy_raw * angle_scale
        if ang != 0.0:
            yaw_err = ang if getattr(config, "YAW_PID_NEGATE", True) else -ang
            yaw_raw = self.yaw_pid.update(yaw_err, dt)
            alpha_yaw = getattr(config, "YAW_SMOOTH_ALPHA", 0.35)
            self._smooth_yaw = alpha_yaw * yaw_raw + (1.0 - alpha_yaw) * self._smooth_yaw
            yaw_cmd = max(-config.YAW_MAX_OUT, min(config.YAW_MAX_OUT, self._smooth_yaw))

        alpha_vy = getattr(config, "VY_SMOOTH_ALPHA", 0.30)
        self._smooth_vy = alpha_vy * vy + (1.0 - alpha_vy) * self._smooth_vy
        vy = max(-config.MAX_LATERAL_SPEED, min(config.MAX_LATERAL_SPEED, self._smooth_vy))
        vy = self._vy_slew.step(vy, dt)
        yaw_cmd = self._yaw_slew.step(yaw_cmd, dt)

        if held and not state.get("flicker"):
            scale = getattr(config, "GUTTER_HELD_CMD_SCALE", 1.0)
            if scale < 1.0:
                vy *= scale
                yaw_cmd *= scale

        vy, yaw_cmd = self._coast.update(True, vy, yaw_cmd, dt)

        status_prefix = "FLICKER " if state.get("flicker") else ("HELD " if held else "")

        return {
            "lat_action": lat_action,
            "yaw_action": yaw_action,
            "vy_cmd": float(vy),
            "yaw_cmd": float(yaw_cmd),
            "offset_px": offset_px,
            "angle_deg": angle_deg,
            "lateral_arrow": lateral_arrow,
            "yaw_arrow": yaw_arrow,
            "held": held,
            "hud_lines": [
                f"{status_prefix}{hud_pos}",
                f"{hud_lat}  vy={vy:+.3f} m/s",
                f"{hud_yaw}  yaw={yaw_cmd:+.3f} rad/s",
                f"angle={angle_deg:+.1f}deg  conf={state.get('confidence', 0.0):.2f}",
            ],
        }


def _draw_arrow(overlay, x1, y1, x2, y2, color, thickness=3):
    cv2.arrowedLine(overlay, (x1, y1), (x2, y2), color, thickness, tipLength=0.35)


def draw_control_hud(overlay, state: dict, ctrl: dict):
    h, w = overlay.shape[:2]
    cx = w // 2
    cy = int(h * 0.72)

    cv2.line(overlay, (cx, int(h * 0.18)), (cx, h - 8), (0, 220, 255), 1)
    cv2.putText(overlay, "CENTER", (cx + 6, int(h * 0.20)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 220, 255), 1)

    center_x = int(round(float(state.get("center_bottom_x", cx + state.get("offset_px", 0)))))
    center_x = max(0, min(w - 1, center_x))
    cv2.circle(overlay, (center_x, cy), 8, (0, 0, 255), -1)
    cv2.line(overlay, (cx, cy), (center_x, cy), (0, 0, 255), 2)

    lat_arrow = ctrl.get("lateral_arrow", 0)
    if lat_arrow < 0:
        _draw_arrow(overlay, cx + 70, cy, cx - 70, cy, (0, 255, 120), 4)
    elif lat_arrow > 0:
        _draw_arrow(overlay, cx - 70, cy, cx + 70, cy, (0, 255, 120), 4)

    yaw_arrow = ctrl.get("yaw_arrow", 0)
    top_y = int(h * 0.14)
    if yaw_arrow > 0:
        cv2.ellipse(overlay, (cx, top_y + 28), (34, 18), 0, 200, 340, (255, 180, 0), 3)
        cv2.putText(overlay, "CW", (cx - 16, top_y + 8), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 180, 0), 2)
    elif yaw_arrow < 0:
        cv2.ellipse(overlay, (cx, top_y + 28), (34, 18), 0, -20, 120, (255, 180, 0), 3)
        cv2.putText(overlay, "CCW", (cx - 20, top_y + 8), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 180, 0), 2)

    panel_y = 42
    lines = ctrl.get("hud_lines") or [
        ctrl.get("position_hint", ""),
        f"LAT vy={ctrl.get('vy_cmd', 0.0):+.3f}",
        f"YAW yaw={ctrl.get('yaw_cmd', 0.0):+.3f}",
    ]
    for i, text in enumerate(lines):
        y = panel_y + i * 24
        cv2.rectangle(overlay, (8, y - 18), (w - 8, y + 4), (0, 0, 0), -1)
        cv2.putText(overlay, text, (14, y), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (240, 240, 240), 2)


def vision_loop(args):
    global latest_jpg, latest_state

    detector = GutterDetector(device=args.device, width=args.width, height=args.height, fps=args.fps)
    controller = PreviewController()
    if not detector.open():
        with lock:
            latest_state["status"] = "camera open failed"
        return

    frame_interval = 1.0 / max(args.preview_fps, 1)
    last_encode = 0.0

    while True:
        state = detector.get_gutter_state()
        state["fps"] = detector.get_fps()
        state["status"] = (
            "GUTTER FLICKER" if state.get("flicker")
            else ("GUTTER HELD" if state.get("held")
            else ("GUTTER OK" if state["valid"] else "NO GUTTER"))
        )
        if state.get("blue_mode"):
            state["status"] += f" ({state['blue_mode']})"
        ctrl = controller.compute(state)
        state.update({
            "lat_action": ctrl["lat_action"],
            "yaw_action": ctrl["yaw_action"],
            "vy_cmd": ctrl["vy_cmd"],
            "yaw_cmd": ctrl["yaw_cmd"],
            "held": ctrl.get("held", False),
            "flicker": state.get("flicker", False),
        })

        now = time.time()
        if now - last_encode >= frame_interval:
            last_encode = now
            overlay = detector.get_last_overlay()
            if overlay is None:
                overlay = detector.get_last_frame()
            if overlay is not None:
                draw_control_hud(overlay, state, ctrl)
                mask = detector.get_last_mask()
                if mask is not None:
                    mh, mw = 120, 160
                    mask_small = cv2.resize(mask, (mw, mh))
                    mask_bgr = cv2.cvtColor(mask_small, cv2.COLOR_GRAY2BGR)
                    h, w = overlay.shape[:2]
                    overlay[h - mh:h, w - mw:w] = mask_bgr
                    cv2.rectangle(overlay, (w - mw, h - mh), (w - 1, h - 1), (255, 255, 255), 1)
                    cv2.putText(
                        overlay,
                        "MASK",
                        (w - mw + 5, h - 6),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.38,
                        (255, 255, 255),
                        1,
                    )
                if args.preview_width > 0 and args.preview_height > 0:
                    overlay = cv2.resize(overlay, (args.preview_width, args.preview_height))
                ok, jpg = cv2.imencode(".jpg", overlay, [cv2.IMWRITE_JPEG_QUALITY, args.jpeg_quality])
                if ok:
                    with lock:
                        latest_jpg = jpg.tobytes()

        with lock:
            latest_state = dict(state)


class Server(ThreadingMixIn, HTTPServer):
    daemon_threads = True
    allow_reuse_address = True


class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path in ("/", "/index.html"):
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.end_headers()
            self.wfile.write(
                """<!doctype html><html><head><meta charset="utf-8">
<title>Gutter Preview</title>
<style>
body{margin:0;background:#101010;color:#eee;font-family:"Microsoft YaHei",Arial,sans-serif;text-align:center}
#h{font-size:15px;line-height:1.55;padding:8px 10px;text-align:left;max-width:980px;margin:0 auto}
#ctrl{font-size:14px;line-height:1.5;padding:0 10px 8px;text-align:left;max-width:980px;margin:0 auto;color:#ddd}
img{max-width:100vw;max-height:78vh}
.ok{color:#66ff99}.bad{color:#ff6666}
.pos{color:#7fdfff}.lat{color:#7dff9a}.yaw{color:#ffd27f}
</style></head>
<body><div id="h">loading...</div><div id="ctrl"></div><img src="/stream">
<script>
function posHint(j){
 if(!j.valid) return "\\u672a\\u68c0\\u6d4b\\u5230\\u69fd";
 if(j.held && j.flicker) return "\\u77ed\\u6682\\u6296\\u52a8\\uff0c\\u7ee7\\u7eed\\u8ddf\\u8e2a";
 if(j.held) return "\\u77ed\\u6682\\u4e22\\u5931\\uff0c\\u7ee7\\u7eed\\u4e0a\\u6b21\\u69fd\\u5fc3";
 var px=Number(j.offset_px||0);
 if(Math.abs(px)<=9) return "\\u69fd\\u5fc3\\u5c45\\u4e2d";
 if(px>0) return "\\u98de\\u673a\\u504f\\u5de6\\u4e8e\\u69fd\\u5fc3 "+px.toFixed(0)+"px";
 return "\\u98de\\u673a\\u504f\\u53f3\\u4e8e\\u69fd\\u5fc3 "+Math.abs(px).toFixed(0)+"px";
}
function latHint(j){
 if(!j.valid) return "-";
 if(j.lat_action==="left") return "\\u2190 \\u5411\\u5de6\\u4fee\\u6b63";
 if(j.lat_action==="right") return "\\u2192 \\u5411\\u53f3\\u4fee\\u6b63";
 return "\\u65e0\\u9700\\u6a2a\\u79fb";
}
function yawHint(j){
 if(!j.valid) return "-";
 if(j.yaw_action==="cw") return "\\u987a\\u65f6\\u9488\\u504f\\u822a (CW)";
 if(j.yaw_action==="ccw") return "\\u9006\\u65f6\\u9488\\u504f\\u822a (CCW)";
 return "\\u65e0\\u9700\\u504f\\u822a";
}
setInterval(()=>fetch('/state').then(r=>r.json()).then(j=>{
 const cls=j.valid?'ok':'bad';
 document.getElementById('h').innerHTML =
 '<b class="'+cls+'">'+(j.status||'')+'</b> '+
 'off='+Number(j.offset_px||0).toFixed(0)+'px / '+Number(j.offset_cm||0).toFixed(1)+'cm &nbsp; '+
 'angle='+Number(j.angle_deg||0).toFixed(1)+'deg &nbsp; '+
 'width='+Number(j.gutter_width_px||0).toFixed(0)+'px &nbsp; '+
 'conf='+Number(j.confidence||0).toFixed(2)+' &nbsp; fps='+Number(j.fps||0).toFixed(1);
 document.getElementById('ctrl').innerHTML =
 '<span class="pos">'+posHint(j)+'</span><br>'+
 '<span class="lat">\\u6a2a\\u5411: '+latHint(j)+' &nbsp; vy='+Number(j.vy_cmd||0).toFixed(3)+' m/s</span><br>'+
 '<span class="yaw">\\u504f\\u822a: '+yawHint(j)+' &nbsp; yaw='+Number(j.yaw_cmd||0).toFixed(3)+' rad/s</span>';
}).catch(()=>{});},250);
</script></body></html>""".encode("utf-8")
            )
            return

        if self.path == "/state":
            self.send_response(200)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Cache-Control", "no-cache")
            self.end_headers()
            with lock:
                self.wfile.write(json.dumps(latest_state, ensure_ascii=False).encode("utf-8"))
            return

        if self.path != "/stream":
            self.send_error(404)
            return

        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-cache, no-store, must-revalidate")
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
                time.sleep(0.03)
            except (BrokenPipeError, ConnectionResetError):
                break

    def log_message(self, fmt, *args):
        return


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--device", type=int, default=None)
    parser.add_argument("--width", type=int, default=config.CAMERA_WIDTH)
    parser.add_argument("--height", type=int, default=config.CAMERA_HEIGHT)
    parser.add_argument("--fps", type=int, default=min(config.CAMERA_FPS, 30))
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--preview-width", type=int, default=getattr(config, "PREVIEW_WIDTH", 480))
    parser.add_argument("--preview-height", type=int, default=getattr(config, "PREVIEW_HEIGHT", 360))
    parser.add_argument("--preview-fps", type=int, default=getattr(config, "PREVIEW_FPS", 24))
    parser.add_argument("--jpeg-quality", type=int, default=getattr(config, "PREVIEW_JPEG_QUALITY", 55))
    args = parser.parse_args()

    threading.Thread(target=vision_loop, args=(args,), daemon=True).start()
    print(f"[GUTTER] Preview: http://0.0.0.0:{args.port}/", flush=True)
    Server(("0.0.0.0", args.port), Handler).serve_forever()


if __name__ == "__main__":
    main()
