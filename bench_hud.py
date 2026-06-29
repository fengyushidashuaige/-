#!/usr/bin/env python3
"""
Bench HUD: blue-line preview (like blue_line_viewer) + vy/yaw + motor PWM.

  # 全通道预览（前进+横移+偏航），自己起飞悬停、手动切 GUIDED：
  python3 /home/bench_hud.py

  # 只测偏航：
  python3 /home/bench_hud.py --yaw-only

  # 地面台架自动 GUIDED + 解锁：
  python3 /home/bench_hud.py --auto

  Browser: http://192.168.1.243:8080/
"""
import argparse
import json
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer
from socketserver import ThreadingMixIn

import cv2
import numpy as np

import config
from mavlink_comm import MAVLinkComm
from pid import PID

PORT = 8080
BOUNDARY = b"--frame\r\n"
GUIDED = ("GUIDED", "GUIDED_NOGPS", "AUTO")
WIDTH = config.CAMERA_WIDTH
HEIGHT = config.CAMERA_HEIGHT
CX = WIDTH // 2
ROI_TOP = int(HEIGHT * (1 - config.ROI_BOTTOM_RATIO))
CAMERA = f"/dev/video{config.CAMERA_DEVICE}"

latest_jpg = None
lock = threading.Lock()
state = {
    "valid": False,
    "offset_cm": 0.0,
    "angle_deg": 0.0,
    "vx": 0.0,
    "vy": 0.0,
    "yaw": 0.0,
    "armed": False,
    "mode": "",
    "servos": None,
    "spread": 0,
    "status": "starting",
    "line_status": "NO BLUE",
    "fps": 0.0,
}
cmd = {"vx": 0.0, "vy": 0.0, "yaw": 0.0, "send": False}
yaw_only = False
bench_vx = 0.15
bench_vx_min = 0.05
bench_vy_max = 0.25


def apply_camera_tuning():
    subprocess.run(
        [
            "v4l2-ctl", "-d", CAMERA,
            "-c", "exposure_auto=1", "-c", "exposure_absolute=260",
            "-c", "brightness=18", "-c", "gain=145",
            "-c", "focus_auto=0", "-c", "focus_absolute=350",
        ],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
    )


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
    bx, by, bw, bh = cv2.boundingRect(best)
    x_coords, y_coords = [], []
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
        angle_deg = float(np.degrees(np.arctan(coeffs[0])))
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
        "bbox": (bx, by + ROI_TOP, bw, bh),
        "bottom_x": bottom_x,
        "offset_cm": float(offset_cm),
        "angle_deg": float(angle_deg),
    }


def vision_loop():
    global latest_jpg
    apply_camera_tuning()
    cap = cv2.VideoCapture(CAMERA, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    if not cap.isOpened():
        with lock:
            state["status"] = "camera fail"
        return

    pid_l = PID(config.LINE_KP, config.LINE_KI, config.LINE_KD,
                config.LINE_MAX_I, config.LINE_MAX_OUT)
    pid_y = PID(config.YAW_KP, config.YAW_KI, config.YAW_KD,
                config.YAW_MAX_I, config.YAW_MAX_OUT)
    filt = 0.0
    fps_n, fps_t, fps_v = 0, time.time(), 0.0
    last = time.time()

    while True:
        ok, frame = cap.read()
        if not ok:
            time.sleep(0.02)
            continue

        now = time.time()
        dt = now - last
        last = now
        fps_n += 1
        if now - fps_t >= 1.0:
            fps_v = fps_n / (now - fps_t)
            fps_n, fps_t = 0, now

        mask, det = detect_blue(frame)
        overlay = frame.copy()
        cv2.rectangle(overlay, (0, ROI_TOP), (WIDTH - 1, HEIGHT - 1), (60, 60, 60), 1)
        cv2.line(overlay, (CX, ROI_TOP), (CX, HEIGHT - 1), (0, 255, 0), 1)

        vx = vy = yaw = 0.0
        send = False
        line_status = "NO BLUE"
        valid = det is not None
        offset_cm = angle_deg = 0.0

        if valid:
            line_status = "BLUE OK"
            offset_cm = det["offset_cm"]
            angle_deg = det["angle_deg"]
            x, y, w, h = det["bbox"]
            cv2.rectangle(overlay, (x, y), (x + w, y + h), (0, 255, 255), 2)
            cv2.line(overlay, (det["bottom_x"], ROI_TOP), (det["bottom_x"], HEIGHT - 1), (0, 0, 255), 2)

            filt = config.OFFSET_FILTER_ALPHA * offset_cm + (1 - config.OFFSET_FILTER_ALPHA) * filt
            off = filt if abs(filt * config.PIXELS_PER_CM) >= config.OFFSET_DEADBAND_PX else 0.0
            if not yaw_only:
                vy = pid_l.update(off, dt)
                vy = max(-bench_vy_max, min(bench_vy_max, vy))
                max_off = max(abs(filt), 1.0)
                speed_factor = 1.0 - min(max_off / 50.0, 0.7)
                vx = bench_vx_min + (bench_vx - bench_vx_min) * speed_factor
                vx = max(bench_vx_min, min(bench_vx, vx))
            ang = angle_deg
            if abs(ang) < config.ANGLE_DEADBAND_DEG:
                ang = 0.0
            yaw = pid_y.update(-ang, dt)
            send = True

        with lock:
            cmd["vx"], cmd["vy"], cmd["yaw"], cmd["send"] = vx, vy, yaw, send
            s = dict(state)
            state.update({
                "valid": valid,
                "offset_cm": offset_cm,
                "angle_deg": angle_deg,
                "vx": vx,
                "vy": vy,
                "yaw": yaw,
                "line_status": line_status,
                "fps": fps_v,
            })

        cv2.putText(
            overlay,
            f"{line_status} off={offset_cm:+.1f}cm ang={angle_deg:+.1f}",
            (10, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.65,
            (0, 255, 255) if valid else (0, 0, 255), 2,
        )
        mode_tag = "YAW-ONLY" if yaw_only else "FULL"
        cv2.putText(
            overlay,
            f"{mode_tag} vx={vx:+.3f}(前+) vy={vy:+.3f}(右+) yaw={yaw:+.3f}(顺+) "
            f"spread={s.get('spread',0)} [{s.get('status','')}]",
            (10, 52), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (0, 220, 255), 1,
        )
        if s.get("servos"):
            cv2.putText(overlay, "PWM " + str(s["servos"]), (10, 74),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (180, 255, 180), 1)

        mask_small = cv2.resize(mask, (160, 120))
        overlay[HEIGHT - 120:HEIGHT, WIDTH - 160:WIDTH] = cv2.cvtColor(mask_small, cv2.COLOR_GRAY2BGR)

        small = cv2.resize(overlay, (480, 360))
        ok, jpg = cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, 55])
        if ok:
            with lock:
                latest_jpg = jpg.tobytes()


def fc_loop(auto):
    fc = None
    while fc is None:
        cand = MAVLinkComm()
        if cand.connect():
            fc = cand
            break
        cand.close()
        with lock:
            state["status"] = "fc retry..."
        time.sleep(2)

    if auto:
        with lock:
            state["status"] = "set guided"
        for name in ("GUIDED_NOGPS", "GUIDED"):
            for _ in range(8):
                fc.set_mode(name)
                time.sleep(0.4)
                if fc.mode.upper() in GUIDED:
                    break
        fc.bench_disable_auto_disarm(0)
        time.sleep(2)
        for _ in range(12):
            if fc.armed:
                break
            fc.arm()
            time.sleep(0.5)

    while True:
        with lock:
            c = dict(cmd)
        can = fc.armed and fc.mode.upper() in GUIDED
        if c["send"] and can:
            fc.send_velocity(c["vx"], c["vy"], 0.0, c["yaw"])
            st_txt = "SENDING"
        else:
            fc.send_velocity(0, 0, 0, 0)
            if not fc.armed:
                st_txt = "disarmed"
            elif fc.mode.upper() not in GUIDED:
                st_txt = "need guided"
            else:
                st_txt = "idle"

        servos = fc.get_servo_raw()
        spread = max(servos) - min(servos) if servos else 0
        with lock:
            state.update({
                "armed": fc.armed,
                "mode": fc.mode,
                "servos": servos,
                "spread": spread,
                "status": st_txt,
            })
        time.sleep(0.05)


class Server(ThreadingMixIn, HTTPServer):
    daemon_threads = True


class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path in ("/", "/index.html"):
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.end_headers()
            self.wfile.write(
                b"""<!doctype html><html><head><meta charset="utf-8">
<title>Bench HUD</title>
<style>body{margin:0;background:#111;color:#eee;font-family:sans-serif;text-align:center}
#h{font-size:15px;padding:8px;line-height:1.5}img{max-width:100vw;max-height:78vh}</style></head>
<body><div id="h">loading...</div><img src="/stream">
<script>setInterval(()=>fetch('/state').then(r=>r.json()).then(j=>{
document.getElementById('h').innerHTML=
'<b>'+(j.line_status||'')+'</b> &nbsp; off='+j.offset_cm?.toFixed(1)+'cm &nbsp; ang='+j.angle_deg?.toFixed(1)+'deg<br>'+
'<b>vx</b>='+j.vx?.toFixed(3)+' fwd &nbsp; vy='+j.vy?.toFixed(3)+' right &nbsp; yaw='+j.yaw?.toFixed(3)+' cw+ &nbsp; spread='+j.spread+
' &nbsp; armed='+j.armed+' mode='+j.mode+' &nbsp; ['+j.status+']';}),400);</script></body></html>"""
            )
            return
        if self.path == "/state":
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.end_headers()
            with lock:
                self.wfile.write(json.dumps(state).encode())
            return
        if self.path != "/stream":
            self.send_error(404)
            return
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.end_headers()
        while True:
            with lock:
                frame = latest_jpg
            if frame is None:
                time.sleep(0.05)
                continue
            try:
                self.wfile.write(BOUNDARY)
                self.wfile.write(b"Content-Type: image/jpeg\r\n")
                self.wfile.write(f"Content-Length: {len(frame)}\r\n\r\n".encode())
                self.wfile.write(frame)
                self.wfile.write(b"\r\n")
                time.sleep(0.08)
            except (BrokenPipeError, ConnectionResetError):
                break

    def log_message(self, fmt, *args):
        return


def main():
    global yaw_only, bench_vx, bench_vx_min, bench_vy_max
    p = argparse.ArgumentParser()
    p.add_argument("--auto", action="store_true", help="Auto GUIDED + arm (bench only)")
    p.add_argument("--yaw-only", action="store_true", help="Only yaw; vx=vy=0")
    p.add_argument("--vx", type=float, default=0.15, help="Max forward m/s (bench)")
    p.add_argument("--vx-min", type=float, default=0.05, help="Min forward when off-center")
    p.add_argument("--vy-max", type=float, default=0.25, help="Max lateral m/s (bench)")
    args = p.parse_args()
    yaw_only = args.yaw_only
    bench_vx = args.vx
    bench_vx_min = args.vx_min
    bench_vy_max = args.vy_max

    threading.Thread(target=vision_loop, daemon=True).start()
    threading.Thread(target=fc_loop, args=(args.auto,), daemon=True).start()
    print(
        f"Bench HUD: http://0.0.0.0:{PORT}/  auto={args.auto} yaw_only={yaw_only} "
        f"vx={bench_vx} vy_max={bench_vy_max}",
        flush=True,
    )
    Server(("0.0.0.0", PORT), Handler).serve_forever()


if __name__ == "__main__":
    main()
