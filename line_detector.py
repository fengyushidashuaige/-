# Blue tape line detector — HSV color mask + multi-segment projection fitting
# Detects blue tape on ground, returns offset from center and angle from vertical

import glob
import os
import subprocess
import threading
import cv2
import numpy as np
import time
import config


def _camera_node_name(path: str) -> str:
    name_path = f"/sys/class/video4linux/{os.path.basename(path)}/name"
    try:
        with open(name_path, "r", encoding="utf-8") as f:
            return f.read().strip()
    except OSError:
        return ""


def resolve_camera_device() -> int:
    """USB camera device number can change after reboot; auto-find UVC capture node."""
    env = os.getenv("CAMERA_DEVICE")
    if env is not None and env != "":
        return int(env)
    preferred = getattr(config, "CAMERA_DEVICE", 0)
    pref_path = f"/dev/video{preferred}"
    if os.path.exists(pref_path):
        name = _camera_node_name(pref_path)
        if "USB" in name or "12MP" in name or "uvc" in name.lower():
            return preferred
    candidates = []
    for path in glob.glob("/dev/video*"):
        base = os.path.basename(path)
        suffix = base.replace("video", "")
        if not suffix.isdigit():
            continue
        candidates.append((int(suffix), path))
    for _, path in sorted(candidates):
        base = os.path.basename(path)
        name = _camera_node_name(path)
        if not name or "rk_hdmirx" in name or "stream_" in name.lower():
            continue
        if "USB" in name or "12MP" in name:
            num = int(base.replace("video", ""))
            print(f"[LINE] Auto-selected camera {path} ({name})", flush=True)
            return num
    return preferred


def apply_camera_tuning(device: int = None, exposure: int = None, gain: int = None):
    dev = f"/dev/video{device if device is not None else config.CAMERA_DEVICE}"
    auto_exp = int(os.getenv("CAMERA_EXPOSURE_AUTO") or getattr(config, "CAMERA_EXPOSURE_AUTO", 0))
    exp = exposure if exposure is not None else getattr(config, "CAMERA_EXPOSURE", 60)
    gain_val = gain if gain is not None else getattr(config, "CAMERA_GAIN", 80)
    bright = getattr(config, "CAMERA_BRIGHTNESS", 12)
    focus = getattr(config, "CAMERA_FOCUS", 350)
    contrast = getattr(config, "CAMERA_CONTRAST", 2)
    backlight = max(36, int(getattr(config, "CAMERA_BACKLIGHT", 36)))
    gamma = getattr(config, "CAMERA_GAMMA", 100)

    controls = ["v4l2-ctl", "-d", dev]
    if auto_exp > 0:
        controls += ["-c", f"exposure_auto={auto_exp}"]
    else:
        controls += [
            "-c", "exposure_auto=1",
            "-c", f"exposure_absolute={exp}",
            "-c", f"gain={gain_val}",
            "-c", f"brightness={bright}",
            "-c", f"contrast={contrast}",
            "-c", f"backlight_compensation={backlight}",
            "-c", f"gamma={gamma}",
        ]
    controls += ["-c", "focus_auto=0", "-c", f"focus_absolute={focus}"]
    subprocess.run(controls, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def _frame_brightness(frame) -> float:
    h = frame.shape[0]
    y0 = int(h * (1 - getattr(config, "ROI_BOTTOM_RATIO", 0.55)))
    ground = frame[y0:, :]
    g_mean = float(ground.mean()) if ground.size else 0.0
    return max(g_mean, float(frame.mean()) * 0.92)


def _frame_clip_pct(frame, thresh: int = 248) -> float:
    if frame is None or frame.size == 0:
        return 0.0
    hot = (frame[:, :, 0] >= thresh) & (frame[:, :, 1] >= thresh) & (frame[:, :, 2] >= thresh)
    return float(hot.mean()) * 100.0


def _is_green_cast(frame) -> bool:
    b_ch = float(frame[:, :, 0].mean())
    g_ch = float(frame[:, :, 1].mean())
    r_ch = float(frame[:, :, 2].mean())
    if b_ch < 15 and r_ch < 15 and g_ch > 80:
        return True
    return g_ch > 1.75 * max(b_ch, r_ch, 1.0) and g_ch > 100


def bootstrap_exposure(device: int, cap) -> None:
    """After VideoCapture open: fix white/blown-out or green-cast preview."""
    if not getattr(config, "CAMERA_STARTUP_FIX", True):
        return
    if int(os.getenv("CAMERA_EXPOSURE_AUTO") or getattr(config, "CAMERA_EXPOSURE_AUTO", 0)) > 0:
        return

    exp = getattr(config, "CAMERA_EXPOSURE", 8)
    gain = getattr(config, "CAMERA_GAIN", 36)
    target = float(getattr(config, "CAMERA_TARGET_MEAN", 95))
    min_mean = float(getattr(config, "CAMERA_TUNE_MIN_MEAN", 55))
    max_mean = float(getattr(config, "CAMERA_TUNE_MAX_MEAN", 125))
    max_clip = float(getattr(config, "CAMERA_MAX_CLIP_PCT", 5.0))
    min_exp = int(getattr(config, "CAMERA_MIN_EXPOSURE", 8))
    for _ in range(20):
        cap.grab()
    frame = None
    for _ in range(5):
        ret, frame = cap.read()
        if ret and frame is not None:
            break
    if frame is None:
        return

    mean = _frame_brightness(frame)
    clip = _frame_clip_pct(frame)
    print(
        f"[LINE] Frame probe brightness={mean:.0f} clip={clip:.1f}% "
        f"exp={exp} gain={gain} "
        f"B={frame[:,:,0].mean():.0f} G={frame[:,:,1].mean():.0f} R={frame[:,:,2].mean():.0f}",
        flush=True,
    )
    if min_mean <= mean <= max_mean and clip <= max_clip and not _is_green_cast(frame):
        return

    if mean < min_mean and not _is_green_cast(frame):
        for gain_try in (80, 100, 120, 140, 160, 180):
            for exp_try in (8, 9, 10):
                apply_camera_tuning(device, exposure=exp_try, gain=gain_try)
                for _ in range(12):
                    cap.grab()
                ret, frame = cap.read()
                if not ret or frame is None or _is_green_cast(frame):
                    continue
                mean = _frame_brightness(frame)
                clip = _frame_clip_pct(frame)
                if mean >= min_mean * 0.8 and clip <= max_clip + 2:
                    config.CAMERA_EXPOSURE = exp_try
                    config.CAMERA_GAIN = gain_try
                    print(
                        f"[LINE] Exposure boost OK: exp={exp_try} gain={gain_try} "
                        f"mean={mean:.0f} clip={clip:.1f}%",
                        flush=True,
                    )
                    return

    # This UVC cam: exp<8 -> green cast; exp>10 -> quick blowout. Tune gain at exp=8.
    exp_list = []
    for e in (max(min_exp, 8), 9, 10):
        if e not in exp_list:
            exp_list.append(e)
    gain_list = []
    for g in (24, 32, 36, 48, 64, gain):
        if g not in gain_list:
            gain_list.append(g)

    best_exp, best_gain, best_mean, best_clip = exp, gain, mean, clip
    best_score = 1e9
    for exp_try in exp_list:
        for gain_try in gain_list:
            apply_camera_tuning(device, exposure=exp_try, gain=gain_try)
            for _ in range(6):
                cap.grab()
            ret, frame = cap.read()
            if not ret or frame is None:
                continue
            if _is_green_cast(frame):
                continue
            mean = _frame_brightness(frame)
            clip = _frame_clip_pct(frame)
            score = abs(mean - target) + max(0.0, clip - max_clip) * 8.0
            if mean > max_mean + 40 or clip > 25:
                continue
            if score < best_score:
                best_score = score
                best_exp, best_gain, best_mean, best_clip = exp_try, gain_try, mean, clip
            if min_mean <= mean <= max_mean and clip <= max_clip:
                config.CAMERA_EXPOSURE = exp_try
                config.CAMERA_GAIN = gain_try
                print(
                    f"[LINE] Exposure fix OK: exp={exp_try} gain={gain_try} "
                    f"mean={mean:.0f} clip={clip:.1f}% "
                    f"B={frame[:,:,0].mean():.0f} G={frame[:,:,1].mean():.0f} R={frame[:,:,2].mean():.0f}",
                    flush=True,
                )
                return

    config.CAMERA_EXPOSURE = best_exp
    config.CAMERA_GAIN = best_gain
    apply_camera_tuning(device, exposure=best_exp, gain=best_gain)
    for _ in range(12):
        cap.grab()
    if best_mean < 20 and getattr(config, "CAMERA_ALLOW_V4L2_AUTO", False):
        dev = f"/dev/video{device}"
        subprocess.run(
            ["v4l2-ctl", "-d", dev, "-c", "exposure_auto=3"],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        )
        for _ in range(15):
            cap.grab()
        ret, frame = cap.read()
        if ret and frame is not None:
            best_mean = _frame_brightness(frame)
            print(f"[LINE] Fallback v4l2 auto exposure, mean={best_mean:.0f}", flush=True)
    print(
        f"[LINE] Exposure best-effort: exp={best_exp} gain={best_gain} "
        f"mean={best_mean:.0f} clip={best_clip:.1f}%",
        flush=True,
    )


class LineDetector:
    def __init__(self, device: int = None, width: int = None, height: int = None,
                 fps: int = None):
        self.device = device if device is not None else resolve_camera_device()
        self.width = width if width is not None else config.CAMERA_WIDTH
        self.height = height if height is not None else config.CAMERA_HEIGHT
        self.fps = fps if fps is not None else config.CAMERA_FPS
        self.cap = None
        self.cx = self.width // 2
        self.roi_top = int(self.height * (1 - config.ROI_BOTTOM_RATIO))
        self._fps_counter = 0
        self._fps_timer = time.time()
        self._actual_fps = 0
        self._last_valid_state = None
        self._smooth_offset_cm = 0.0
        self._smooth_angle_deg = 0.0
        self._smooth_ready = False
        self._last_frame = None
        self._last_mask = None
        self._last_detection = None
        self._smooth_center_x = None
        self._frame_lock = threading.Lock()
        self._latest_frame = None
        self._capture_running = False
        self._capture_thread = None
        self._proc_fps_counter = 0
        self._proc_fps_timer = time.time()

    def _capture_loop(self):
        skip = max(int(getattr(config, "CAMERA_GRAB_SKIP", 0)), 0)
        while self._capture_running:
            if self.cap is None:
                time.sleep(0.005)
                continue
            try:
                for _ in range(skip):
                    self.cap.grab()
                ret, frame = self.cap.read()
                if ret and frame is not None:
                    with self._frame_lock:
                        self._latest_frame = frame
            except Exception as exc:
                print(f"[LINE] capture: {exc}", flush=True)
                time.sleep(0.01)

    def _build_blue_mask(self, frame):
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        lower = np.array([config.BLUE_H_LO, config.BLUE_S_LO, config.BLUE_V_LO])
        upper = np.array([config.BLUE_H_HI, config.BLUE_S_HI, config.BLUE_V_HI])
        mask = cv2.inRange(hsv, lower, upper)
        if getattr(config, "LINE_USE_WASHED_RANGE", True):
            wlo = np.array([
                config.BLUE_WASH_H_LO, config.BLUE_WASH_S_LO, config.BLUE_WASH_V_LO,
            ])
            whi = np.array([
                config.BLUE_WASH_H_HI, config.BLUE_WASH_S_HI, config.BLUE_WASH_V_HI,
            ])
            mask = cv2.bitwise_or(mask, cv2.inRange(hsv, wlo, whi))
        kernel = np.ones((3, 3), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel, iterations=1)
        close_n = int(getattr(config, "LINE_MORPH_CLOSE_ITER", 1))
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=close_n)
        dilate_n = int(getattr(config, "LINE_MORPH_DILATE", 0))
        if dilate_n > 0:
            mask = cv2.dilate(mask, None, iterations=dilate_n)
        return mask

    def _centerline_from_mask(self, roi_mask, bx, by, bw, bh):
        """Per-row left/right edge midpoints with width outlier rejection."""
        bottom_ratio = getattr(config, "LINE_CENTER_BOTTOM_RATIO", 0.55)
        y0 = by + int(bh * (1.0 - bottom_ratio))
        y1 = by + bh
        min_w = getattr(config, "LINE_EDGE_MIN_WIDTH_PX", 6)
        max_w = getattr(config, "LINE_EDGE_MAX_WIDTH_PX", 140)
        rows = []
        for y in range(y0, y1):
            row = roi_mask[y, bx:bx + bw]
            cols = np.where(row > 0)[0]
            if cols.size < min_w:
                continue
            width = int(cols[-1] - cols[0] + 1)
            if width < min_w or width > max_w:
                continue
            cx = (float(cols[0]) + float(cols[-1])) * 0.5 + bx
            rows.append((cx, float(y), width))
        if len(rows) < 3:
            return None

        widths = [r[2] for r in rows]
        med_w = float(np.median(widths))
        kept = [
            (cx, y) for cx, y, w in rows
            if med_w * 0.5 <= w <= med_w * 1.55
        ]
        if len(kept) < 3:
            kept = [(cx, y) for cx, y, _ in rows]

        xs = [p[0] for p in kept]
        ys = [p[1] for p in kept]
        y_cut = np.percentile(ys, 35)
        bottom_xs = [x for x, y in kept if y >= y_cut]
        center_x = float(np.median(bottom_xs)) if bottom_xs else float(np.median(xs))

        angle_deg = 0.0
        if len(kept) >= 4:
            ys_arr = np.array([p[1] for p in kept], dtype=np.float64)
            xs_arr = np.array([p[0] for p in kept], dtype=np.float64)
            c = np.polyfit(ys_arr, xs_arr, 1)
            angle_deg = float(np.degrees(np.arctan(c[0])))
        elif len(kept) >= 2:
            top_pt = min(kept, key=lambda p: p[1])
            bot_pt = max(kept, key=lambda p: p[1])
            dy = bot_pt[1] - top_pt[1]
            dx = bot_pt[0] - top_pt[0]
            if dy > 5.0:
                angle_deg = float(np.degrees(np.arctan2(dx, dy)))

        return center_x, angle_deg, xs, ys

    def _smooth_display_center(self, x: float) -> int:
        alpha = getattr(config, "LINE_DISPLAY_SMOOTH_ALPHA", 0.45)
        if self._smooth_center_x is None:
            self._smooth_center_x = x
        else:
            self._smooth_center_x = alpha * x + (1.0 - alpha) * self._smooth_center_x
        return int(round(self._smooth_center_x))

    def _smooth_line(self, offset_cm: float, angle_deg: float):
        alpha = getattr(config, "LINE_SMOOTH_ALPHA", 0.38)
        if not self._smooth_ready:
            self._smooth_offset_cm = offset_cm
            self._smooth_angle_deg = angle_deg
            self._smooth_ready = True
        else:
            self._smooth_offset_cm = alpha * offset_cm + (1 - alpha) * self._smooth_offset_cm
        smooth_ang = self._smooth_angle(angle_deg)
        return self._smooth_offset_cm, smooth_ang

    def _smooth_angle(self, angle_deg: float) -> float:
        alpha = getattr(config, "LINE_ANGLE_SMOOTH_ALPHA", 0.42)
        max_jump = getattr(config, "LINE_MAX_ANGLE_JUMP_DEG", 8.0)
        delta = angle_deg - self._smooth_angle_deg
        if delta > 180.0:
            delta -= 360.0
        elif delta < -180.0:
            delta += 360.0
        if abs(delta) > max_jump:
            angle_deg = self._smooth_angle_deg + max(-max_jump, min(max_jump, delta))
        self._smooth_angle_deg = alpha * angle_deg + (1 - alpha) * self._smooth_angle_deg
        return self._smooth_angle_deg

    def open(self) -> bool:
        dev_path = f"/dev/video{self.device}"
        apply_camera_tuning(self.device)
        self.cap = cv2.VideoCapture(dev_path, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            print(f"[LINE] Failed to open {dev_path}")
            return False

        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        self.cap.set(cv2.CAP_PROP_FPS, self.fps)
        buf = getattr(config, "CAMERA_BUFFER_SIZE", 1)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, buf)
        apply_camera_tuning(self.device)
        for _ in range(15):
            self.cap.grab()
        bootstrap_exposure(self.device, self.cap)

        actual_w = self.cap.get(cv2.CAP_PROP_FRAME_WIDTH)
        actual_h = self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT)
        actual_fps = self.cap.get(cv2.CAP_PROP_FPS)
        actual_fourcc = int(self.cap.get(cv2.CAP_PROP_FOURCC))
        fourcc_str = "".join(chr((actual_fourcc >> (8 * i)) & 0xFF) for i in range(4))
        print(f"[LINE] Camera opened: {actual_w}x{actual_h} {fourcc_str} @ {actual_fps}fps")
        self._capture_running = True
        self._capture_thread = threading.Thread(target=self._capture_loop, daemon=True)
        self._capture_thread.start()
        return True

    def _process_frame(self, frame, now: float) -> dict:
        """Run vision on one frame (ROI-only for speed)."""
        result = {
            "valid": False,
            "offset_px": 0,
            "offset_cm": 0.0,
            "angle_deg": 0.0,
            "line_width_px": 0,
            "timestamp": now,
        }
        self._last_frame = frame
        roi_bgr = frame[self.roi_top:, :]
        mask_roi = self._build_blue_mask(roi_bgr)
        full_mask = np.zeros((self.height, self.width), dtype=np.uint8)
        full_mask[self.roi_top:, :] = mask_roi
        self._last_mask = full_mask
        roi_mask = mask_roi

        contours, _ = cv2.findContours(roi_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        valid = [c for c in contours if cv2.contourArea(c) >= config.MIN_CONTOUR_AREA]
        if not valid:
            if self._last_valid_state is not None:
                age = now - self._last_valid_state["timestamp"]
                if age <= getattr(config, "LINE_HOLD_SEC", 0.0):
                    held = dict(self._last_valid_state)
                    held["timestamp"] = now
                    held["held"] = True
                    if "bbox" in held and "bottom_x" in held:
                        prev = self._last_detection or {}
                        self._last_detection = {
                            "bbox": held["bbox"],
                            "bottom_x": held["bottom_x"],
                            "center_x": held.get("bottom_x", held["bottom_x"]),
                            "line_pts": prev.get("line_pts", []),
                        }
                    return held
            self._last_detection = None
            return result

        best = max(valid, key=cv2.contourArea)
        bx, by, bw, bh = cv2.boundingRect(best)
        cl = self._centerline_from_mask(roi_mask, bx, by, bw, bh)
        xs, ys = [], []
        if cl is None:
            M = cv2.moments(best)
            if M["m00"] == 0:
                return result
            center_x = float(M["m10"] / M["m00"])
            rect = cv2.minAreaRect(best)
            rw, rh = rect[1]
            angle = rect[2]
            angle_deg = 90 + angle if rw > rh else -angle
            if angle_deg > 90:
                angle_deg -= 180
            elif angle_deg < -90:
                angle_deg += 180
        else:
            center_x, angle_deg, xs, ys = cl

        offset_px = int(round(center_x - self.cx))
        raw_offset_cm = offset_px / config.PIXELS_PER_CM if config.PIXELS_PER_CM > 0 else 0.0
        raw_angle = float(angle_deg)
        offset_cm, angle_deg = self._smooth_line(raw_offset_cm, angle_deg)
        offset_px = int(round(offset_cm * config.PIXELS_PER_CM))
        display_x = self._smooth_display_center(center_x)

        line_pts = [
            (int(round(x)), int(round(y + self.roi_top)))
            for x, y in zip(xs, ys)
        ]
        if not line_pts:
            y0 = by + self.roi_top
            y1 = y0 + max(bh - 1, 0)
            line_pts = [(display_x, y1), (display_x, y0)]
        det = {
            "bbox": (bx, by + self.roi_top, bw, bh),
            "bottom_x": display_x,
            "center_x": display_x,
            "line_pts": line_pts,
            "raw_center_x": float(center_x),
        }
        self._last_detection = det

        result.update({
            "valid": True,
            "offset_px": offset_px,
            "offset_cm": offset_cm,
            "raw_offset_cm": raw_offset_cm,
            "angle_deg": angle_deg,
            "raw_angle_deg": raw_angle,
            "line_width_px": int(np.sqrt(cv2.contourArea(best))),
            "held": False,
            "bottom_x": display_x,
            "bbox": det["bbox"],
        })
        self._last_valid_state = dict(result)
        return result

    def get_line_state(self) -> dict:
        now = time.time()
        empty = {
            "valid": False,
            "offset_px": 0,
            "offset_cm": 0.0,
            "angle_deg": 0.0,
            "line_width_px": 0,
            "timestamp": now,
        }
        if self.cap is None:
            return empty
        with self._frame_lock:
            if self._latest_frame is None:
                return empty
            frame = self._latest_frame.copy()
        result = self._process_frame(frame, now)
        self._proc_fps_counter += 1
        if now - self._proc_fps_timer >= 1.0:
            self._actual_fps = self._proc_fps_counter / (now - self._proc_fps_timer)
            self._proc_fps_counter = 0
            self._proc_fps_timer = now
        return result

    def get_last_frame(self):
        return self._last_frame

    def get_last_mask(self):
        return self._last_mask

    def get_last_detection(self):
        return self._last_detection

    def get_fps(self) -> float:
        return self._actual_fps

    def release(self):
        self._capture_running = False
        if self._capture_thread is not None:
            self._capture_thread.join(timeout=1.0)
            self._capture_thread = None
        if self.cap:
            self.cap.release()
            self.cap = None
