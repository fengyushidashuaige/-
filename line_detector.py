# Blue tape line detector — HSV color mask + multi-segment projection fitting
# Detects blue tape on ground, returns offset from center and angle from vertical

import glob
import os
import subprocess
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


def apply_camera_tuning(device: int = None):
    dev = f"/dev/video{device if device is not None else config.CAMERA_DEVICE}"
    exp = getattr(config, "CAMERA_EXPOSURE", 10)
    gain = getattr(config, "CAMERA_GAIN", 80)
    bright = getattr(config, "CAMERA_BRIGHTNESS", 18)
    focus = getattr(config, "CAMERA_FOCUS", 350)
    subprocess.run(
        [
            "v4l2-ctl", "-d", dev,
            "-c", "exposure_auto=1", "-c", f"exposure_absolute={exp}",
            "-c", f"brightness={bright}", "-c", f"gain={gain}",
            "-c", "focus_auto=0", "-c", f"focus_absolute={focus}",
        ],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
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

    def _smooth_line(self, offset_cm: float, angle_deg: float):
        alpha = getattr(config, "LINE_SMOOTH_ALPHA", 0.38)
        if not self._smooth_ready:
            self._smooth_offset_cm = offset_cm
            self._smooth_angle_deg = angle_deg
            self._smooth_ready = True
        else:
            self._smooth_offset_cm = alpha * offset_cm + (1 - alpha) * self._smooth_offset_cm
            self._smooth_angle_deg = alpha * angle_deg + (1 - alpha) * self._smooth_angle_deg
        return self._smooth_offset_cm, self._smooth_angle_deg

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
        # Drop stale frames buffered during startup.
        for _ in range(4):
            self.cap.grab()

        actual_w = self.cap.get(cv2.CAP_PROP_FRAME_WIDTH)
        actual_h = self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT)
        actual_fps = self.cap.get(cv2.CAP_PROP_FPS)
        actual_fourcc = int(self.cap.get(cv2.CAP_PROP_FOURCC))
        fourcc_str = "".join(chr((actual_fourcc >> (8 * i)) & 0xFF) for i in range(4))
        print(f"[LINE] Camera opened: {actual_w}x{actual_h} {fourcc_str} @ {actual_fps}fps")
        return True

    def get_line_state(self) -> dict:
        now = time.time()
        result = {
            "valid": False,
            "offset_px": 0,
            "offset_cm": 0.0,
            "angle_deg": 0.0,
            "line_width_px": 0,
            "timestamp": now,
        }

        if self.cap is None:
            return result

        ret, frame = self.cap.read()
        if not ret:
            return result

        self._last_frame = frame

        self._fps_counter += 1
        now = time.time()
        if now - self._fps_timer >= 1.0:
            self._actual_fps = self._fps_counter
            self._fps_counter = 0
            self._fps_timer = now

        # HSV blue color mask
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        lower = np.array([config.BLUE_H_LO, config.BLUE_S_LO, config.BLUE_V_LO])
        upper = np.array([config.BLUE_H_HI, config.BLUE_S_HI, config.BLUE_V_HI])
        mask = cv2.inRange(hsv, lower, upper)

        # Close small gaps from exposure/compression flicker, then preserve thin tape.
        kernel = np.ones((3, 3), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=2)
        mask = cv2.dilate(mask, None, iterations=1)
        self._last_mask = mask
        roi_mask = mask[self.roi_top:, :]

        # Find blue regions in the ground-facing lower part of the frame.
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
                        self._last_detection = {
                            "bbox": held["bbox"],
                            "bottom_x": held["bottom_x"],
                        }
                    return held
            self._last_detection = None
            return result

        # Take largest blue region
        best = max(valid, key=cv2.contourArea)

        # Multi-segment projection fitting for angle
        num_segments = 8
        x_coords, y_coords = [], []
        bx, by, bw, bh = cv2.boundingRect(best)
        seg_h = max(bh // num_segments, 1)

        for s in range(num_segments):
            y0 = by + s * seg_h
            y1 = y0 + seg_h
            seg_mask = roi_mask[y0:y1, bx:bx + bw]
            if seg_mask.size == 0:
                continue
            # Column projection: weighted center of blue pixels in this row band
            col_sums = seg_mask.sum(axis=0)
            if col_sums.sum() == 0:
                continue
            cols = np.arange(col_sums.shape[0])
            cx_seg = np.average(cols, weights=col_sums) + bx
            cy_seg = (y0 + y1) / 2.0
            x_coords.append(cx_seg)
            y_coords.append(cy_seg)

        if len(x_coords) < 3:
            # Fallback: use contour moments
            M = cv2.moments(best)
            if M["m00"] == 0:
                return result
            cx_roi = int(M["m10"] / M["m00"])
            offset_px = cx_roi - self.cx
            offset_cm = offset_px / config.PIXELS_PER_CM if config.PIXELS_PER_CM > 0 else 0.0
            rect = cv2.minAreaRect(best)
            rw, rh = rect[1]
            angle = rect[2]
            if rw > rh:
                angle_deg = 90 + angle
            else:
                angle_deg = -angle
            if angle_deg > 90:
                angle_deg -= 180
            elif angle_deg < -90:
                angle_deg += 180
            offset_cm, angle_deg = self._smooth_line(offset_cm, angle_deg)
            offset_px = int(round(offset_cm * config.PIXELS_PER_CM))
            det = {
                "bbox": (bx, by + self.roi_top, bw, bh),
                "bottom_x": cx_roi,
            }
            self._last_detection = det
            result.update({
                "valid": True,
                "offset_px": offset_px,
                "offset_cm": offset_cm,
                "angle_deg": angle_deg,
                "line_width_px": int(np.sqrt(cv2.contourArea(best))),
                "held": False,
                "bottom_x": cx_roi,
                "bbox": det["bbox"],
            })
            self._last_valid_state = dict(result)
            return result

        # Polyfit: line from image y-coordinates (y increases downward)
        # Fit x as function of y: x = a*y + b
        # angle from vertical = arctan(a) in degrees (a = dx/dy)
        coeffs = np.polyfit(y_coords, x_coords, 1)
        slope = coeffs[0]  # dx/dy
        angle_deg = np.arctan(slope) * 180.0 / np.pi
        if angle_deg > 45:
            angle_deg -= 90
        elif angle_deg < -45:
            angle_deg += 90

        # Offset: x position of bottom-most segment center
        bottom_cx = x_coords[-1]
        offset_px = int(bottom_cx - self.cx)
        offset_cm = offset_px / config.PIXELS_PER_CM if config.PIXELS_PER_CM > 0 else 0.0
        offset_cm, angle_deg = self._smooth_line(offset_cm, angle_deg)
        offset_px = int(round(offset_cm * config.PIXELS_PER_CM))
        bottom_x = int(bottom_cx)
        det = {
            "bbox": (bx, by + self.roi_top, bw, bh),
            "bottom_x": bottom_x,
        }
        self._last_detection = det

        result.update({
            "valid": True,
            "offset_px": offset_px,
            "offset_cm": offset_cm,
            "angle_deg": angle_deg,
            "line_width_px": int(np.sqrt(cv2.contourArea(best))),
            "held": False,
            "bottom_x": bottom_x,
            "bbox": det["bbox"],
        })
        self._last_valid_state = dict(result)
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
        if self.cap:
            self.cap.release()
            self.cap = None
