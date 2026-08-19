#!/usr/bin/env python3
"""Gutter detector for the forward-down camera.

This detector is intended for the early aluminium-channel test rig. It does
not require a trained model: it finds the two long gutter edges using Canny
edges + Hough line segments, fits a centerline, and returns offset/angle.
"""

import glob
import os
import subprocess
import sys
import time
from dataclasses import dataclass

import cv2
import numpy as np

import config


def _overlay_put_text(overlay, text, org, scale, color, thickness=2):
    if overlay is None or not getattr(config, "GUTTER_OVERLAY_TEXT", True):
        return
    cv2.putText(overlay, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, color, thickness)


def _camera_node_name(path: str) -> str:
    name_path = f"/sys/class/video4linux/{os.path.basename(path)}/name"
    try:
        with open(name_path, "r", encoding="utf-8") as f:
            return f.read().strip()
    except OSError:
        return ""


def resolve_camera_device() -> int:
    env = os.getenv("CAMERA_DEVICE")
    if env not in (None, ""):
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
        if "USB" in name or "12MP" in name or "uvc" in name.lower():
            num = int(base.replace("video", ""))
            print(f"[GUTTER] Auto-selected camera {path} ({name})", flush=True)
            return num

    return preferred


def apply_camera_tuning(device: int, exposure: int = None) -> None:
    dev = f"/dev/video{device}"
    auto_exp = int(os.getenv("CAMERA_EXPOSURE_AUTO") or getattr(config, "CAMERA_EXPOSURE_AUTO", 0))
    exp = exposure if exposure is not None else getattr(config, "CAMERA_EXPOSURE", 10)
    gain = getattr(config, "CAMERA_GAIN", 80)
    bright = getattr(config, "CAMERA_BRIGHTNESS", 18)
    focus = getattr(config, "CAMERA_FOCUS", 350)
    contrast = getattr(config, "CAMERA_CONTRAST", 2)
    backlight = getattr(config, "CAMERA_BACKLIGHT", 86)
    gamma = getattr(config, "CAMERA_GAMMA", 100)

    controls = ["v4l2-ctl", "-d", dev]
    if auto_exp > 0:
        controls += ["-c", f"exposure_auto={auto_exp}"]
    else:
        controls += [
            "-c", "exposure_auto=1",
            "-c", f"exposure_absolute={exp}",
            "-c", f"gain={gain}",
            "-c", f"brightness={bright}",
            "-c", f"contrast={contrast}",
            "-c", f"backlight_compensation={backlight}",
            "-c", f"gamma={gamma}",
        ]
    controls += [
        "-c", "focus_auto=0",
        "-c", f"focus_absolute={focus}",
    ]
    subprocess.run(controls, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def _frame_brightness(frame) -> float:
    """Scene brightness for auto-tune (ground ROI + full frame fallback)."""
    h = frame.shape[0]
    y0 = int(h * getattr(config, "GUTTER_ROI_TOP_RATIO", 0.25))
    ground = frame[y0:, :]
    g_mean = float(ground.mean()) if ground.size else 0.0
    f_mean = float(frame.mean())
    return max(g_mean, f_mean * 0.92)


def _frame_ground_mean(frame) -> float:
    return _frame_brightness(frame)


def _frame_clip_pct(frame, thresh: int = 248) -> float:
    """Fraction of pixels blown out (0–100)."""
    if frame is None or frame.size == 0:
        return 0.0
    hot = (frame[:, :, 0] >= thresh) & (frame[:, :, 1] >= thresh) & (frame[:, :, 2] >= thresh)
    return float(hot.mean()) * 100.0


def _snap_scene(device: int, exposure_auto: int = 0, exp: int = 80, gain: int = 100):
    """One-shot brightness + highlight clip after applying camera controls."""
    dev = f"/dev/video{device}"
    controls = ["v4l2-ctl", "-d", dev, "-c", f"exposure_auto={exposure_auto}"]
    if exposure_auto <= 0:
        controls += [
            "-c", f"exposure_absolute={exp}",
            "-c", f"gain={gain}",
            "-c", f"brightness={getattr(config, 'CAMERA_BRIGHTNESS', 18)}",
            "-c", f"contrast={getattr(config, 'CAMERA_CONTRAST', 2)}",
            "-c", f"backlight_compensation={getattr(config, 'CAMERA_BACKLIGHT', 50)}",
            "-c", f"gamma={getattr(config, 'CAMERA_GAMMA', 100)}",
        ]
    controls += [
        "-c", "focus_auto=0",
        "-c", f"focus_absolute={getattr(config, 'CAMERA_FOCUS', 350)}",
    ]
    subprocess.run(controls, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
    if not cap.isOpened():
        return 0.0, 100.0
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, getattr(config, "CAMERA_WIDTH", 640))
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, getattr(config, "CAMERA_HEIGHT", 480))
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    for _ in range(12):
        cap.grab()
    ret, frame = cap.read()
    cap.release()
    if not ret or frame is None:
        return 0.0, 100.0
    return _frame_brightness(frame), _frame_clip_pct(frame)


def _snap_brightness(device: int, exposure_auto: int = 0, exp: int = 80, gain: int = 100) -> float:
    mean, _clip = _snap_scene(device, exposure_auto, exp, gain)
    return mean


def _snap_ground_mean(device: int, exp: int, gain: int) -> float:
    return _snap_brightness(device, exposure_auto=1, exp=exp, gain=gain)


def _tune_score(mean: float, target: float, lo: float, hi: float, max_mean: float, clip_pct: float = 0.0) -> float:
    if mean < 5 or mean >= max_mean:
        return 1e9
    score = 0.0
    if mean < lo:
        score += (lo - mean) * 2.5 + abs(mean - target)
    elif mean > hi:
        score += (mean - hi) * 2.5 + abs(mean - target)
    else:
        score += abs(mean - target)
    if clip_pct > 2.0:
        score += (clip_pct - 2.0) * 12.0
    return score


def auto_tune_exposure(device: int, cap=None) -> None:
    """Universal scene auto-tune — indoor/outdoor, manual exp/gain or V4L2 auto."""
    if os.getenv("CAMERA_EXPOSURE") not in (None, ""):
        return
    if int(os.getenv("CAMERA_EXPOSURE_AUTO", "0")) > 0:
        return
    if not getattr(config, "CAMERA_AUTO_TUNE", True):
        return

    target = float(getattr(config, "CAMERA_TARGET_MEAN", 100))
    lo = float(getattr(config, "CAMERA_TUNE_MEAN_LO", 70))
    hi = float(getattr(config, "CAMERA_TUNE_MEAN_HI", 130))
    max_mean = float(getattr(config, "CAMERA_TUNE_MAX_MEAN", 175))

    probe = _snap_brightness(device, exposure_auto=1, exp=80, gain=100)
    if probe < 25:
        exp_samples = [120, 156, 200, 260, 100, 80, 60]
        gain_samples = [100, 120, 140]
    elif probe > 160:
        exp_samples = [40, 20, 12, 8, 6, 5, 3, 60]
        gain_samples = [80, 64, 48]
    else:
        exp_samples = [60, 80, 100, 130, 40, 20, 12, 8, 5, 156]
        gain_samples = [80, 100, 120]

    best_exp = 80
    best_gain = 100
    best_mean = probe
    best_clip = 0.0
    best_score = _tune_score(probe, target, lo, hi, max_mean)

    for gain in gain_samples:
        for exp in exp_samples:
            mean, clip = _snap_scene(device, exposure_auto=1, exp=exp, gain=gain)
            if mean < 15:
                continue
            score = _tune_score(mean, target, lo, hi, max_mean, clip)
            if score < best_score:
                best_score = score
                best_exp = exp
                best_gain = gain
                best_mean = mean
                best_clip = clip
            if lo <= mean <= hi and clip <= 2.0:
                break
        if lo <= best_mean <= hi and best_clip <= 2.0:
            break

    auto_mean, auto_clip = _snap_scene(device, exposure_auto=3)
    auto_score = _tune_score(auto_mean, target, lo, hi, max_mean, auto_clip)
    allow_auto = getattr(config, "CAMERA_ALLOW_V4L2_AUTO", False)
    use_auto = allow_auto and auto_score < best_score and auto_mean >= 20 and auto_clip <= 3.0

    if use_auto:
        config.CAMERA_EXPOSURE_AUTO = 3
        apply_camera_tuning(device)
        scene = "auto-v4l2"
        print(
            f"[GUTTER] Scene tune ({scene}): v4l2_auto mean={auto_mean:.0f} "
            f"(target {target:.0f}, band {lo:.0f}-{hi:.0f})",
            flush=True,
        )
    else:
        if best_mean < lo:
            for exp, gain in ((260, 140), (200, 130), (156, 120), (130, 110)):
                mean, clip = _snap_scene(device, exposure_auto=1, exp=exp, gain=gain)
                if mean >= lo * 0.65:
                    best_exp, best_gain, best_mean, best_clip = exp, gain, mean, clip
                    break
        if best_exp <= 20 and best_mean < lo:
            best_exp, best_gain = 156, 120
            best_mean, best_clip = _snap_scene(device, exposure_auto=1, exp=best_exp, gain=best_gain)
        config.CAMERA_EXPOSURE_AUTO = 0
        config.CAMERA_EXPOSURE = best_exp
        config.CAMERA_GAIN = best_gain
        apply_camera_tuning(device, exposure=best_exp)
        scene = "outdoor" if best_exp <= 15 and best_mean >= lo else (
            "indoor" if best_exp >= 80 else "mixed")
        print(
            f"[GUTTER] Scene tune ({scene}): exp={best_exp} gain={best_gain} mean={best_mean:.0f} "
            f"clip={best_clip:.1f}% (target {target:.0f}, band {lo:.0f}-{hi:.0f})",
            flush=True,
        )


@dataclass
class FittedLine:
    slope: float
    intercept: float
    length: float
    points: np.ndarray

    def x_at(self, y: float) -> float:
        return self.slope * y + self.intercept


class GutterDetector:
    def __init__(self, device: int = None, width: int = None, height: int = None, fps: int = None):
        self.device = device if device is not None else resolve_camera_device()
        self.width = width if width is not None else config.CAMERA_WIDTH
        self.height = height if height is not None else config.CAMERA_HEIGHT
        self.fps = fps if fps is not None else config.CAMERA_FPS
        self.cap = None
        self.cx = self.width // 2
        self.roi_top = int(self.height * getattr(config, "GUTTER_ROI_TOP_RATIO", 0.28))
        self.roi_bottom = int(self.height * getattr(config, "GUTTER_ROI_BOTTOM_RATIO", 0.98))
        self.roi_left = int(self.width * getattr(config, "GUTTER_ROI_LEFT_RATIO", 0.0))
        self.roi_right = int(self.width * getattr(config, "GUTTER_ROI_RIGHT_RATIO", 1.0))
        self._last_frame = None
        self._last_edges = None
        self._last_mask = None
        self._last_overlay = None
        self._last_state = None
        self._smooth_ready = False
        self._smooth_offset_px = 0.0
        self._smooth_angle_deg = 0.0
        self._track_ready = False
        self._track_center_px = 0.0
        self._track_width_px = 0.0
        self._miss_count = 0
        self._last_valid_state = None
        self._last_valid_overlay = None
        self._last_valid_overlay_geom = None   # drawing cache for live-frame HOLD overlay
        self._invalid_streak = 0
        self._last_valid_time = 0.0
        self._blue_track_width_px = 0.0
        self._blue_last_pair_center = None
        self._lock_left_cx = None
        self._lock_right_cx = None
        self._lock_miss = 0
        self._white_track_ready = False
        self._white_center_px = 0.0
        self._white_width_px = 0.0
        self._white_angle_deg = 0.0
        self._white_miss = 0
        self._white_off_ready = False
        self._white_hold_streak = 0
        self._white_lock_streak = 0
        self._white_pending = None
        self._white_last_u = 0.0
        self._seg_infer = None
        self._seg_center_px = 0.0
        self._seg_width_px = 0.0
        self._seg_angle_deg = 0.0
        self._seg_off_ready = False
        self._seg_miss = 0
        self._overlay_line_smooth = {}
        self._fps_counter = 0
        self._fps_timer = time.time()
        self._actual_fps = 0.0
        clip = getattr(config, "GUTTER_BLUE_CLAHE_CLIP", 2.0)
        self._clahe = cv2.createCLAHE(clipLimit=clip, tileGridSize=(8, 8))
        self._detect_counter = 0
        self._cached_state = None
        self._detect_generation = 0
        self._exp_guard_count = 0
        self._exp_guard_out = 0    # consecutive frames brightness out of target band

    def _auto_exp_guard(self, frame):
        """Runtime exposure guard: drift correction without reopening camera."""
        if int(getattr(config, "CAMERA_EXPOSURE_AUTO", 0)) > 0:
            return  # V4L2 auto-exp is active, skip
        if not getattr(config, "CAMERA_AUTO_TUNE", True):
            return

        self._exp_guard_count += 1
        if self._exp_guard_count % 30 != 0:
            return  # check every ~1s at 30fps

        mean = _frame_brightness(frame)
        lo = float(getattr(config, "CAMERA_TUNE_MEAN_LO", 70))
        hi = float(getattr(config, "CAMERA_TUNE_MEAN_HI", 130))
        target = float(getattr(config, "CAMERA_TARGET_MEAN", 90))

        if lo <= mean <= hi:
            self._exp_guard_out = 0
            return

        self._exp_guard_out += 1
        if self._exp_guard_out < 4:  # ~4s out of band before adjusting
            return

        self._exp_guard_out = 0
        cur_exp = int(getattr(config, "CAMERA_EXPOSURE", 80))
        cur_gain = int(getattr(config, "CAMERA_GAIN", 100))

        if mean < lo:
            new_exp = min(cur_exp + 25, 300)
            new_gain = cur_gain
            if new_exp <= cur_exp:
                new_gain = min(cur_gain + 20, 150)
        else:  # mean > hi
            new_exp = max(cur_exp - 25, 3)
            new_gain = cur_gain
            if new_exp >= cur_exp:
                new_gain = max(cur_gain - 20, 32)

        if new_exp != cur_exp or new_gain != cur_gain:
            apply_camera_tuning(self.device, exposure=new_exp)
            config.CAMERA_EXPOSURE = new_exp
            config.CAMERA_GAIN = new_gain
            print(
                f"[GUTTER] Auto exp adjust: mean={mean:.0f} "
                f"exp {cur_exp}->{new_exp} gain {cur_gain}->{new_gain}",
                flush=True,
            )

    def open(self) -> bool:
        dev_path = f"/dev/video{self.device}"
        if getattr(config, "CAMERA_AUTO_TUNE", True):
            auto_tune_exposure(self.device)
        apply_camera_tuning(self.device)
        self.cap = cv2.VideoCapture(dev_path, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            print(f"[GUTTER] Failed to open {dev_path}", flush=True)
            return False

        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        self.cap.set(cv2.CAP_PROP_FPS, self.fps)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, getattr(config, "CAMERA_BUFFER_SIZE", 1))
        for _ in range(4):
            self.cap.grab()
        # OpenCV open/negotiate can reset V4L2 controls — re-apply after stream starts.
        apply_camera_tuning(self.device)

        actual_w = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        actual_h = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        actual_fps = self.cap.get(cv2.CAP_PROP_FPS)
        print(f"[GUTTER] Camera opened: /dev/video{self.device} {actual_w}x{actual_h}@{actual_fps:.1f}", flush=True)
        if getattr(config, "CAMERA_AUTO_TUNE", True):
            ret, probe = self.cap.read()
            if ret and probe is not None:
                probe_mean = _frame_brightness(probe)
                hi = float(getattr(config, "CAMERA_TUNE_MEAN_HI", 130))
                clip0 = _frame_clip_pct(probe)
                print(
                    f"[GUTTER] Frame probe brightness={probe_mean:.0f} clip={clip0:.1f}% "
                    f"(target {getattr(config, 'CAMERA_TARGET_MEAN', 90)})",
                    flush=True,
                )
                if probe_mean < 55 and int(getattr(config, "CAMERA_EXPOSURE_AUTO", 0)) == 0:
                    for exp, gain in ((260, 140), (200, 130), (156, 120), (130, 100), (100, 90), (80, 80)):
                        apply_camera_tuning(self.device, exposure=exp)
                        config.CAMERA_EXPOSURE = exp
                        config.CAMERA_GAIN = gain
                        for _ in range(8):
                            self.cap.grab()
                        ok, probe2 = self.cap.read()
                        if not ok or probe2 is None:
                            continue
                        b2 = _frame_brightness(probe2)
                        c2 = _frame_clip_pct(probe2)
                        print(
                            f"[GUTTER] Brightness boost try exp={exp} gain={gain} -> {b2:.0f} clip={c2:.1f}%",
                            flush=True,
                        )
                        if b2 >= 50 and c2 <= 6.0:
                            probe_mean = b2
                            break
                        if b2 > probe_mean:
                            probe_mean = b2
                elif (clip0 > 4.0 or probe_mean > hi) and int(getattr(config, "CAMERA_EXPOSURE_AUTO", 0)) == 0:
                    exp0 = int(getattr(config, "CAMERA_EXPOSURE", 80))
                    gain0 = int(getattr(config, "CAMERA_GAIN", 100))
                    for exp, gain in (
                        (max(exp0 - 40, 20), max(gain0 - 20, 48)),
                        (max(exp0 - 60, 12), max(gain0 - 32, 40)),
                        (max(exp0 - 20, 30), max(gain0 - 10, 56)),
                    ):
                        apply_camera_tuning(self.device, exposure=exp)
                        config.CAMERA_EXPOSURE = exp
                        config.CAMERA_GAIN = gain
                        for _ in range(6):
                            self.cap.grab()
                        ok, probe2 = self.cap.read()
                        if not ok or probe2 is None:
                            continue
                        c2 = _frame_clip_pct(probe2)
                        b2 = _frame_brightness(probe2)
                        print(
                            f"[GUTTER] Highlight trim exp={exp} gain={gain} -> {b2:.0f} clip={c2:.1f}%",
                            flush=True,
                        )
                        if c2 <= 4.0 and b2 <= hi + 10:
                            break
        return True

    def _smooth(self, offset_px: float, angle_deg: float):
        alpha = getattr(config, "GUTTER_SMOOTH_ALPHA", 0.45)
        if not self._smooth_ready:
            self._smooth_offset_px = offset_px
            self._smooth_angle_deg = angle_deg
            self._smooth_ready = True
        else:
            target_off = alpha * offset_px + (1.0 - alpha) * self._smooth_offset_px
            delta = target_off - self._smooth_offset_px
            max_jump = getattr(config, "GUTTER_MAX_OFFSET_JUMP_PX", 16)
            if abs(delta) > max_jump:
                target_off = self._smooth_offset_px + max_jump * (1.0 if delta > 0 else -1.0)
            self._smooth_offset_px = target_off

            target_ang = alpha * angle_deg + (1.0 - alpha) * self._smooth_angle_deg
            d_ang = target_ang - self._smooth_angle_deg
            max_ang = getattr(config, "GUTTER_MAX_ANGLE_JUMP_DEG", 6.0)
            if abs(d_ang) > max_ang:
                self._smooth_angle_deg += max_ang * (1.0 if d_ang > 0 else -1.0)
            else:
                self._smooth_angle_deg = target_ang
        return self._smooth_offset_px, self._smooth_angle_deg

    def _smooth_overlay_line(self, key: str, value: float) -> float:
        alpha = getattr(config, "GUTTER_OVERLAY_LINE_ALPHA", 0.20)
        if key not in self._overlay_line_smooth:
            self._overlay_line_smooth[key] = float(value)
        else:
            prev = self._overlay_line_smooth[key]
            self._overlay_line_smooth[key] = alpha * float(value) + (1.0 - alpha) * prev
        return self._overlay_line_smooth[key]

    def _reset_overlay_line_smooth(self):
        self._overlay_line_smooth = {}

    def _draw_cached_geom(self, overlay):
        """Draw remembered gutter lines from last valid detection onto a live frame."""
        g = self._last_valid_overlay_geom
        if g is None or overlay is None:
            return
        if g["tag"] not in ("SINGLE", "BLOB"):
            cv2.line(overlay, (int(g["lx_top"]) + g["roi_left"], g["y_top"] + g["roi_top"]),
                     (int(g["lx_bottom"]) + g["roi_left"], g["y_bottom"] + g["roi_top"]), (0, 255, 255), 3)
            cv2.line(overlay, (int(g["rx_top"]) + g["roi_left"], g["y_top"] + g["roi_top"]),
                     (int(g["rx_bottom"]) + g["roi_left"], g["y_bottom"] + g["roi_top"]), (0, 255, 255), 3)
        cv2.line(overlay, (int(g["center_top"]) + g["roi_left"], g["y_top"] + g["roi_top"]),
                 (int(g["center_bottom"]) + g["roi_left"], g["y_bottom"] + g["roi_top"]), (0, 0, 255), 3)
        cv2.line(overlay, (g["cx"], self.roi_top), (g["cx"], self.roi_bottom), (0, 255, 0), 2)
        cv2.circle(overlay, (g["cb_x"], g["cb_y"]), 7, (0, 0, 255), -1)
        cv2.circle(overlay, (g["cx"], g["cb_y"]), 9, (0, 255, 0), 2)

    @staticmethod
    def _marker_cx_at(marker: dict, y: float) -> float:
        return float(marker["slope"]) * float(y) + float(marker["intercept"])

    def _match_locked_pair(self, markers, y_eval: float):
        if self._lock_left_cx is None or self._lock_right_cx is None or len(markers) < 2:
            return None
        best = None
        best_cost = None
        for i, a in enumerate(markers):
            ax = self._marker_cx_at(a, y_eval)
            for b in markers[i + 1:]:
                bx = self._marker_cx_at(b, y_eval)
                left, right = (a, b) if ax < bx else (b, a)
                lx = self._marker_cx_at(left, y_eval)
                rx = self._marker_cx_at(right, y_eval)
                cost = abs(lx - self._lock_left_cx) + abs(rx - self._lock_right_cx)
                if best_cost is None or cost < best_cost:
                    best_cost = cost
                    best = (left, right)
        if best is None:
            return None
        max_cost = getattr(config, "GUTTER_BLUE_MAX_PAIR_SEP_PX", 580) * 0.35
        if best_cost > max_cost:
            self._lock_miss += 1
            return None
        left, right = best
        lx = self._marker_cx_at(left, y_eval)
        rx = self._marker_cx_at(right, y_eval)
        alpha = 0.25
        self._lock_left_cx = alpha * lx + (1.0 - alpha) * self._lock_left_cx
        self._lock_right_cx = alpha * rx + (1.0 - alpha) * self._lock_right_cx
        self._lock_miss = 0
        return left, right

    def _select_outer_pair(self, markers, y_eval: float, min_sep: float, max_sep: float):
        """Pick leftmost/rightmost tape centroids — stable like single-line + width."""
        if len(markers) < 2:
            return None
        xs = [(self._marker_cx_at(m, y_eval), m) for m in markers]
        xs.sort(key=lambda t: t[0])
        lx, left = xs[0]
        rx, right = xs[-1]
        sep = rx - lx
        if sep < min_sep or sep > max_sep:
            return None
        self._lock_left_cx = lx
        self._lock_right_cx = rx
        self._lock_miss = 0
        return left, right

    def _simple_pair_geometry(self, left, right, roi_h: int):
        """Centerline from DIRECT measurements — same method as single-line, just two tapes."""
        lxc = left.get("x_coords", [])
        rxc = right.get("x_coords", [])
        lyc = left.get("y_coords", [])
        ryc = right.get("y_coords", [])
        if len(lxc) < 2 or len(rxc) < 2:
            # Fallback to fitted-line method
            y_eval = int(roi_h * getattr(config, "GUTTER_BLUE_EVAL_BOTTOM_RATIO", 0.96))
            lcx = self._marker_cx_at(left, y_eval)
            rcx = self._marker_cx_at(right, y_eval)
            if lcx > rcx:
                left, right = right, left
                lcx, rcx = rcx, lcx
            center_bottom = 0.5 * (lcx + rcx)
            gutter_width = max(rcx - lcx, 12.0)
            avg_slope = 0.5 * (float(left["slope"]) + float(right["slope"]))
            y_top = max(int(left["y_top"]), int(right["y_top"]))
            y_bottom = min(y_eval, int(max(left["y_bottom"], right["y_bottom"])))
            span = max(y_bottom - y_top, 16)
            center_top = center_bottom - avg_slope * span
            angle_deg = float(np.degrees(np.arctan2(center_bottom - center_top, span)))
            half = gutter_width * 0.5
            return {
                "y_top": y_top, "y_bottom": y_bottom,
                "center_top": center_top, "center_bottom": center_bottom,
                "gutter_width": int(round(gutter_width)),
                "lx_top": center_top - half, "lx_bottom": center_bottom - half,
                "rx_top": center_top + half, "rx_bottom": center_bottom + half,
                "short": True, "angle_deg": angle_deg, "simple": True,
            }

        # --- Direct measurement (same principle as single-line) ---
        # Bottom: use each marker's bottom-most measured point
        l_bot, r_bot = lxc[-1], rxc[-1]
        l_bot_y, r_bot_y = lyc[-1], ryc[-1]
        # Top: use each marker's top-most measured point
        l_top, r_top = lxc[0], rxc[0]
        l_top_y, r_top_y = lyc[0], ryc[0]

        if l_bot > r_bot:
            l_bot, r_bot = r_bot, l_bot
            l_top, r_top = r_top, l_top
            l_bot_y, r_bot_y = r_bot_y, l_bot_y
            l_top_y, r_top_y = r_top_y, l_top_y

        center_bottom = 0.5 * (l_bot + r_bot)
        center_top = 0.5 * (l_top + r_top)
        y_bottom = int(0.5 * (l_bot_y + r_bot_y))
        y_top = int(0.5 * (l_top_y + r_top_y))
        gutter_width = int(r_bot - l_bot)
        span = max(y_bottom - y_top, 16)
        angle_deg = float(np.degrees(np.arctan2(center_bottom - center_top, span)))

        return {
            "y_top": y_top, "y_bottom": y_bottom,
            "center_top": center_top, "center_bottom": center_bottom,
            "gutter_width": gutter_width,
            # Yellow lines: direct measurement from each tape
            "lx_top": l_top, "lx_bottom": l_bot,
            "rx_top": r_top, "rx_bottom": r_bot,
            "short": True, "angle_deg": angle_deg, "simple": True,
        }

    def _pair_geometry(self, left, right, roi_h: int):
        if getattr(config, "GUTTER_BLUE_SIMPLE_CENTER", True):
            return self._simple_pair_geometry(left, right, roi_h)
        """Centerline from two tape markers; short-tape fallback at bottom row."""
        min_overlap = getattr(config, "GUTTER_BLUE_MIN_OVERLAP_PX", 22)
        short_mode = getattr(config, "GUTTER_BLUE_SHORT_TAPE_MODE", True)
        eval_top = getattr(config, "GUTTER_BLUE_EVAL_TOP_RATIO", 0.08)
        eval_bottom = getattr(config, "GUTTER_BLUE_EVAL_BOTTOM_RATIO", 0.92)

        y_top = max(int(roi_h * eval_top), int(left["y_top"]), int(right["y_top"]))
        y_bottom = min(int(roi_h * eval_bottom), int(left["y_bottom"]), int(right["y_bottom"]))

        if y_bottom - y_top < min_overlap and short_mode:
            y_snap = min(int(left["y_bottom"]), int(right["y_bottom"]))
            lx = left["right_slope"] * y_snap + left["right_intercept"]
            rx = right["left_slope"] * y_snap + right["left_intercept"]
            center_bottom = 0.5 * (lx + rx)
            gutter_width = int(rx - lx)
            avg_slope = 0.5 * (left["slope"] + right["slope"])
            y_top2 = max(int(left["y_top"]), int(right["y_top"]))
            span = max(y_snap - y_top2, 12)
            center_top = center_bottom - avg_slope * span
            angle_deg = float(np.degrees(np.arctan2(center_bottom - center_top, span)))
            return {
                "y_top": y_top2,
                "y_bottom": y_snap,
                "center_top": center_top,
                "center_bottom": center_bottom,
                "gutter_width": gutter_width,
                "lx_top": left["right_slope"] * y_top2 + left["right_intercept"],
                "lx_bottom": lx,
                "rx_top": right["left_slope"] * y_top2 + right["left_intercept"],
                "rx_bottom": rx,
                "short": True,
                "angle_deg": angle_deg,
            }

        if y_bottom - y_top < min_overlap:
            return None

        lx_top = left["right_slope"] * y_top + left["right_intercept"]
        rx_top = right["left_slope"] * y_top + right["left_intercept"]
        lx_bottom = left["right_slope"] * y_bottom + left["right_intercept"]
        rx_bottom = right["left_slope"] * y_bottom + right["left_intercept"]
        center_top = 0.5 * (lx_top + rx_top)
        center_bottom = 0.5 * (lx_bottom + rx_bottom)
        angle_deg = float(np.degrees(np.arctan2(center_bottom - center_top, y_bottom - y_top)))
        return {
            "y_top": y_top,
            "y_bottom": y_bottom,
            "center_top": center_top,
            "center_bottom": center_bottom,
            "gutter_width": int(rx_bottom - lx_bottom),
            "lx_top": lx_top,
            "lx_bottom": lx_bottom,
            "rx_top": rx_top,
            "rx_bottom": rx_bottom,
            "short": False,
            "angle_deg": angle_deg,
        }

    def _single_marker_geometry(self, marker, roi_h: int):
        """One visible tape + remembered gutter width -> estimated center."""
        width = self._blue_track_width_px
        if width <= 0:
            width = float(getattr(config, "GUTTER_BLUE_DEFAULT_WIDTH_PX", 0))
        if width <= 0:
            return None
        y_eval = int(roi_h * getattr(config, "GUTTER_BLUE_EVAL_BOTTOM_RATIO", 0.92))
        y_eval = min(y_eval, int(marker["y_bottom"]))
        y_eval = max(y_eval, int(marker["y_top"]))
        cx_m = marker["slope"] * y_eval + marker["intercept"]
        right_edge = marker["right_slope"] * y_eval + marker["right_intercept"]
        left_edge = marker["left_slope"] * y_eval + marker["left_intercept"]
        roi_cx = self.cx - self.roi_left
        if cx_m < roi_cx:
            center_bottom = right_edge + width * 0.5
        else:
            center_bottom = left_edge - width * 0.5
        span = max(int(marker["y_bottom"] - marker["y_top"]), 12)
        center_top = center_bottom - marker["slope"] * span
        return {
            "y_top": int(marker["y_top"]),
            "y_bottom": y_eval,
            "center_top": center_top,
            "center_bottom": center_bottom,
            "gutter_width": int(width),
            "single": True,
            "angle_deg": float(np.degrees(np.arctan2(center_bottom - center_top, span))),
        }

    def _blob_center_geometry(self, markers, roi_shape):
        """Last-resort centerline from all blue pixels when pair/single logic is unsure."""
        if not markers:
            return None
        roi_h, roi_w = roi_shape[:2]
        blob = np.zeros((roi_h, roi_w), dtype=np.uint8)
        for marker in markers:
            cv2.drawContours(blob, [marker["contour"]], -1, 255, thickness=cv2.FILLED)

        min_area = getattr(config, "GUTTER_BLUE_MIN_AREA", 120)
        min_area *= getattr(config, "GUTTER_BLUE_BLOB_MIN_AREA_SCALE", 1.6)
        if cv2.countNonZero(blob) < min_area:
            return None

        ys, xs = np.where(blob > 0)
        if ys.size < 8:
            return None
        y_top = int(np.percentile(ys, 10))
        y_bottom = int(np.percentile(ys, 96))
        if y_bottom - y_top < 8:
            return None

        x_coords, y_coords, widths = [], [], []
        segments = 12
        for y0 in np.linspace(y_top, y_bottom, segments, endpoint=False):
            y0 = int(y0)
            y1 = min(y_bottom + 1, y0 + max((y_bottom - y_top) // segments, 2))
            seg = blob[y0:y1, :]
            cols = np.where(seg.max(axis=0) > 0)[0]
            if cols.size < 2:
                continue
            x_coords.append(float((cols.min() + cols.max()) * 0.5))
            y_coords.append(float((y0 + y1) * 0.5))
            widths.append(float(cols.max() - cols.min()))

        if len(x_coords) < 3:
            moments = cv2.moments(blob)
            if moments["m00"] <= 0:
                return None
            center = float(moments["m10"] / moments["m00"])
            y_top_fit = y_top
            y_bottom_fit = y_bottom
            center_top = center
            center_bottom = center
            angle_deg = 0.0
            widths = [float(xs.max() - xs.min())]
        else:
            coeffs = np.polyfit(y_coords, x_coords, 1)
            y_top_fit = int(min(y_coords))
            y_bottom_fit = int(max(y_coords))
            center_top = float(coeffs[0] * y_top_fit + coeffs[1])
            center_bottom = float(coeffs[0] * y_bottom_fit + coeffs[1])
            angle_deg = float(np.degrees(np.arctan2(center_bottom - center_top, y_bottom_fit - y_top_fit)))
        return {
            "y_top": y_top_fit,
            "y_bottom": y_bottom_fit,
            "center_top": center_top,
            "center_bottom": center_bottom,
            "gutter_width": int(np.median(widths)) if widths else 0,
            "blob": True,
            "angle_deg": angle_deg,
        }

    def _mask_center_geometry(self, roi_mask):
        """Primary blue-tape centerline directly from the binary mask."""
        if roi_mask is None or roi_mask.size == 0:
            return None
        min_area = getattr(config, "GUTTER_BLUE_MIN_AREA", 120)
        min_area *= getattr(config, "GUTTER_BLUE_BLOB_MIN_AREA_SCALE", 0.6)
        if cv2.countNonZero(roi_mask) < min_area:
            return None

        ys, xs = np.where(roi_mask > 0)
        if ys.size < 8:
            return None
        y_top = int(np.percentile(ys, 8))
        y_bottom = int(np.percentile(ys, 98))
        if y_bottom - y_top < 8:
            center = float(np.median(xs))
            return {
                "y_top": y_top,
                "y_bottom": max(y_bottom, y_top + 1),
                "center_top": center,
                "center_bottom": center,
                "gutter_width": int(max(np.percentile(xs, 95) - np.percentile(xs, 5), 1)),
                "blob": True,
                "angle_deg": 0.0,
            }

        x_coords, y_coords, widths = [], [], []
        segments = 14
        step = max((y_bottom - y_top) // segments, 2)
        for y0 in range(y_top, y_bottom + 1, step):
            y1 = min(y_bottom + 1, y0 + step)
            cols = np.where(roi_mask[y0:y1, :].max(axis=0) > 0)[0]
            if cols.size < 2:
                continue
            x_coords.append(float((cols.min() + cols.max()) * 0.5))
            y_coords.append(float((y0 + y1) * 0.5))
            widths.append(float(cols.max() - cols.min()))

        if len(x_coords) < 3:
            center = float(np.median(xs))
            return {
                "y_top": y_top,
                "y_bottom": y_bottom,
                "center_top": center,
                "center_bottom": center,
                "gutter_width": int(np.percentile(xs, 95) - np.percentile(xs, 5)),
                "blob": True,
                "angle_deg": 0.0,
            }

        coeffs = np.polyfit(y_coords, x_coords, 1)
        y_top_fit = int(min(y_coords))
        y_bottom_fit = int(max(y_coords))
        center_top = float(coeffs[0] * y_top_fit + coeffs[1])
        center_bottom = float(coeffs[0] * y_bottom_fit + coeffs[1])
        angle_deg = float(np.degrees(np.arctan2(center_bottom - center_top, y_bottom_fit - y_top_fit)))
        return {
            "y_top": y_top_fit,
            "y_bottom": y_bottom_fit,
            "center_top": center_top,
            "center_bottom": center_bottom,
            "gutter_width": int(np.median(widths)) if widths else 0,
            "blob": True,
            "angle_deg": angle_deg,
        }

    def _apply_hold(self, state: dict) -> dict:
        """Bridge brief detection dropouts with last good track."""
        now = time.time()
        hold_sec = getattr(config, "GUTTER_HOLD_SEC", 1.2)
        flicker_max = getattr(config, "GUTTER_FLICKER_FRAMES", 5)

        if state.get("valid"):
            state["held"] = False
            state["flicker"] = False
            self._invalid_streak = 0
            self._last_valid_state = dict(state)
            self._last_valid_time = now
            self._last_valid_state["timestamp"] = now
            if self._last_overlay is not None:
                self._last_valid_overlay = self._last_overlay.copy()
            return state

        if self._last_valid_state is None:
            state["held"] = False
            self._invalid_streak += 1
            return state

        self._invalid_streak += 1

        # Single-frame or short burst dropout: keep last track unchanged (no fade).
        if self._invalid_streak <= flicker_max:
            held = dict(self._last_valid_state)
            held["valid"] = True
            held["held"] = True
            held["flicker"] = True
            held["timestamp"] = now
            if self._last_overlay is not None and self._last_valid_overlay_geom is not None:
                self._draw_cached_geom(self._last_overlay)
                _overlay_put_text(
                    self._last_overlay,
                    f"FLICKER {self._invalid_streak}/{flicker_max}",
                    (12, 52),
                    0.55,
                    (0, 220, 255),
                    2,
                )
            elif self._last_valid_overlay is not None:
                overlay = self._last_valid_overlay.copy()
                _overlay_put_text(
                    overlay,
                    f"FLICKER {self._invalid_streak}/{flicker_max}",
                    (12, 52),
                    0.55,
                    (0, 220, 255),
                    2,
                )
                self._last_overlay = overlay
            return held

        age = now - self._last_valid_time
        if age > hold_sec:
            state["held"] = False
            self._reset_overlay_line_smooth()
            self._lock_miss += 1
            if self._lock_miss >= getattr(config, "GUTTER_BLUE_PAIR_LOCK_MAX_MISS", 10):
                self._lock_left_cx = None
                self._lock_right_cx = None
            return state

        held = dict(self._last_valid_state)
        held["valid"] = True
        held["held"] = True
        held["flicker"] = False
        held["timestamp"] = now
        fade = max(0.0, 1.0 - age / hold_sec)
        held["confidence"] = float(held.get("confidence", 0.5)) * fade
        if self._last_overlay is not None and self._last_valid_overlay_geom is not None:
            self._draw_cached_geom(self._last_overlay)
            _overlay_put_text(
                self._last_overlay,
                f"HOLD {age:.2f}s conf={held['confidence']:.2f}",
                (12, 52),
                0.55,
                (0, 200, 255),
                2,
            )
        elif self._last_valid_overlay is not None:
            overlay = self._last_valid_overlay.copy()
            _overlay_put_text(
                overlay,
                f"HOLD {age:.2f}s conf={held['confidence']:.2f}",
                (12, 52),
                0.55,
                (0, 200, 255),
                2,
            )
            self._last_overlay = overlay
        return held

    def _preprocess(self, frame):
        roi = frame[self.roi_top:self.roi_bottom, :]
        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
        gray = clahe.apply(gray)
        gray = cv2.GaussianBlur(gray, (5, 5), 0)
        edges = cv2.Canny(
            gray,
            getattr(config, "GUTTER_CANNY_LOW", 45),
            getattr(config, "GUTTER_CANNY_HIGH", 130),
        )
        if getattr(config, "GUTTER_USE_METAL_MASK", True):
            # Aluminium gutters are usually low-saturation gray/silver. This
            # mask suppresses saturated colored tools/tape that otherwise
            # produce stronger long edges than the gutter.
            s = hsv[:, :, 1]
            v = hsv[:, :, 2]
            metal_mask = np.where(
                (s <= getattr(config, "GUTTER_METAL_MAX_S", 95))
                & (v >= getattr(config, "GUTTER_METAL_MIN_V", 45)),
                255,
                0,
            ).astype(np.uint8)
            metal_mask = cv2.dilate(metal_mask, np.ones((5, 5), np.uint8), iterations=1)
            edges = cv2.bitwise_and(edges, metal_mask)
        if getattr(config, "GUTTER_IGNORE_YELLOW", True):
            yellow_lo = np.array([
                getattr(config, "GUTTER_YELLOW_H_LO", 18),
                getattr(config, "GUTTER_YELLOW_S_MIN", 55),
                getattr(config, "GUTTER_YELLOW_V_MIN", 55),
            ], dtype=np.uint8)
            yellow_hi = np.array([
                getattr(config, "GUTTER_YELLOW_H_HI", 42),
                255,
                255,
            ], dtype=np.uint8)
            yellow_mask = cv2.inRange(hsv, yellow_lo, yellow_hi)
            # Dilate enough to remove black markings and bubble windows inside
            # the level/ruler body.
            yellow_mask = cv2.dilate(yellow_mask, np.ones((17, 17), np.uint8), iterations=2)
            edges = cv2.bitwise_and(edges, cv2.bitwise_not(yellow_mask))
        kernel = np.ones((3, 3), np.uint8)
        edges = cv2.morphologyEx(edges, cv2.MORPH_CLOSE, kernel, iterations=1)
        return roi, edges

    def _build_blue_mask(self, frame):
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        if getattr(config, "GUTTER_BLUE_CLAHE", False):
            h, s, v = cv2.split(hsv)
            v = self._clahe.apply(v)
            hsv = cv2.merge([h, s, v])

        lower = np.array([config.BLUE_H_LO, config.BLUE_S_LO, config.BLUE_V_LO], dtype=np.uint8)
        upper = np.array([config.BLUE_H_HI, config.BLUE_S_HI, config.BLUE_V_HI], dtype=np.uint8)
        mask = cv2.inRange(hsv, lower, upper)

        if getattr(config, "GUTTER_BLUE_WASHED_RANGE", False):
            wlo = np.array([
                getattr(config, "BLUE_WASH_H_LO", 88),
                getattr(config, "BLUE_WASH_S_LO", 6),
                getattr(config, "BLUE_WASH_V_LO", 140),
            ], dtype=np.uint8)
            whi = np.array([
                getattr(config, "BLUE_WASH_H_HI", 132),
                getattr(config, "BLUE_WASH_S_HI", 90),
                getattr(config, "BLUE_WASH_V_HI", 255),
            ], dtype=np.uint8)
            mask = cv2.bitwise_or(mask, cv2.inRange(hsv, wlo, whi))

        if getattr(config, "GUTTER_BLUE_BGR_DOMINANCE", True):
            b, g, r = cv2.split(frame)
            min_blue = getattr(config, "GUTTER_BLUE_BGR_MIN_BLUE", 35)
            min_delta = getattr(config, "GUTTER_BLUE_BGR_MIN_DELTA", 14)
            hue_gate = cv2.inRange(
                hsv[:, :, 0],
                getattr(config, "BLUE_H_LO", 82),
                getattr(config, "BLUE_H_HI", 138),
            )
            b16 = b.astype(np.int16)
            blue_dom = (
                (b >= min_blue)
                & ((b16 - r.astype(np.int16)) >= min_delta)
                & ((b16 - g.astype(np.int16)) >= max(min_delta * 0.45, 6))
            ).astype(np.uint8) * 255
            mask = cv2.bitwise_or(mask, cv2.bitwise_and(blue_dom, hue_gate))

        # Close with square kernels — works at any tape angle, not just vertical.
        mask = cv2.medianBlur(mask, 3)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8), iterations=2)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8), iterations=1)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8), iterations=1)
        mask = cv2.dilate(mask, None, iterations=1)
        return mask, hsv

    def _blue_contour_ok(self, contour, roi_mask, hsv_roi) -> bool:
        roi_h = roi_mask.shape[0]
        moments = cv2.moments(contour)
        if moments["m00"] <= 0:
            return False
        cy = moments["m01"] / moments["m00"]
        sky_top = getattr(config, "GUTTER_BLUE_SKY_TOP_RATIO", 0.0)
        if sky_top > 0 and cy < roi_h * sky_top:
            return False

        min_mean_s = getattr(config, "GUTTER_BLUE_MIN_MEAN_S", 0)
        if min_mean_s > 0 and hsv_roi is not None:
            bx, by, bw, bh = cv2.boundingRect(contour)
            patch = hsv_roi[by:by + bh, bx:bx + bw]
            patch_mask = roi_mask[by:by + bh, bx:bx + bw] > 0
            if patch.size > 0 and patch_mask.any():
                mean_s = float(patch[:, :, 1][patch_mask].mean())
                if mean_s < min_mean_s:
                    return False

        if getattr(config, "GUTTER_BLUE_BOTTOM_BIAS", False):
            touch_ratio = getattr(config, "GUTTER_BLUE_BOTTOM_TOUCH_RATIO", 0.55)
            y_touch = int(roi_h * touch_ratio)
            bx, by, bw, bh = cv2.boundingRect(contour)
            tall_enough = bh >= roi_h * 0.40
            if by + bh < y_touch and not tall_enough:
                return False
        return True

    def _detect_single_line(self, frame):
        """Simple single blue tape detection — largest contour = the line to follow."""
        mask, _hsv = self._build_blue_mask(frame)
        self._last_mask = mask

        # ROI: bottom half of image (ground-facing)
        roi_top = int(mask.shape[0] * (1.0 - config.ROI_BOTTOM_RATIO))
        roi_mask = mask[roi_top:, :]

        contours, _ = cv2.findContours(roi_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        valid = [c for c in contours if cv2.contourArea(c) >= config.MIN_CONTOUR_AREA]

        state = {
            "valid": False, "offset_px": 0, "offset_cm": 0.0,
            "angle_deg": 0.0, "gutter_width_px": 0, "confidence": 0.0,
            "timestamp": time.time(), "mode": "single",
        }

        overlay = frame.copy()
        cv2.rectangle(overlay, (0, roi_top), (self.width - 1, mask.shape[0] - 1), (255, 180, 0), 1)
        cv2.line(overlay, (self.cx, roi_top), (self.cx, mask.shape[0] - 1), (0, 255, 0), 2)

        if not valid:
            self._last_overlay = overlay
            state["blue_markers"] = 0
            return state

        best = max(valid, key=cv2.contourArea)
        bx, by, bw, bh = cv2.boundingRect(best)
        area = cv2.contourArea(best)

        # Multi-segment projection for angle
        num_segments = 8
        x_coords, y_coords = [], []
        seg_h = max(bh // num_segments, 1)
        for s in range(num_segments):
            y0 = by + s * seg_h
            y1 = y0 + seg_h
            seg = roi_mask[y0:y1, bx:bx + bw]
            if seg.size == 0:
                continue
            col_sums = seg.sum(axis=0)
            if col_sums.sum() == 0:
                continue
            cols = np.arange(col_sums.shape[0])
            cx_seg = np.average(cols, weights=col_sums) + bx
            cy_seg = (y0 + y1) / 2.0
            x_coords.append(cx_seg)
            y_coords.append(cy_seg)

        if len(x_coords) < 3:
            M = cv2.moments(best)
            if M["m00"] == 0:
                self._last_overlay = overlay
                state["blue_markers"] = 1
                return state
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
        else:
            coeffs = np.polyfit(y_coords, x_coords, 1)
            slope = coeffs[0]
            angle_deg = float(np.degrees(np.arctan(slope)))
            if angle_deg > 45:
                angle_deg -= 90
            elif angle_deg < -45:
                angle_deg += 90
            bottom_cx = x_coords[-1]
            offset_px = int(bottom_cx - self.cx)
            offset_cm = offset_px / config.PIXELS_PER_CM if config.PIXELS_PER_CM > 0 else 0.0

        # Smooth (uses LINE_SMOOTH_ALPHA from config)
        alpha = getattr(config, "LINE_SMOOTH_ALPHA", 0.58)
        if not hasattr(self, "_single_smooth_ready") or not self._single_smooth_ready:
            self._single_offset_cm = offset_cm
            self._single_angle_deg = angle_deg
            self._single_smooth_ready = True
        else:
            self._single_offset_cm = alpha * offset_cm + (1.0 - alpha) * self._single_offset_cm
            self._single_angle_deg = alpha * angle_deg + (1.0 - alpha) * self._single_angle_deg

        # Draw overlay
        contour_roi = best + np.array([[[0, roi_top]]], dtype=best.dtype)
        cv2.drawContours(overlay, [contour_roi], -1, (255, 0, 0), 2)
        cv2.rectangle(overlay, (bx, by + roi_top), (bx + bw, by + bh + roi_top), (80, 180, 255), 1)
        # Red line: detected tape centerline
        if len(x_coords) >= 2:
            fit_y1 = int(min(y_coords)) + roi_top
            fit_y2 = int(max(y_coords)) + roi_top
            fit_x1 = int(np.polyval(coeffs if len(x_coords) >= 3 else [0, bottom_cx], fit_y1 - roi_top))
            fit_x2 = int(np.polyval(coeffs if len(x_coords) >= 3 else [0, bottom_cx], fit_y2 - roi_top))
            cv2.line(overlay, (fit_x1, fit_y1), (fit_x2, fit_y2), (0, 0, 255), 3)
        # Red dot at bottom center
        cv2.circle(overlay, (int(offset_px + self.cx), by + bh + roi_top), 7, (0, 0, 255), -1)
        cv2.circle(overlay, (self.cx, by + bh + roi_top), 9, (0, 255, 0), 2)
        _overlay_put_text(
            overlay,
            f"SINGLE off={int(round(offset_px))}px ang={self._single_angle_deg:+.1f}deg area={int(area)}",
            (12, 28), 0.58, (0, 255, 255), 2,
        )

        confidence = min(1.0, area / max(config.MIN_CONTOUR_AREA * 20.0, 1.0))
        state.update({
            "valid": True,
            "offset_px": int(round(self._single_offset_cm * config.PIXELS_PER_CM)),
            "offset_cm": float(self._single_offset_cm),
            "angle_deg": float(self._single_angle_deg),
            "gutter_width_px": int(np.sqrt(area)),
            "confidence": float(confidence),
            "blue_markers": 1,
            "blue_mode": "SINGLE",
        })
        self._last_overlay = overlay
        return state

    def _detect_blue_marker(self, frame, to_full_px: float = 1.0):
        fh, fw = frame.shape[:2]
        if fh != self.height or fw != self.width:
            roi_top = int(fh * getattr(config, "GUTTER_ROI_TOP_RATIO", 0.25))
            roi_bottom = int(fh * getattr(config, "GUTTER_ROI_BOTTOM_RATIO", 0.98))
            roi_left = int(fw * getattr(config, "GUTTER_ROI_LEFT_RATIO", 0.0))
            roi_right = int(fw * getattr(config, "GUTTER_ROI_RIGHT_RATIO", 1.0))
            cx = fw // 2
            px_scale = fw / max(self.width, 1)
        else:
            roi_top, roi_bottom = self.roi_top, self.roi_bottom
            roi_left, roi_right = self.roi_left, self.roi_right
            cx = self.cx
            px_scale = 1.0
        if to_full_px == 1.0 and px_scale < 1.0:
            to_full_px = 1.0 / px_scale

        mask, hsv = self._build_blue_mask(frame)
        self._last_mask = mask if px_scale >= 1.0 else cv2.resize(
            mask, (self.width, self.height), interpolation=cv2.INTER_NEAREST,
        )

        roi_mask = mask[roi_top:roi_bottom, roi_left:roi_right]
        hsv_roi = hsv[roi_top:roi_bottom, roi_left:roi_right]
        contours, _ = cv2.findContours(roi_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        min_area = getattr(config, "GUTTER_BLUE_MIN_AREA", 120) * (px_scale ** 2)
        valid = []
        min_h = getattr(config, "GUTTER_BLUE_MIN_HEIGHT_PX", 120) * px_scale
        min_aspect = getattr(config, "GUTTER_BLUE_MIN_ASPECT", 1.8)
        for contour in contours:
            area = cv2.contourArea(contour)
            if area < min_area:
                continue
            _, _, bw, bh = cv2.boundingRect(contour)
            aspect = bh / max(bw, 1)
            if bh < min_h or aspect < min_aspect:
                continue
            if not self._blue_contour_ok(contour, roi_mask, hsv_roi):
                continue
            valid.append(contour)
        fast = getattr(config, "GUTTER_FAST_OVERLAY", False)
        overlay = None if fast else frame.copy()
        if overlay is not None:
            cv2.rectangle(overlay, (roi_left, roi_top), (roi_right - 1, roi_bottom - 1), (255, 180, 0), 1)
            cv2.line(overlay, (cx, roi_top), (cx, roi_bottom), (0, 255, 0), 1)

        state = {
            "valid": False,
            "offset_px": 0,
            "offset_cm": 0.0,
            "angle_deg": 0.0,
            "gutter_width_px": 0,
            "confidence": 0.0,
            "timestamp": time.time(),
            "mode": "blue",
        }
        if not valid:
            state["blue_markers"] = 0
            self._last_overlay = overlay
            return state

        def fit_marker(contour):
            area = float(cv2.contourArea(contour))
            bx, by, bw, bh = cv2.boundingRect(contour)
            # --- Position: weighted-center polyfit ---
            x_coords, left_coords, right_coords, y_coords = [], [], [], []
            segments = 10
            seg_h = max(bh // segments, 1)
            for s in range(segments):
                y0 = by + s * seg_h
                y1 = min(by + bh, y0 + seg_h)
                seg = roi_mask[y0:y1, bx:bx + bw]
                if seg.size == 0:
                    continue
                col_sums = seg.sum(axis=0)
                if col_sums.sum() == 0:
                    continue
                cols = np.arange(col_sums.shape[0])
                active_cols = cols[col_sums > 0]
                if active_cols.size == 0:
                    continue
                x_coords.append(float(np.average(cols, weights=col_sums) + bx))
                left_coords.append(float(active_cols.min() + bx))
                right_coords.append(float(active_cols.max() + bx))
                y_coords.append(float((y0 + y1) * 0.5))

            if len(x_coords) >= 2:
                # --- Slope: minAreaRect is robust at any angle ---
                rect = cv2.minAreaRect(contour)
                (rx, ry), (rw, rh), rect_angle = rect
                if rw > rh:
                    tape_angle_deg = 90.0 + rect_angle
                else:
                    tape_angle_deg = -rect_angle
                while tape_angle_deg > 45.0:
                    tape_angle_deg -= 90.0
                while tape_angle_deg < -45.0:
                    tape_angle_deg += 90.0
                slope = float(np.tan(np.radians(tape_angle_deg)))
                # Intercept: fit with fixed slope through weighted centers
                intercept = float(np.mean([x - slope * y for x, y in zip(x_coords, y_coords)]))
                # Left/right edges: use polyfit for position accuracy
                left_coeffs = np.polyfit(y_coords, left_coords, 1)
                right_coeffs = np.polyfit(y_coords, right_coords, 1)
                left_slope, left_intercept = float(left_coeffs[0]), float(left_coeffs[1])
                right_slope, right_intercept = float(right_coeffs[0]), float(right_coeffs[1])
                y_top = max(0, int(by))
                y_bottom = min(roi_mask.shape[0] - 1, int(by + bh))
                x_top = int(slope * y_top + intercept)
                x_bottom = int(slope * y_bottom + intercept)
            else:
                moments = cv2.moments(contour)
                if moments["m00"] == 0:
                    return None
                x_top = x_bottom = int(moments["m10"] / moments["m00"])
                y_top, y_bottom = by, min(roi_mask.shape[0] - 1, by + bh)
                slope = 0.0
                intercept = float(x_bottom)
                left_slope = right_slope = 0.0
                left_intercept = float(bx)
                right_intercept = float(bx + bw)
            return {
                "contour": contour,
                "area": area,
                "bbox": (bx, by, bw, bh),
                "slope": float(slope),
                "intercept": float(intercept),
                "left_slope": float(left_slope),
                "left_intercept": float(left_intercept),
                "right_slope": float(right_slope),
                "right_intercept": float(right_intercept),
                "x_top": x_top,
                "x_bottom": x_bottom,
                "y_top": y_top,
                "y_bottom": y_bottom,
                "x_coords": x_coords if len(x_coords) >= 2 else [float(x_bottom)],
                "y_coords": y_coords if len(x_coords) >= 2 else [float(y_top)],
            }

        markers = [m for m in (fit_marker(c) for c in valid) if m is not None]
        top_n = getattr(config, "GUTTER_BLUE_CANDIDATE_TOP_N", 0)
        if top_n and top_n > 0:
            markers = sorted(markers, key=lambda m: m["area"], reverse=True)[:top_n]
        if not markers:
            state["blue_markers"] = len(valid)
            self._last_overlay = overlay
            return state

        for m in markers:
            if overlay is None:
                break
            bx, by, bw, bh = m["bbox"]
            contour = m["contour"] + np.array([[[roi_left, 0]]], dtype=m["contour"].dtype)
            cv2.drawContours(overlay[roi_top:roi_bottom, :], [contour], -1, (255, 0, 0), 2)
            cv2.rectangle(
                overlay,
                (bx + roi_left, by + roi_top),
                (bx + bw + roi_left, by + bh + roi_top),
                (80, 180, 255),
                1,
            )

        selected = None
        single_marker = None
        roi_cx = cx - roi_left
        min_sep = getattr(config, "GUTTER_BLUE_MIN_PAIR_SEP_PX", 140) * px_scale
        max_sep = getattr(config, "GUTTER_BLUE_MAX_PAIR_SEP_PX", 560) * px_scale
        y_eval = int(roi_mask.shape[0] * getattr(config, "GUTTER_BLUE_EVAL_BOTTOM_RATIO", 0.92))

        # Stable pair: top markers by area, prefer pair near previous center
        if len(markers) >= 2:
            by_area = sorted(markers, key=lambda m: m["area"], reverse=True)[:5]
            best_pair = None
            best_score = -1
            for i, a in enumerate(by_area):
                for b in by_area[i + 1:]:
                    ax = self._marker_cx_at(a, y_eval)
                    bx2 = self._marker_cx_at(b, y_eval)
                    left_m, right_m = (a, b) if ax < bx2 else (b, a)
                    lx = self._marker_cx_at(left_m, y_eval)
                    rx = self._marker_cx_at(right_m, y_eval)
                    sep = rx - lx
                    if sep < min_sep or sep > max_sep:
                        continue
                    center = 0.5 * (lx + rx)
                    area_score = float(a["area"] + b["area"])
                    # Soft consistency: prefer pairs near last center (50px window)
                    stick = 0.0
                    if self._blue_last_pair_center is not None:
                        dist = abs(center - self._blue_last_pair_center)
                        if dist < 50:
                            stick = (1.0 - dist / 50.0) * area_score * 1.5
                    score = area_score + stick
                    if score > best_score:
                        best_score = score
                        best_pair = (left_m, right_m, center)
            if best_pair is not None:
                selected = (best_pair[0], best_pair[1])
                self._blue_last_pair_center = best_pair[2]

        if selected is None and getattr(config, "GUTTER_BLUE_ALLOW_BLOB_CENTER", True):
            geom = self._blob_center_geometry(markers, roi_mask.shape)
            if geom is not None:
                selected = ("blob", geom)

        if selected is None:
            if overlay is not None:
                _overlay_put_text(
                    overlay,
                    f"BLUE need two tapes ({len(markers)} found)",
                    (12, 28),
                    0.62,
                    (0, 0, 255),
                    2,
                )
            state["blue_markers"] = len(markers)
            self._last_overlay = overlay
            return state

        if selected[0] == "single":
            geom = selected[1]
            tag = "SINGLE"
        elif selected[0] == "blob":
            geom = selected[1]
            tag = "BLOB"
        else:
            left, right = selected
            geom = self._pair_geometry(left, right, roi_mask.shape[0])
            tag = "SHORT" if geom and geom.get("short") else "PAIR"
            if geom is not None:
                y_eval = int(roi_mask.shape[0] * getattr(config, "GUTTER_BLUE_EVAL_BOTTOM_RATIO", 0.92))
                lx = self._marker_cx_at(left, y_eval)
                rx = self._marker_cx_at(right, y_eval)
                self._blue_last_pair_center = 0.5 * (lx + rx)
            if geom is None:
                if overlay is not None:
                    _overlay_put_text(
                        overlay,
                        "BLUE overlap too small",
                        (12, 28),
                        0.62,
                        (0, 0, 255),
                        2,
                    )
                state["blue_markers"] = len(markers)
                self._last_overlay = overlay
                return state

        y_top = int(geom["y_top"])
        y_bottom = int(geom["y_bottom"])
        center_top = geom["center_top"]
        center_bottom = geom["center_bottom"]
        gutter_width = int(geom["gutter_width"])
        angle_deg = float(geom.get("angle_deg", 0.0))
        if tag == "BLOB" and not getattr(config, "GUTTER_BLUE_BLOB_USE_ANGLE", False):
            angle_deg = 0.0
        if getattr(config, "GUTTER_BLUE_ANGLE_FROM_CENTER", True) and geom.get("simple"):
            angle_deg = float(geom.get("angle_deg", 0.0))
        if tag not in ("SINGLE", "BLOB"):
            lx_top = geom["lx_top"]
            lx_bottom = geom["lx_bottom"]
            rx_top = geom["rx_top"]
            rx_bottom = geom["rx_bottom"]
        raw_offset_px = ((center_bottom + roi_left) - cx) * to_full_px
        gutter_width = int(round(gutter_width * to_full_px))
        offset_px, angle_deg = self._smooth(raw_offset_px, angle_deg)
        offset_cm = offset_px / getattr(config, "PIXELS_PER_CM", 5.0)
        if tag == "SINGLE":
            area = float(single_marker["area"]) if single_marker is not None else min_area
            confidence = max(0.35, min(0.65, area / max(min_area * 10.0, 1.0)))
        elif tag == "BLOB":
            total_area = sum(float(m["area"]) for m in markers)
            confidence = max(0.30, min(0.58, total_area / max(min_area * 12.0, 1.0)))
        else:
            confidence = max(0.0, min(1.0, (left["area"] + right["area"]) / max(min_area * 16.0, 1.0)))
            if geom.get("short"):
                confidence *= 0.85
        if gutter_width > 0:
            width_alpha = getattr(config, "GUTTER_BLUE_WIDTH_SMOOTH_ALPHA", 0.25)
            if self._blue_track_width_px <= 0 or tag == "SINGLE":
                self._blue_track_width_px = float(gutter_width)
            else:
                self._blue_track_width_px = (
                    width_alpha * float(gutter_width)
                    + (1.0 - width_alpha) * self._blue_track_width_px
                )

        if overlay is not None:
            if tag not in ("SINGLE", "BLOB"):
                lx_top = self._smooth_overlay_line("lx_top", lx_top)
                lx_bottom = self._smooth_overlay_line("lx_bottom", lx_bottom)
                rx_top = self._smooth_overlay_line("rx_top", rx_top)
                rx_bottom = self._smooth_overlay_line("rx_bottom", rx_bottom)
                cv2.line(overlay, (int(lx_top) + roi_left, y_top + roi_top), (int(lx_bottom) + roi_left, y_bottom + roi_top), (0, 255, 255), 3)
                cv2.line(overlay, (int(rx_top) + roi_left, y_top + roi_top), (int(rx_bottom) + roi_left, y_bottom + roi_top), (0, 255, 255), 3)
            center_top = self._smooth_overlay_line("center_top", center_top)
            center_bottom = self._smooth_overlay_line("center_bottom", center_bottom)
            cv2.line(overlay, (int(center_top) + roi_left, y_top + roi_top), (int(center_bottom) + roi_left, y_bottom + roi_top), (0, 0, 255), 3)
            # Green = camera center target; red dot should meet green circle when centered
            cv2.line(overlay, (cx, self.roi_top), (cx, self.roi_bottom), (0, 255, 0), 2)
            cb_x = int(round(center_bottom)) + roi_left
            cb_y = y_bottom + roi_top
            cv2.circle(overlay, (cb_x, cb_y), 7, (0, 0, 255), -1)
            cv2.circle(overlay, (cx, cb_y), 9, (0, 255, 0), 2)
            _overlay_put_text(
                overlay,
                f"BLUE {tag} off={int(round(offset_px))}px angle={angle_deg:+.1f} w={gutter_width}px conf={confidence:.2f}",
                (12, 28),
                0.58,
                (0, 255, 255),
                2,
            )
            # Cache drawing geometry so HOLD can draw static lines on live frame
            g = {
                "y_top": y_top, "y_bottom": y_bottom,
                "roi_left": roi_left, "roi_top": roi_top,
                "cx": cx, "center_top": center_top, "center_bottom": center_bottom,
                "cb_x": cb_x, "cb_y": cb_y, "tag": tag,
            }
            if tag not in ("SINGLE", "BLOB"):
                g.update({
                    "lx_top": lx_top, "lx_bottom": lx_bottom,
                    "rx_top": rx_top, "rx_bottom": rx_bottom,
                })
            self._last_valid_overlay_geom = g

        state.update({
            "valid": True,
            "offset_px": int(round(offset_px)),
            "offset_cm": float(offset_cm),
            "angle_deg": float(angle_deg),
            "gutter_width_px": gutter_width,
            "confidence": float(confidence),
            "center_bottom_x": int(round((center_bottom + roi_left) * to_full_px)),
            "blue_markers": len(markers),
            "blue_mode": tag,
        })
        self._last_overlay = overlay
        return state

    def _build_white_mask(self, frame):
        """Segment PVC white U-gutter; suppress beige tile glare (higher S)."""
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        s_max = int(getattr(config, "GUTTER_WHITE_S_MAX", 55))
        v_min = int(getattr(config, "GUTTER_WHITE_V_MIN", 135))
        # Primary: bright + low saturation (PVC / painted white)
        mask = cv2.inRange(
            hsv,
            np.array([0, 0, v_min], dtype=np.uint8),
            np.array([180, s_max, 255], dtype=np.uint8),
        )
        # Overexposed white only if ALSO low-sat (tiles glare is bright but colored)
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        s = hsv[:, :, 1]
        bright = (
            (gray >= int(getattr(config, "GUTTER_WHITE_BRIGHT_V", 185)))
            & (s <= int(getattr(config, "GUTTER_WHITE_BRIGHT_S_MAX", 40)))
        ).astype(np.uint8) * 255
        mask = cv2.bitwise_or(mask, bright)
        mask = cv2.medianBlur(mask, 5)
        # Less CLOSE — closing merges trough with nearby glare patches
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8), iterations=1)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8), iterations=1)
        return mask

    def _white_row_dense_run(self, row, min_w, max_w, prefer_x=None):
        """Pick densest contiguous white run (trims shadow/glare side lobes)."""
        cols = np.flatnonzero(row > 0)
        if cols.size < min_w:
            return None
        use_dense = bool(getattr(config, "GUTTER_WHITE_USE_DENSE_RUN", True))
        if not use_dense:
            lx = int(cols[0])
            rx = int(cols[-1])
            width = rx - lx + 1
            if width < min_w or width > max_w:
                return None
            return lx, rx, width

        # Split into contiguous runs
        breaks = np.where(np.diff(cols) > 1)[0] + 1
        starts = np.concatenate(([0], breaks))
        ends = np.concatenate((breaks, [cols.size]))
        best = None
        best_score = -1.0
        for s, e in zip(starts, ends):
            run = cols[s:e]
            lx = int(run[0])
            rx = int(run[-1])
            width = rx - lx + 1
            if width < min_w or width > max_w:
                continue
            # Prefer longer runs; if tracking, prefer near locked center
            score = float(width)
            if prefer_x is not None:
                mid = 0.5 * (lx + rx)
                score -= 0.35 * abs(mid - prefer_x)
            if score > best_score:
                best_score = score
                best = (lx, rx, width)
        if best is not None:
            return best
        # Fallback: outermost span if still within max (angled thin fill)
        lx = int(cols[0])
        rx = int(cols[-1])
        width = rx - lx + 1
        if width < min_w or width > max_w:
            return None
        return lx, rx, width

    def _white_outer_edges_from_mask(self, roi_mask, prefer_x=None):
        """Per-row L/R edges of densest white run; reject shadow-side merges."""
        h, w = roi_mask.shape[:2]
        min_fill = float(getattr(config, "GUTTER_WHITE_ROW_MIN_FILL", 0.35))
        min_w = int(getattr(config, "GUTTER_WHITE_MIN_WIDTH_PX", 18))
        max_w = int(getattr(config, "GUTTER_WHITE_MAX_WIDTH_PX", 95))
        lefts, rights, ys, widths = [], [], [], []
        for y in range(h):
            run = self._white_row_dense_run(roi_mask[y], min_w, max_w, prefer_x=prefer_x)
            if run is None:
                continue
            lx, rx, width = run
            row = roi_mask[y]
            fill = float(np.count_nonzero(row[lx:rx + 1])) / float(width)
            if fill < min_fill:
                continue
            lefts.append(lx)
            rights.append(rx)
            ys.append(float(y))
            widths.append(float(width))
        if len(ys) < 8:
            return None
        return (
            np.array(lefts, dtype=np.float64),
            np.array(rights, dtype=np.float64),
            np.array(ys, dtype=np.float64),
            np.array(widths, dtype=np.float64),
        )


    def _white_refine_edges_with_dark_channel(
        self, frame, roi_left, roi_top, lefts, rights, ys, w_lo, w_hi
    ):
        """Expand lit-rim edges leftward to include adjacent dark U-channel."""
        if len(ys) < 8:
            return None
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        new_L, new_R, new_Y, new_W = [], [], [], []
        step = max(1, len(ys) // 24)
        for i in range(0, len(ys), step):
            y = int(ys[i])
            gy = y + roi_top
            if gy < 0 or gy >= gray.shape[0]:
                continue
            row = gray[gy].astype(np.float32)
            # White-band coords in full image
            wl = int(lefts[i]) + roi_left
            wr = int(rights[i]) + roi_left
            if wr <= wl + 4 or wr >= row.size - 2 or wl < 2:
                continue
            # Bright rim must actually be bright
            rim = float(row[wl:wr + 1].mean())
            if rim < 140:
                continue
            # Look LEFT of white band for dark channel (side-lit PVC)
            search0 = max(0, wl - int(w_hi * 1.2))
            left_seg = row[search0:wl]
            if left_seg.size < 8:
                continue
            dark = left_seg < 55.0
            # Prefer dark run nearest to the white band (rightmost dark run)
            best_run = None
            j = 0
            while j < dark.size:
                if not dark[j]:
                    j += 1
                    continue
                k = j + 1
                while k < dark.size and dark[k]:
                    k += 1
                if (k - j) >= 6:
                    best_run = (j, k)  # keep last (= nearest to rim)
                j = k
            if best_run is None:
                continue
            d0 = search0 + best_run[0]
            d1 = search0 + best_run[1]
            # Dark must touch / nearly touch the white band
            if wl - d1 > 20:
                continue
            lx = d0
            # Optional left bright lip
            for x in range(d0 - 1, max(0, d0 - 16) - 1, -1):
                if row[x] >= 180:
                    lx = x
                    break
            # Right edge = end of contiguous bright rim just after dark channel
            # (do NOT keep expanding into beige floor glare)
            search_hi = min(row.size - 1, d1 + int(w_hi))
            bright = np.where(row[d1: search_hi + 1] >= 185)[0]
            if bright.size == 0:
                continue
            # First bright after dark, then contiguous bright run
            b0 = d1 + int(bright[0])
            if b0 - d1 > 18:
                continue
            rx = b0
            while rx < search_hi and float(row[rx + 1]) >= 170:
                rx += 1
                if rx - lx + 1 > w_hi * 1.20:
                    break
            # Cap at white-band right if white band is the rim (not floor)
            if float(row[wl:wr + 1].mean()) >= 180:
                rx = max(rx, wr)
                # but trim if white band spilled into floor (sat-ish / mid gray)
                while rx > b0 and float(row[rx]) < 185:
                    rx -= 1
            width = rx - lx + 1
            if width < w_lo * 0.70 or width > w_hi * 1.20:
                continue
            if float(row[d0:d1].mean()) > 60:
                continue
            # Convert back to ROI coords
            new_L.append(float(lx - roi_left))
            new_R.append(float(rx - roi_left))
            new_Y.append(float(y))
            new_W.append(float(width))
        if len(new_Y) < 8:
            return None
        return (
            np.array(new_L, dtype=np.float64),
            np.array(new_R, dtype=np.float64),
            np.array(new_Y, dtype=np.float64),
            np.array(new_W, dtype=np.float64),
        )

    def _white_u_channel_row(self, gray_row, w_lo, w_hi, prefer_x=None):
        """Find PVC U on a gray row: dark channel + bright rim(s) under side light."""
        n = int(gray_row.size)
        lo = int(max(16, w_lo * 0.65))
        hi = int(min(n - 1, w_hi * 1.35))
        if n < lo + 4:
            return None
        row = gray_row.astype(np.float32)
        k = np.array([1, 2, 3, 2, 1], dtype=np.float32)
        k /= k.sum()
        sm = np.convolve(row, k, mode="same")
        dark = sm < 50.0
        # Contiguous dark runs (channel bottom / deep shadow)
        runs = []
        i = 0
        while i < n:
            if not dark[i]:
                i += 1
                continue
            j = i + 1
            while j < n and dark[j]:
                j += 1
            if 8 <= (j - i) <= int(hi * 0.90):
                runs.append((i, j))
            i = j
        if not runs:
            return None
        best = None
        best_score = -1e18
        for d0, d1 in runs:
            d_mid = 0.5 * (d0 + d1 - 1)
            if prefer_x is not None and abs(d_mid - prefer_x) > 130:
                continue
            # Bright rim to the right of dark (common under right-side light)
            r_bright = None
            b_end = None
            for x in range(d1, min(n - 1, d1 + int(hi))):
                if sm[x] >= 180:
                    r_bright = x
                    break
            if r_bright is not None:
                b_end = r_bright
                while b_end < n - 1 and sm[b_end + 1] >= 140 and (b_end + 1 - d0 + 1) <= hi:
                    b_end += 1
            l_bright = None
            for x in range(d0 - 1, max(0, d0 - int(hi)) - 1, -1):
                if sm[x] >= 180:
                    l_bright = x
                    break
            if r_bright is None and l_bright is None:
                continue
            lx = d0 if l_bright is None else l_bright
            rx = (d1 - 1) if b_end is None else b_end
            lx = min(lx, d0)
            rx = max(rx, d1 - 1)
            width = rx - lx + 1
            if width < lo or width > hi:
                continue
            mid = float(sm[d0:d1].mean())
            left_e = float(sm[lx: lx + max(2, width // 7)].mean())
            right_e = float(sm[rx - max(2, width // 7) + 1: rx + 1].mean())
            depth = max(left_e, right_e) - mid
            if depth < 40:
                continue
            bright_near = False
            if r_bright is not None and (r_bright - d1) <= 22:
                bright_near = True
            if l_bright is not None and (d0 - l_bright) <= 22:
                bright_near = True
            if not bright_near:
                continue
            score = depth * 1.5 + width * 0.5 + (50.0 - mid) * 0.3
            if prefer_x is not None:
                score -= 0.40 * abs(0.5 * (lx + rx) - prefer_x)
            if max(left_e, right_e) >= 200:
                score += 25.0
            # Prefer wider full-channel over thin rim scrap
            score += max(0.0, width - 35.0) * 1.2
            if score > best_score:
                best_score = score
                best = (lx, rx, width, depth)
        return best

    def _white_u_channel_edges_from_gray(
        self, frame, roi_left, roi_top, roi_h, roi_w, prefer_x=None, w_lo=None, w_hi=None
    ):
        """Full-ROI gray U-channel edges (works when white mask only sees lit rim)."""
        w_lo = float(w_lo if w_lo is not None else getattr(config, "GUTTER_WHITE_EXPECT_W_LO", 38))
        w_hi = float(w_hi if w_hi is not None else getattr(config, "GUTTER_WHITE_EXPECT_W_HI", 85))
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        lefts, rights, ys, widths = [], [], [], []
        # Sample every 4 rows; track with narrower search
        step_y = 4 if self._white_track_ready else 3
        for y in range(0, roi_h, step_y):
            gy = y + roi_top
            if gy < 0 or gy >= gray.shape[0]:
                continue
            row = gray[gy, roi_left: roi_left + roi_w]
            hit = self._white_u_channel_row(row, w_lo, w_hi, prefer_x=prefer_x)
            if hit is None:
                continue
            lx, rx, width, _depth = hit
            lefts.append(float(lx))
            rights.append(float(rx))
            ys.append(float(y))
            widths.append(float(width))
        if len(ys) < 10:
            return None
        return (
            np.array(lefts, dtype=np.float64),
            np.array(rights, dtype=np.float64),
            np.array(ys, dtype=np.float64),
            np.array(widths, dtype=np.float64),
        )

    def _white_u_profile_score(self, frame, roi_left, roi_top, lefts, rights, ys):
        """Score U-channel: edges brighter than middle (rejects flat tile glare)."""
        if len(ys) < 8:
            return 0.0
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        scores = []
        step = max(1, len(ys) // 12)
        for i in range(0, len(ys), step):
            y = int(ys[i]) + roi_top
            if y < 0 or y >= gray.shape[0]:
                continue
            lx = int(lefts[i]) + roi_left
            rx = int(rights[i]) + roi_left
            if rx - lx < 16:
                continue
            lx = max(0, lx)
            rx = min(gray.shape[1] - 1, rx)
            row = gray[y, lx:rx + 1].astype(np.float32)
            if row.size < 16:
                continue
            n = row.size
            edge = 0.5 * (float(row[: max(2, n // 5)].mean()) + float(row[-max(2, n // 5):].mean()))
            mid = float(row[n // 3: 2 * n // 3].mean())
            scores.append(edge - mid)
        if not scores:
            return 0.0
        return float(np.median(scores))

    def _white_region_sat(self, frame, roi_left, roi_top, lefts, rights, ys):
        """Mean HSV saturation inside fitted L/R band (tile glare is high-S)."""
        if len(ys) < 6:
            return 255.0
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        sats = []
        step = max(1, len(ys) // 10)
        for i in range(0, len(ys), step):
            y = int(ys[i]) + roi_top
            if y < 0 or y >= hsv.shape[0]:
                continue
            lx = int(lefts[i]) + roi_left
            rx = int(rights[i]) + roi_left
            if rx - lx < 10:
                continue
            lx = max(0, lx)
            rx = min(hsv.shape[1] - 1, rx)
            sats.append(float(hsv[y, lx:rx + 1, 1].mean()))
        if not sats:
            return 255.0
        return float(np.median(sats))

    def _white_is_glare(self, frame, roi_left, roi_top, lefts, rights, ys, width, y_span):
        """True if detection looks like flat beige tile glare, not PVC trough."""
        sat = self._white_region_sat(frame, roi_left, roi_top, lefts, rights, ys)
        u = self._white_u_profile_score(frame, roi_left, roi_top, lefts, rights, ys)
        sat_max = float(getattr(config, "GUTTER_WHITE_MAX_REGION_SAT", 58))
        min_u = float(getattr(config, "GUTTER_WHITE_MIN_U_SCORE", 5.0))
        # Flat glare / grout-in-glare: no U-channel (edges darker or flat)
        if u < min_u:
            return True, sat, u
        # Strong U-channel (dark trough + bright rim) is never glare, even if
        # shadow pixels inside the band have high HSV saturation.
        if u >= min_u * 3.0:
            return False, sat, u
        # Beige tile glare: high saturation. PVC trough: low sat.
        if sat > sat_max:
            return True, sat, u
        # Flat bright patch with short span and no U shape
        min_good = float(getattr(config, "GUTTER_WHITE_MIN_GOOD_SPAN_PX", 140))
        if y_span < min_good * 0.75 and u < float(getattr(config, "GUTTER_WHITE_MIN_U_FOR_SHORT", 5.0)):
            return True, sat, u
        # Very wide + high-ish sat = glare merge
        w_hi = float(getattr(config, "GUTTER_WHITE_EXPECT_W_HI", 85))
        if width > w_hi * 1.15 and sat > sat_max * 0.85:
            return True, sat, u
        return False, sat, u

    def _white_edges_best_u(
        self, frame, roi_left, roi_top, blob_mask, prefer_seeds, w_lo, w_hi
    ):
        """Try several prefer_x seeds; keep the long trough-like band with best U."""
        best = None
        best_score = -1e18
        band = int(getattr(config, "GUTTER_WHITE_BAND_HALF_PX", 70))
        min_u = float(getattr(config, "GUTTER_WHITE_MIN_U_SCORE", 5.0))
        min_good = float(getattr(config, "GUTTER_WHITE_MIN_GOOD_SPAN_PX", 160))
        h, w = blob_mask.shape[:2]
        seeds = []
        for px in prefer_seeds:
            if px is None:
                continue
            seeds.append(float(px))
        # Scan across blob columns so merged glare+trough still finds the U channel
        cols = np.flatnonzero(blob_mask.max(axis=0) > 0)
        if cols.size:
            x0 = int(cols[0])
            x1 = int(cols[-1])
            step = max(20, band // 3)
            for x in range(x0 + band // 2, x1 - band // 2 + 1, step):
                seeds.append(float(x))
        # Dedup
        uniq = []
        for s in seeds:
            if all(abs(s - u0) > 10 for u0 in uniq):
                uniq.append(s)
        cx_roi = float(self.cx - roi_left)
        expect_w = 0.5 * (w_lo + w_hi)
        for prefer_x in uniq:
            x0 = max(0, int(prefer_x - band))
            x1 = min(w, int(prefer_x + band))
            band_mask = np.zeros_like(blob_mask)
            band_mask[:, x0:x1] = blob_mask[:, x0:x1]
            edges = self._white_outer_edges_from_mask(band_mask, prefer_x=prefer_x)
            if edges is None:
                continue
            lefts, rights, ys, widths = edges
            med_w = float(np.median(widths))
            y_span = float(ys.max() - ys.min())
            if med_w < w_lo * 0.55 or med_w > w_hi * 1.35:
                continue
            if y_span < min_good * 0.50:
                continue
            u = self._white_u_profile_score(frame, roi_left, roi_top, lefts, rights, ys)
            mid = float(np.median(0.5 * (lefts + rights)))
            # U dominates: true trough U≈20-45, glare/grout ≤0, lit-rim false ~10-20
            # Span is secondary — don't let a long glare band beat a shorter trough.
            score = (
                u * 55.0
                + min(y_span, 320.0) * 1.2
                - abs(med_w - expect_w) * 6.0
                - abs(mid - cx_roi) * 0.55
            )
            if u < min_u:
                score -= 1200.0
            # Far from camera center needs stronger U (first-lock glare trap)
            if abs(mid - cx_roi) > 120 and u < min_u * 3.0:
                score -= 400.0
            if score > best_score:
                best_score = score
                best = (edges, u, med_w, y_span, mid)
        return best

    def _detect_seg_gutter(self, frame):
        """YOLO-seg gutter mask → centerline offset for FC."""
        now = time.time()
        state = {
            "valid": False,
            "offset_px": 0,
            "offset_cm": 0.0,
            "angle_deg": 0.0,
            "gutter_width_px": 0,
            "confidence": 0.0,
            "timestamp": now,
            "mode": "seg",
        }
        overlay = frame.copy()
        cv2.line(overlay, (self.cx, 0), (self.cx, self.height - 1), (0, 255, 0), 2)

        if self._seg_infer is None:
            try:
                from seg_gutter.gutter_seg import GutterSegInfer
            except ImportError:
                sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
                from seg_gutter.gutter_seg import GutterSegInfer
            weights = getattr(config, "GUTTER_SEG_WEIGHTS", "")
            self._seg_infer = GutterSegInfer(
                weights=weights,
                conf=float(getattr(config, "GUTTER_SEG_CONF", 0.25)),
                imgsz=int(getattr(config, "GUTTER_SEG_IMGSZ", 640)),
            )

        try:
            from seg_gutter.gutter_seg import mask_to_centerline
        except ImportError:
            from seg_gutter.gutter_seg import mask_to_centerline  # noqa: F401

        try:
            mask, conf, box = self._seg_infer.predict_mask(frame)
        except FileNotFoundError as e:
            _overlay_put_text(overlay, f"SEG no weights: {e}", (12, 28), 0.45, (0, 128, 255), 2)
            self._last_overlay = overlay
            return state
        except Exception as e:
            _overlay_put_text(overlay, f"SEG err: {type(e).__name__}", (12, 28), 0.50, (0, 128, 255), 2)
            self._last_overlay = overlay
            return state

        if mask is None:
            self._seg_miss += 1
            if self._seg_off_ready and self._seg_miss <= int(getattr(config, "GUTTER_WHITE_MAX_HOLD_FRAMES", 5)):
                offset_px = float(self._smooth_offset_px)
                state.update({
                    "valid": True,
                    "offset_px": int(round(offset_px)),
                    "offset_cm": float(offset_px / max(float(getattr(config, "PIXELS_PER_CM", 5.0)), 1e-6)),
                    "angle_deg": float(self._seg_angle_deg),
                    "gutter_width_px": int(round(self._seg_width_px)),
                    "confidence": 0.35,
                    "blue_mode": "SEG_HOLD",
                    "jump_hold": True,
                })
                _overlay_put_text(
                    overlay,
                    f"SEG HOLD off={state['offset_px']}px",
                    (12, 28), 0.55, (0, 200, 255), 2,
                )
                self._last_overlay = overlay
                self._last_state = dict(state)
                return state
            _overlay_put_text(overlay, "SEG no mask", (12, 28), 0.55, (0, 128, 255), 2)
            self._last_overlay = overlay
            return state

        # Prefer real seg-mask centerline (correct when camera is tilted).
        # Classical white/U refine only as backup for near-vertical flight views.
        geom = mask_to_centerline(
            mask,
            min_area=float(getattr(config, "GUTTER_SEG_MIN_AREA", 800)),
        )
        if geom is not None and abs(float(geom[4])) < 12.0 and box is not None and hasattr(
            self, "_white_u_channel_edges_from_gray"
        ):
            x1, y1, x2, y2 = [int(v) for v in box[:4]]
            x1, y1 = max(0, x1), max(0, y1)
            x2, y2 = min(self.width, x2), min(self.height, y2)
            prefer = 0.5 * (x1 + x2) - float(self.roi_left)
            try:
                gray_edges = self._white_u_channel_edges_from_gray(
                    frame,
                    self.roi_left,
                    self.roi_top,
                    self.roi_bottom - self.roi_top,
                    self.roi_right - self.roi_left,
                    prefer_x=prefer,
                    w_lo=float(getattr(config, "GUTTER_WHITE_EXPECT_W_LO", 38)),
                    w_hi=float(getattr(config, "GUTTER_WHITE_EXPECT_W_HI", 85)),
                )
            except Exception:
                gray_edges = None
            if gray_edges is not None:
                gL, gR, gY, gW = gray_edges
                mids = 0.5 * (gL + gR) + self.roi_left
                keep = (mids >= x1 - 20) & (mids <= x2 + 20)
                if int(keep.sum()) >= 12:
                    gL, gR, gY, gW = gL[keep], gR[keep], gY[keep], gW[keep]
                    mids2 = 0.5 * (gL + gR)
                    ang = float(np.degrees(np.arctan(np.polyfit(gY, mids2, 1)[0])))
                    if abs(ang) < 15.0:
                        geom = (gL + self.roi_left, gR + self.roi_left, gY + self.roi_top, gW, ang)

        if geom is None:
            # fallback: box geometric center
            x1, y1, x2, y2 = [float(v) for v in box[:4]]
            center_x = 0.5 * (x1 + x2)
            width = max(40.0, min(90.0, (x2 - x1) * 0.25))
            angle_deg = 0.0
            lefts = np.array([center_x - width * 0.5, center_x - width * 0.5])
            rights = np.array([center_x + width * 0.5, center_x + width * 0.5])
            ys = np.array([y1, y2], dtype=np.float64)
            widths = np.array([width, width])
            geom = (lefts, rights, ys, widths, angle_deg)

        lefts, rights, ys, widths, angle_deg = geom
        mids = 0.5 * (lefts + rights)
        # Flight offset: use near-camera band (lower image), not tip which is often incomplete
        y_lo = float(np.percentile(ys, 45))
        y_hi = float(np.percentile(ys, 90))
        band = (ys >= y_lo) & (ys <= y_hi)
        if int(band.sum()) < 6:
            band = ys >= float(np.percentile(ys, 40))
        center_x = float(np.median(mids[band]))
        width = float(np.median(widths[band]))
        y_bot = float(np.median(ys[band]))
        geom_offset = center_x - float(self.cx)

        # Draw mask tint + oriented box
        tint = overlay.copy()
        tint[mask > 0] = (0, 180, 255)
        overlay = cv2.addWeighted(overlay, 0.72, tint, 0.28, 0)
        ys_m, xs_m = np.where(mask > 0)
        if xs_m.size >= 40:
            rect = cv2.minAreaRect(
                np.column_stack([xs_m.astype(np.float32), ys_m.astype(np.float32)])
            )
            box_pts = cv2.boxPoints(rect).astype(np.int32)
            cv2.drawContours(overlay, [box_pts], 0, (255, 180, 0), 2)

        # Smooth centerline (robust polyfit on inliers) — no jagged polyline
        if len(ys) >= 6:
            mids_f = mids.copy()
            coef = np.polyfit(ys, mids_f, 1)
            pred = np.polyval(coef, ys)
            resid = np.abs(mids_f - pred)
            thr = max(8.0, float(np.median(resid)) * 2.5)
            inlier = resid <= thr
            if int(inlier.sum()) >= 6:
                coef = np.polyfit(ys[inlier], mids_f[inlier], 1)
                lc = np.polyfit(ys[inlier], lefts[inlier], 1)
                rc = np.polyfit(ys[inlier], rights[inlier], 1)
            else:
                lc = np.polyfit(ys, lefts, 1)
                rc = np.polyfit(ys, rights, 1)
            y0, y1 = int(ys.min()), int(ys.max())
            cv2.line(
                overlay,
                (int(np.polyval(lc, y0)), y0),
                (int(np.polyval(lc, y1)), y1),
                (0, 255, 255),
                2,
            )
            cv2.line(
                overlay,
                (int(np.polyval(rc, y0)), y0),
                (int(np.polyval(rc, y1)), y1),
                (0, 255, 255),
                2,
            )
            cv2.line(
                overlay,
                (int(np.polyval(coef, y0)), y0),
                (int(np.polyval(coef, y1)), y1),
                (0, 0, 255),
                3,
            )
            # Keep FC center on fitted line at near-band y (smoother than raw median)
            center_x = float(np.polyval(coef, y_bot))
            geom_offset = center_x - float(self.cx)
        cb_x = int(round(center_x))
        cv2.circle(overlay, (cb_x, int(y_bot)), 7, (0, 0, 255), -1)
        cv2.circle(overlay, (self.cx, int(y_bot)), 9, (0, 255, 0), 2)

        a = float(getattr(config, "GUTTER_SEG_SMOOTH_ALPHA", 0.40))
        step = float(getattr(config, "GUTTER_SEG_MAX_OFFSET_JUMP_PX", 28))
        if not self._seg_off_ready:
            self._smooth_offset_px = geom_offset
            self._seg_center_px = center_x
            self._seg_width_px = width
            self._seg_angle_deg = angle_deg
            self._seg_off_ready = True
        else:
            d = geom_offset - self._smooth_offset_px
            if abs(d) > step:
                geom_offset = self._smooth_offset_px + step * (1.0 if d > 0 else -1.0)
            self._smooth_offset_px = a * geom_offset + (1.0 - a) * self._smooth_offset_px
            self._seg_center_px = a * center_x + (1.0 - a) * self._seg_center_px
            self._seg_width_px = a * width + (1.0 - a) * self._seg_width_px
            self._seg_angle_deg = a * angle_deg + (1.0 - a) * self._seg_angle_deg
        self._seg_miss = 0
        offset_px = float(self._smooth_offset_px)
        ang_out = float(self._seg_angle_deg)

        state.update({
            "valid": True,
            "offset_px": int(round(offset_px)),
            "offset_cm": float(offset_px / max(float(getattr(config, "PIXELS_PER_CM", 5.0)), 1e-6)),
            "angle_deg": float(ang_out),
            "gutter_width_px": int(round(self._seg_width_px)),
            "confidence": float(conf),
            "center_bottom_x": cb_x,
            "blue_mode": "SEG",
        })
        _overlay_put_text(
            overlay,
            f"SEG off={state['offset_px']}px ang={ang_out:+.1f} "
            f"w={state['gutter_width_px']} conf={conf:.2f}",
            (12, 28), 0.58, (0, 255, 255), 2,
        )
        _overlay_put_text(
            overlay,
            "green=cam  yellow=edges  red=mid  orange=mask/OBB",
            (12, 52), 0.45, (180, 180, 180), 1,
        )
        self._last_overlay = overlay
        self._last_state = dict(state)
        return state

    def _detect_white_gutter(self, frame):
        """White PVC U-gutter: white mask → outer edges → mid-line center/angle."""
        now = time.time()
        state = {
            "valid": False,
            "offset_px": 0,
            "offset_cm": 0.0,
            "angle_deg": 0.0,
            "gutter_width_px": 0,
            "confidence": 0.0,
            "timestamp": now,
            "mode": "white",
        }
        mask = self._build_white_mask(frame)
        self._last_mask = mask
        roi_top, roi_bottom = self.roi_top, self.roi_bottom
        roi_left, roi_right = self.roi_left, self.roi_right
        roi_mask = mask[roi_top:roi_bottom, roi_left:roi_right]
        overlay = frame.copy()
        cv2.rectangle(
            overlay,
            (roi_left, roi_top),
            (roi_right - 1, roi_bottom - 1),
            (255, 180, 0),
            1,
        )
        cv2.line(overlay, (self.cx, roi_top), (self.cx, roi_bottom - 1), (0, 255, 0), 2)

        contours, _ = cv2.findContours(roi_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        min_area = float(getattr(config, "GUTTER_WHITE_MIN_AREA", 800))
        min_h = int(getattr(config, "GUTTER_WHITE_MIN_HEIGHT_PX", 60))
        # Floor glare spots are round/fat; trough is elongated
        min_aspect = float(getattr(config, "GUTTER_WHITE_MIN_ASPECT", 2.0))
        max_circ = float(getattr(config, "GUTTER_WHITE_MAX_CIRCULARITY", 0.55))
        w_lo = float(getattr(config, "GUTTER_WHITE_EXPECT_W_LO", 38))
        w_hi = float(getattr(config, "GUTTER_WHITE_EXPECT_W_HI", 85))
        best = None
        best_score = -1.0
        elongated = []  # keep strong trough candidates for final pick
        for c in contours:
            area = float(cv2.contourArea(c))
            if area < min_area:
                continue
            x, y, bw, bh = cv2.boundingRect(c)
            rect = cv2.minAreaRect(c)
            rw, rh = float(rect[1][0]), float(rect[1][1])
            long_side = max(rw, rh, 1.0)
            short_side = max(min(rw, rh), 1.0)
            aspect = long_side / short_side
            peri = float(cv2.arcLength(c, True))
            circ = (4.0 * np.pi * area / (peri * peri)) if peri > 1 else 1.0
            # Circular / blob glare (lamp reflection) — never a trough
            if circ > max_circ and aspect < 2.2:
                continue
            if long_side < min_h and bh < min_h:
                continue
            min_bh = int(getattr(config, "GUTTER_WHITE_MIN_SPAN_PX", 70))
            # Short fat patch = glare; require real length
            if not self._white_track_ready:
                if long_side < float(getattr(config, "GUTTER_WHITE_MIN_LONG_PX", 140)):
                    continue
                if aspect < min_aspect and bh / max(bw, 1) < min_aspect:
                    continue
            else:
                if bh < min_bh * 0.35 and long_side < min_bh * 0.60:
                    continue
                if aspect < 1.35 and bh / max(bw, 1) < 1.35:
                    continue
            cx_blob = x + bw * 0.5
            if short_side < w_lo * 0.50:
                continue
            # Fat merged glare+floor blobs are OK as carriers — U-scan peels trough later
            fat_mult = float(getattr(config, "GUTTER_WHITE_FAT_SHORT_MULT", 1.25))
            is_fat = short_side > w_hi * fat_mult or bw > w_hi * 1.8
            if short_side > w_hi * 3.5 and not is_fat:
                continue
            search = float(getattr(config, "GUTTER_WHITE_TRACK_SEARCH_PX", 140))
            if self._white_track_ready:
                if abs(cx_blob - (self._white_center_px - roi_left)) > search:
                    continue
            # Corner glare penalty (bottom-right lamp blob in flight video)
            corner_pen = 0.0
            margin = int(getattr(config, "GUTTER_WHITE_CORNER_MARGIN_PX", 80))
            if x < margin or x + bw > (roi_right - roi_left) - margin:
                if bh < 160 or aspect < 2.5:
                    corner_pen += 400.0
            if y + bh > (roi_bottom - roi_top) - margin and aspect < 2.5:
                corner_pen += 350.0
            # Far-right short patches (grout-in-glare) — heavy penalty on first lock
            if not self._white_track_ready:
                if cx_blob + roi_left > self.width * 0.72 and aspect < 3.5:
                    corner_pen += 600.0
                if short_side > w_hi * 1.6 and aspect < 2.5:
                    corner_pen += 500.0
            center_pen = abs(cx_blob - (self.cx - roi_left)) * 0.05
            track_pen = 0.0
            width_pen = 0.0
            if short_side < w_lo:
                width_pen += (w_lo - short_side) * 6.0
            elif short_side > w_hi and not is_fat:
                width_pen += (short_side - w_hi) * 12.0
            elif is_fat:
                # Prefer elongated trough-shaped carriers over round glare blobs
                width_pen += (short_side - w_hi) * 4.0
            # Elongation dominates score — trough always beats round glare
            aspect_bonus = min(aspect, 10.0) * 120.0
            length_bonus = long_side * 6.0 + bh * 4.0
            circ_pen = max(0.0, circ - 0.35) * 800.0
            if self._white_track_ready:
                track_pen = abs(cx_blob - (self._white_center_px - roi_left)) * 1.20
                if self._white_width_px > 1:
                    width_pen += abs(short_side - self._white_width_px) * 3.0
            score = (
                area * 0.08 + length_bonus + aspect_bonus
                - center_pen - track_pen - width_pen - circ_pen - corner_pen
            )
            cand = (c, x, y, bw, bh, area, short_side, aspect, circ, score, is_fat)
            if aspect >= 2.0 and long_side >= 120:
                elongated.append(cand)
            if score > best_score:
                best_score = score
                best = cand

        # If any clearly elongated trough exists, never keep a fat glare blob
        if elongated:
            elongated.sort(key=lambda t: t[9], reverse=True)
            top = elongated[0]
            if best is None or best[7] < 2.0 or (best[7] < 2.5 and top[7] >= 2.5):
                best = top
            # Prefer thinner elongated trough over fat merged blob when both exist
            if best is not None and best[10] and top[7] >= 3.0 and top[6] <= w_hi * 1.2:
                best = top
        if best is not None:
            best = best[:7]  # drop aspect/circ/score/is_fat for downstream unpack

        # No good contour: recover trough via U-scored bands across full ROI
        _band_edges = None
        if best is None:
            picked = self._white_edges_best_u(
                frame,
                roi_left,
                roi_top,
                roi_mask,
                prefer_seeds=[
                    float(self._white_center_px - roi_left) if self._white_track_ready else None,
                    float(self.cx - roi_left),
                ],
                w_lo=w_lo,
                w_hi=w_hi,
            )
            if picked is not None:
                edges_try, u_try, med_w, y_span0, mid = picked
                min_u = float(getattr(config, "GUTTER_WHITE_MIN_U_SCORE", 5.0))
                if u_try >= min_u and y_span0 >= float(
                    getattr(config, "GUTTER_WHITE_MIN_GOOD_SPAN_PX", 140)
                ) * 0.7:
                    _L, _R, _Y, _W = edges_try
                    bx = int(np.median(_L))
                    bw = int(max(np.median(_R) - np.median(_L), 1))
                    by = int(_Y.min())
                    bh = int(max(_Y.max() - _Y.min(), 1))
                    best = (None, bx, by, bw, bh, float(bw * bh), float(med_w))
                    _band_edges = edges_try
            if best is None:
                # Gray U-channel recovery when white mask is empty / glare-only
                prefer = (
                    float(self._white_center_px - roi_left)
                    if self._white_track_ready
                    else float(self.cx - roi_left)
                )
                gray_edges = self._white_u_channel_edges_from_gray(
                    frame,
                    roi_left,
                    roi_top,
                    roi_mask.shape[0],
                    roi_mask.shape[1],
                    prefer_x=prefer,
                    w_lo=w_lo,
                    w_hi=w_hi,
                )
                if gray_edges is not None:
                    _L, _R, _Y, _W = gray_edges
                    g_u = self._white_u_profile_score(frame, roi_left, roi_top, _L, _R, _Y)
                    med_w = float(np.median(_W))
                    y_span0 = float(_Y.max() - _Y.min())
                    if (
                        g_u >= float(getattr(config, "GUTTER_WHITE_MIN_U_SCORE", 5.0))
                        and y_span0 >= 90
                        and w_lo * 0.55 <= med_w <= w_hi * 1.35
                    ):
                        bx = int(np.median(_L))
                        bw = int(max(np.median(_R) - np.median(_L), 1))
                        by = int(_Y.min())
                        bh = int(max(_Y.max() - _Y.min(), 1))
                        best = (None, bx, by, bw, bh, float(bw * bh), float(med_w))
                        _band_edges = gray_edges
                        self._white_last_u = float(g_u)

        if best is None:
            self._white_miss += 1
            self._white_lock_streak = 0
            self._white_pending = None
            if self._white_miss >= getattr(config, "GUTTER_TRACK_RESET_MISSES", 12):
                self._white_track_ready = False
                self._white_off_ready = False
            if self._white_track_ready and getattr(self, "_white_off_ready", False):
                self._white_hold_streak = getattr(self, "_white_hold_streak", 0) + 1
                max_hold = int(getattr(config, "GUTTER_WHITE_MAX_HOLD_FRAMES", 5))
                if self._white_hold_streak <= max_hold:
                    offset_px = float(self._smooth_offset_px)
                    ang_out = float(self._white_angle_deg)
                    state.update({
                        "valid": True,
                        "offset_px": int(round(offset_px)),
                        "offset_cm": float(offset_px / max(float(getattr(config, "PIXELS_PER_CM", 5.0)), 1e-6)),
                        "angle_deg": float(ang_out),
                        "gutter_width_px": int(round(self._white_width_px)),
                        "confidence": 0.40,
                        "center_bottom_x": int(round(self._white_center_px)),
                        "blue_mode": "WHITE_HOLD",
                        "jump_hold": True,
                    })
                    _overlay_put_text(
                        overlay,
                        f"WHITE HOLD off={state['offset_px']}px (miss)",
                        (12, 28), 0.55, (0, 200, 255), 2,
                    )
                    self._last_overlay = overlay
                    self._last_state = dict(state)
                    return state
                self._white_track_ready = False
                self._white_off_ready = False
                self._white_hold_streak = 0
            self._last_overlay = overlay
            return state

        _c, bx, by, bw, bh, area, short_side = best
        if _band_edges is not None:
            edges = _band_edges
        else:
            blob_mask = np.zeros_like(roi_mask)
            if _c is not None:
                cv2.drawContours(blob_mask, [_c], -1, 255, -1)
                blob_mask = cv2.dilate(blob_mask, np.ones((3, 3), np.uint8), iterations=1)
            else:
                blob_mask = roi_mask.copy()
            prefer_x = None
            if self._white_track_ready:
                prefer_x = float(self._white_center_px - roi_left)
            elif abs((bx + bw * 0.5) - (self.cx - roi_left)) < 180:
                prefer_x = float(bx + bw * 0.5)

            fat_mult = float(getattr(config, "GUTTER_WHITE_FAT_SHORT_MULT", 1.25))
            # Always U-scan: white mask often keeps only the lit rim; dense-run
            # alone locks onto glare/grout. U-profile peels the real trough.
            scan_mask = cv2.bitwise_or(blob_mask, roi_mask)
            seeds = [
                prefer_x,
                float(bx + bw * 0.5),
                float(self.cx - roi_left),
            ]
            if self._white_track_ready:
                seeds.insert(0, float(self._white_center_px - roi_left))
            picked = self._white_edges_best_u(
                frame, roi_left, roi_top, scan_mask, seeds, w_lo, w_hi
            )
            edges = None
            u_pick = -999.0
            if picked is not None:
                edges, u_pick, _, _, _ = picked
                min_u = float(getattr(config, "GUTTER_WHITE_MIN_U_SCORE", 5.0))
                if u_pick < min_u and not self._white_track_ready:
                    edges = None
            # Gray U when white path missing or looks like lit-rim / far lock
            need_gray = edges is None or (not self._white_track_ready)
            if edges is not None:
                eL, eR, eY, eW = edges
                e_mid = float(np.median(0.5 * (eL + eR)))
                e_off = abs(e_mid - (self.cx - roi_left))
                e_w = float(np.median(eW))
                if e_off > 40:
                    need_gray = True
                if e_w < w_lo * 1.05 and u_pick < 35:
                    need_gray = True
            if need_gray:
                prefer_gray = prefer_x if prefer_x is not None else float(self.cx - roi_left)
                if self._white_track_ready:
                    prefer_gray = float(self._white_center_px - roi_left)
                gray_edges = self._white_u_channel_edges_from_gray(
                    frame,
                    roi_left,
                    roi_top,
                    roi_mask.shape[0],
                    roi_mask.shape[1],
                    prefer_x=prefer_gray,
                    w_lo=w_lo,
                    w_hi=w_hi,
                )
                if gray_edges is not None:
                    gL, gR, gY, gW = gray_edges
                    g_u = self._white_u_profile_score(frame, roi_left, roi_top, gL, gR, gY)
                    g_mid = float(np.median(0.5 * (gL + gR)))
                    g_span = float(gY.max() - gY.min())
                    g_w = float(np.median(gW))
                    use_gray = False
                    if edges is None and g_u >= float(getattr(config, "GUTTER_WHITE_MIN_U_SCORE", 5.0)):
                        use_gray = True
                    elif edges is not None:
                        eL, eR, eY, eW = edges
                        e_mid = float(np.median(0.5 * (eL + eR)))
                        if g_u > u_pick + 4.0 and g_span >= 90:
                            use_gray = True
                        elif g_u >= 15 and abs(g_mid - (self.cx - roi_left)) + 30 < abs(
                            e_mid - (self.cx - roi_left)
                        ):
                            use_gray = True
                    if use_gray and w_lo * 0.55 <= g_w <= w_hi * 1.35 and g_span >= 80:
                        edges = gray_edges
                        u_pick = g_u
            if edges is None and prefer_x is not None:
                band = int(getattr(config, "GUTTER_WHITE_BAND_HALF_PX", 70))
                x0 = max(0, int(prefer_x - band))
                x1 = min(blob_mask.shape[1], int(prefer_x + band))
                band_mask = np.zeros_like(blob_mask)
                band_mask[:, x0:x1] = cv2.bitwise_or(blob_mask[:, x0:x1], roi_mask[:, x0:x1])
                edges = self._white_outer_edges_from_mask(band_mask, prefer_x=prefer_x)
            if edges is None:
                edges = self._white_outer_edges_from_mask(blob_mask, prefer_x=prefer_x)
            if edges is None:
                self._white_miss += 1
                self._last_overlay = overlay
                return state
            # Stash U so strong trough can snap past rate-limit
            self._white_last_u = float(u_pick)

        # Expand lit-rim white edges to full dark-channel + bright rim
        self._white_used_refine = False
        refined = self._white_refine_edges_with_dark_channel(
            frame, roi_left, roi_top, edges[0], edges[1], edges[2], w_lo, w_hi
        )
        if refined is not None:
            rL, rR, rY, rW = refined
            r_w = float(np.median(rW))
            e_w = float(np.median(edges[3]))
            # Always prefer refined when it is meaningfully wider (full channel)
            if r_w >= e_w + 6 or r_w >= w_lo * 0.85:
                edges = refined
                self._white_used_refine = True
                self._white_last_u = max(
                    float(getattr(self, "_white_last_u", 0.0)),
                    self._white_u_profile_score(frame, roi_left, roi_top, rL, rR, rY),
                )

        lefts, rights, ys, widths = edges
        mids = 0.5 * (lefts + rights)

        left_coef = right_coef = mid_coef = None
        if len(ys) >= 6:
            left_coef = np.polyfit(ys, lefts, 1)
            right_coef = np.polyfit(ys, rights, 1)
            mid_coef = np.polyfit(ys, mids, 1)
            angle_deg = float(np.degrees(np.arctan(mid_coef[0])))
        else:
            angle_deg = 0.0

        y_bot = float(np.percentile(ys, 50))  # mid-height; 75% pulls diagonal trough right
        if mid_coef is not None and getattr(config, "GUTTER_WHITE_USE_FIT_CENTER", True):
            left_bot = float(np.polyval(left_coef, y_bot))
            right_bot = float(np.polyval(right_coef, y_bot))
            width = max(right_bot - left_bot, 1.0)
            center_roi = 0.5 * (left_bot + right_bot)
        else:
            bot = ys >= np.percentile(ys, 35)
            left_bot = float(np.median(lefts[bot]))
            right_bot = float(np.median(rights[bot]))
            width = right_bot - left_bot
            center_roi = 0.5 * (left_bot + right_bot)
        # Prefer median mid when fit is steep (bottom sample biases diagonal)
        if mid_coef is not None and abs(angle_deg) > 12.0:
            center_roi = float(np.median(mids))
            width = float(np.median(widths))
            left_bot = center_roi - 0.5 * width
            right_bot = center_roi + 0.5 * width
        center_full = center_roi + roi_left
        med_w = float(np.median(widths))

        # Vertical span of fitted edges (reject tiny corner false locks)
        y_span = float(ys.max() - ys.min()) if len(ys) else 0.0
        min_span = float(getattr(config, "GUTTER_WHITE_MIN_SPAN_PX", 70))
        span_bad = y_span < min_span

        glare, sat_mean, u_score = self._white_is_glare(
            frame, roi_left, roi_top, lefts, rights, ys, width, y_span
        )
        # Shape glare: short patch (circular lamp reflection) even if low-sat white
        min_good = float(getattr(config, "GUTTER_WHITE_MIN_GOOD_SPAN_PX", 140))
        mid_x_full = float(center_full)
        if (not glare) and y_span < min_good:
            if abs(angle_deg) < 10.0 and width >= 45:
                glare = True
                sat_mean = max(sat_mean, 99.0)
            elif mid_x_full > self.width - 110 or mid_x_full < 110:
                glare = True
                sat_mean = max(sat_mean, 99.0)
            elif float(ys.max()) + roi_top > self.height - 90:
                glare = True
                sat_mean = max(sat_mean, 99.0)
        if glare:
            # Do not undo a successful dark-channel refine with glare rescue
            if getattr(self, "_white_used_refine", False) and float(
                getattr(self, "_white_last_u", 0.0)
            ) >= float(getattr(config, "GUTTER_WHITE_MIN_U_SCORE", 5.0)) * 2.0:
                glare = False
        if glare:
            # Current edges are flat glare/grout — try to peel real U-trough from ROI
            min_u = float(getattr(config, "GUTTER_WHITE_MIN_U_SCORE", 5.0))
            rescued = self._white_edges_best_u(
                frame,
                roi_left,
                roi_top,
                roi_mask,
                prefer_seeds=[
                    float(self._white_center_px - roi_left) if self._white_track_ready else None,
                    float(self.cx - roi_left),
                    float(center_roi),
                ],
                w_lo=w_lo,
                w_hi=w_hi,
            )
            if rescued is not None and rescued[1] >= min_u:
                edges, u_score, med_w, y_span, _ = rescued
                self._white_last_u = float(u_score)
                lefts, rights, ys, widths = edges
                mids = 0.5 * (lefts + rights)
                left_coef = right_coef = mid_coef = None
                if len(ys) >= 6:
                    left_coef = np.polyfit(ys, lefts, 1)
                    right_coef = np.polyfit(ys, rights, 1)
                    mid_coef = np.polyfit(ys, mids, 1)
                    angle_deg = float(np.degrees(np.arctan(mid_coef[0])))
                else:
                    angle_deg = 0.0
                y_bot = float(np.percentile(ys, 50))
                if mid_coef is not None and getattr(config, "GUTTER_WHITE_USE_FIT_CENTER", True):
                    left_bot = float(np.polyval(left_coef, y_bot))
                    right_bot = float(np.polyval(right_coef, y_bot))
                    width = max(right_bot - left_bot, 1.0)
                    center_roi = 0.5 * (left_bot + right_bot)
                else:
                    bot = ys >= np.percentile(ys, 35)
                    left_bot = float(np.median(lefts[bot]))
                    right_bot = float(np.median(rights[bot]))
                    width = right_bot - left_bot
                    center_roi = 0.5 * (left_bot + right_bot)
                if mid_coef is not None and abs(angle_deg) > 12.0:
                    center_roi = float(np.median(mids))
                    width = float(np.median(widths))
                    left_bot = center_roi - 0.5 * width
                    right_bot = center_roi + 0.5 * width
                center_full = center_roi + roi_left
                med_w = float(np.median(widths))
                y_span = float(ys.max() - ys.min()) if len(ys) else 0.0
                span_bad = y_span < min_span
                glare = False
                sat_mean = self._white_region_sat(
                    frame, roi_left, roi_top, lefts, rights, ys
                )
            else:
                # Do not lock / update on beige tile glare
                if self._white_track_ready and getattr(self, "_white_off_ready", False):
                    self._white_hold_streak = getattr(self, "_white_hold_streak", 0) + 1
                    max_hold = int(getattr(config, "GUTTER_WHITE_MAX_HOLD_FRAMES", 5))
                    if self._white_hold_streak <= max_hold:
                        offset_px = float(self._smooth_offset_px)
                        ang_out = float(self._white_angle_deg)
                        state.update({
                            "valid": True,
                            "offset_px": int(round(offset_px)),
                            "offset_cm": float(offset_px / max(float(getattr(config, "PIXELS_PER_CM", 5.0)), 1e-6)),
                            "angle_deg": float(ang_out),
                            "gutter_width_px": int(round(self._white_width_px)),
                            "confidence": 0.30,
                            "blue_mode": "WHITE_HOLD",
                            "jump_hold": True,
                        })
                        _overlay_put_text(
                            overlay,
                            f"WHITE HOLD (glare u={u_score:.0f})",
                            (12, 28), 0.55, (0, 200, 255), 2,
                        )
                        self._last_overlay = overlay
                        self._last_state = dict(state)
                        return state
                    self._white_track_ready = False
                    self._white_off_ready = False
                    self._white_hold_streak = 0
                _overlay_put_text(
                    overlay,
                    f"WHITE REJECT glare sat={sat_mean:.0f} u={u_score:.0f}",
                    (12, 28), 0.55, (0, 128, 255), 2,
                )
                self._last_overlay = overlay
                return state

        hard_max = float(getattr(config, "GUTTER_WHITE_HARD_MAX_WIDTH_PX", 100))
        w_lock = float(getattr(config, "GUTTER_WHITE_WIDTH_LOCK_PX", 18))
        width_spike = bool(width > hard_max or med_w > hard_max or width < w_lo * 0.40)
        if width < w_lo * 0.65 or width > w_hi * 1.30:
            width_spike = True
        if self._white_track_ready and self._white_width_px > 1:
            rel = width / self._white_width_px
            if abs(width - self._white_width_px) > w_lock * 1.5 or rel < 0.55 or rel > 1.50:
                width_spike = True
            elif abs(width - self._white_width_px) > w_lock:
                width = 0.55 * self._white_width_px + 0.45 * width

        max_abs_ang = float(getattr(config, "GUTTER_WHITE_MAX_ABS_ANGLE_DEG", 42.0))
        angle_bad = abs(angle_deg) > max_abs_ang
        # Only reject short+steep patches (tile corner), not long diagonal trough
        if y_span < 100 and abs(angle_deg) > 32.0:
            angle_bad = True
        if self._white_track_ready:
            dang = abs(angle_deg - self._white_angle_deg)
            if dang > float(getattr(config, "GUTTER_WHITE_MAX_ANGLE_JUMP_DEG", 10.0)) * 2.5:
                angle_bad = True

        # Draw raw geometry for debug
        y0 = int(ys.min()) + roi_top
        y1 = int(ys.max()) + roi_top
        if left_coef is not None and right_coef is not None and mid_coef is not None:
            lx0 = int(round(np.polyval(left_coef, ys.min()) + roi_left))
            lx1 = int(round(np.polyval(left_coef, ys.max()) + roi_left))
            rx0 = int(round(np.polyval(right_coef, ys.min()) + roi_left))
            rx1 = int(round(np.polyval(right_coef, ys.max()) + roi_left))
            mx0 = int(round(0.5 * (lx0 + rx0)))
            mx1 = int(round(0.5 * (lx1 + rx1)))
            cv2.line(overlay, (lx0, y0), (lx1, y1), (0, 255, 255), 3)
            cv2.line(overlay, (rx0, y0), (rx1, y1), (0, 255, 255), 3)
            cv2.line(overlay, (mx0, y0), (mx1, y1), (0, 0, 255), 3)
            cb_x = int(round(0.5 * (
                np.polyval(left_coef, y_bot) + np.polyval(right_coef, y_bot)
            ) + roi_left))
        else:
            cb_x = int(round(center_full))
            cv2.line(overlay, (cb_x, y0), (cb_x, y1), (0, 0, 255), 3)
        cv2.circle(overlay, (cb_x, y1), 7, (0, 0, 255), -1)
        cv2.circle(overlay, (self.cx, y1), 9, (0, 255, 0), 2)
        cv2.rectangle(
            overlay,
            (bx + roi_left, by + roi_top),
            (bx + bw + roi_left, by + bh + roi_top),
            (80, 180, 255),
            1,
        )

        geom_offset = float(cb_x) - float(self.cx)
        max_jump = float(getattr(config, "GUTTER_WHITE_MAX_OFFSET_JUMP_PX", 18))
        strong_u = float(getattr(self, "_white_last_u", 0.0)) >= float(
            getattr(config, "GUTTER_WHITE_MIN_U_SCORE", 8.0)
        ) * 1.5
        offset_jump = (
            getattr(self, "_white_off_ready", False)
            and abs(geom_offset - self._smooth_offset_px) > max_jump
            and not strong_u
        )
        # Freeze only on clearly wrong geometry. Width spikes while tracked
        # are handled by band crop + rate-limit (HOLD freeze = "卡住").
        freeze = angle_bad
        if span_bad and y_span < min_span * 0.50:
            freeze = True
        if width_spike and not self._white_track_ready:
            freeze = True
        if width_spike and self._white_track_ready and width > hard_max * 1.15:
            freeze = True  # still absurd after band crop
        if offset_jump and self._white_track_ready and self._white_width_px > 1:
            if abs(width - self._white_width_px) > w_lock * 1.2 and y_span < min_span:
                freeze = True

        if freeze and self._white_track_ready and getattr(self, "_white_off_ready", False):
            self._white_hold_streak = getattr(self, "_white_hold_streak", 0) + 1
            max_hold = int(getattr(config, "GUTTER_WHITE_MAX_HOLD_FRAMES", 5))
            if self._white_hold_streak > max_hold:
                # Drop: stop feeding bad/stale control to FC
                self._white_track_ready = False
                self._white_off_ready = False
                self._white_hold_streak = 0
                self._white_lock_streak = 0
                self._white_miss += 1
                _overlay_put_text(
                    overlay,
                    "WHITE DROP (unstable)",
                    (12, 28), 0.55, (0, 128, 255), 2,
                )
                self._last_overlay = overlay
                return state
            offset_px = float(self._smooth_offset_px)
            ang_out = float(self._white_angle_deg)
            state.update({
                "valid": True,
                "offset_px": int(round(offset_px)),
                "offset_cm": float(offset_px / max(float(getattr(config, "PIXELS_PER_CM", 5.0)), 1e-6)),
                "angle_deg": float(ang_out),
                "gutter_width_px": int(round(self._white_width_px)),
                "confidence": 0.42,
                "center_bottom_x": int(round(self._white_center_px)),
                "left_bottom_x": int(round(left_bot + roi_left)),
                "right_bottom_x": int(round(right_bot + roi_left)),
                "blue_mode": "WHITE_HOLD",
                "jump_hold": True,
            })
            why = ("wide" if width_spike else "ang" if angle_bad else "span" if span_bad else "jump")
            _overlay_put_text(
                overlay,
                f"WHITE HOLD off={state['offset_px']}px ang={ang_out:+.1f} "
                f"w={state['gutter_width_px']} ({why})",
                (12, 28), 0.55, (0, 200, 255), 2,
            )
            self._last_overlay = overlay
            self._last_state = dict(state)
            return state

        if freeze and not self._white_track_ready:
            self._white_miss += 1
            self._white_lock_streak = 0
            self._white_pending = None
            _overlay_put_text(
                overlay,
                f"WHITE REJECT w={width:.0f} ang={angle_deg:+.1f}",
                (12, 28), 0.55, (0, 128, 255), 2,
            )
            self._last_overlay = overlay
            return state

        # Require N consistent frames before first lock / re-lock
        need_lock = int(getattr(config, "GUTTER_WHITE_LOCK_FRAMES", 2))
        max_init_off = float(getattr(config, "GUTTER_WHITE_MAX_INIT_OFFSET_PX", 260))
        if not self._white_track_ready:
            # Allow diagonal trough if long; only reject tiny/wild patches
            max_init_ang = float(getattr(config, "GUTTER_WHITE_MAX_INIT_ANGLE_DEG", 45.0))
            bad_init = (
                y_span < min_span
                or width < w_lo * 0.70
                or width > w_hi * 1.25
                or (abs(angle_deg) > max_init_ang and y_span < 180)
                or float(getattr(self, "_white_last_u", 0.0)) < float(
                    getattr(config, "GUTTER_WHITE_MIN_U_SCORE", 5.0)
                )
            )
            # Weak-U far lock = lit rim / glare, not trough center
            u_now = float(getattr(self, "_white_last_u", 0.0))
            if abs(geom_offset) > 100 and u_now < 18.0:
                bad_init = True
            if abs(geom_offset) > 180 and u_now < 28.0:
                bad_init = True
            # Strong U near center is always OK even if width a bit thin
            if u_now >= 30.0 and abs(geom_offset) < 120 and y_span >= 120:
                bad_init = False
                if width < w_lo * 0.55 or width > w_hi * 1.40:
                    bad_init = True
            if bad_init:
                self._white_lock_streak = 0
                self._white_pending = None
                _overlay_put_text(
                    overlay,
                    f"WHITE WAIT span={y_span:.0f} w={width:.0f} "
                    f"ang={angle_deg:+.0f} off={geom_offset:+.0f}",
                    (12, 28), 0.50, (0, 200, 255), 2,
                )
                self._last_overlay = overlay
                return state
            if abs(geom_offset) > max_init_off and y_span < 200:
                self._white_lock_streak = 0
                self._white_pending = None
                _overlay_put_text(
                    overlay,
                    f"WHITE WAIT far off={geom_offset:+.0f} span={y_span:.0f}",
                    (12, 28), 0.50, (0, 200, 255), 2,
                )
                self._last_overlay = overlay
                return state
            pend = self._white_pending
            if (
                pend is not None
                and abs(center_full - pend["c"]) < 55
                and abs(width - pend["w"]) < 18
                and abs(angle_deg - pend["a"]) < 18
            ):
                self._white_lock_streak += 1
            else:
                self._white_lock_streak = 1
            self._white_pending = {"c": center_full, "w": width, "a": angle_deg}
            if self._white_lock_streak < need_lock:
                _overlay_put_text(
                    overlay,
                    f"WHITE LOCKING {self._white_lock_streak}/{need_lock} "
                    f"w={width:.0f} off={geom_offset:+.0f} span={y_span:.0f}",
                    (12, 28), 0.55, (0, 255, 180), 2,
                )
                # Provisional valid so preview doesn't look like dropped frames
                state.update({
                    "valid": True,
                    "offset_px": int(round(geom_offset)),
                    "offset_cm": float(geom_offset / max(float(getattr(config, "PIXELS_PER_CM", 5.0)), 1e-6)),
                    "angle_deg": float(angle_deg),
                    "gutter_width_px": int(round(width)),
                    "confidence": 0.35,
                    "center_bottom_x": int(cb_x),
                    "blue_mode": "WHITE_LOCKING",
                })
                self._last_overlay = overlay
                self._last_state = dict(state)
                return state

        # Reject tile-corner / glare patches that look like short steep lines
        min_good = float(getattr(config, "GUTTER_WHITE_MIN_GOOD_SPAN_PX", 140))
        false_tile = (
            y_span < min_good
            and abs(angle_deg) > float(getattr(config, "GUTTER_WHITE_FALSE_TILE_ANGLE_DEG", 28.0))
        )
        corner_margin = int(getattr(config, "GUTTER_WHITE_CORNER_MARGIN_PX", 80))
        near_corner = (
            cb_x < corner_margin
            or cb_x > self.width - corner_margin
        )
        if false_tile or (near_corner and y_span < min_good):
            if self._white_track_ready and getattr(self, "_white_off_ready", False):
                # If previous track was a long trough, don't jump to tile patch
                if self._white_width_px > 1 and y_span < min_good * 0.85:
                    self._white_hold_streak = getattr(self, "_white_hold_streak", 0) + 1
                    if self._white_hold_streak > int(getattr(config, "GUTTER_WHITE_MAX_HOLD_FRAMES", 5)):
                        self._white_track_ready = False
                        self._white_off_ready = False
                        self._white_hold_streak = 0
                        _overlay_put_text(overlay, "WHITE DROP (tile)", (12, 28), 0.55, (0, 128, 255), 2)
                        self._last_overlay = overlay
                        return state
                    offset_px = float(self._smooth_offset_px)
                    ang_out = float(self._white_angle_deg)
                    state.update({
                        "valid": True,
                        "offset_px": int(round(offset_px)),
                        "offset_cm": float(offset_px / max(float(getattr(config, "PIXELS_PER_CM", 5.0)), 1e-6)),
                        "angle_deg": float(ang_out),
                        "gutter_width_px": int(round(self._white_width_px)),
                        "confidence": 0.35,
                        "blue_mode": "WHITE_HOLD",
                        "jump_hold": True,
                    })
                    _overlay_put_text(
                        overlay,
                        f"WHITE HOLD off={state['offset_px']}px (tile)",
                        (12, 28), 0.55, (0, 200, 255), 2,
                    )
                    self._last_overlay = overlay
                    self._last_state = dict(state)
                    return state
            _overlay_put_text(
                overlay,
                f"WHITE REJECT tile span={y_span:.0f} ang={angle_deg:+.0f}",
                (12, 28), 0.55, (0, 128, 255), 2,
            )
            self._last_overlay = overlay
            return state

        self._white_hold_streak = 0
        self._white_lock_streak = need_lock

        # Strict per-frame rate limits (real motion is slow vs false jumps)
        # Strong U-trough may snap past rate-limit to escape a prior glare lock.
        step_c = float(getattr(config, "GUTTER_WHITE_CENTER_STEP_PX", 14))
        step_off = float(getattr(config, "GUTTER_WHITE_MAX_OFFSET_JUMP_PX", 18))
        strong_u = float(getattr(self, "_white_last_u", 0.0)) >= float(
            getattr(config, "GUTTER_WHITE_MIN_U_SCORE", 8.0)
        ) * 1.5
        if self._white_track_ready and not strong_u:
            dc = float(cb_x) - self._white_center_px
            if abs(dc) > step_c:
                cb_x = int(round(self._white_center_px + step_c * (1.0 if dc > 0 else -1.0)))
            geom_offset = float(cb_x) - float(self.cx)
        elif self._white_track_ready and strong_u:
            geom_offset = float(cb_x) - float(self.cx)

        a_off = float(getattr(config, "GUTTER_WHITE_SMOOTH_ALPHA", 0.35))
        a_ang = float(getattr(config, "GUTTER_WHITE_ANGLE_SMOOTH_ALPHA", 0.30))
        max_ang = float(getattr(config, "GUTTER_WHITE_MAX_ANGLE_JUMP_DEG", 10.0))
        if not self._white_track_ready:
            self._white_center_px = float(cb_x)
            self._white_width_px = width
            self._white_angle_deg = angle_deg
            self._white_track_ready = True
            self._smooth_ready = False
            self._white_off_ready = False
            self._white_pending = None
        else:
            self._white_center_px = a_off * float(cb_x) + (1.0 - a_off) * self._white_center_px
            self._white_width_px = a_off * width + (1.0 - a_off) * self._white_width_px
            d_ang = angle_deg - self._white_angle_deg
            if abs(d_ang) > max_ang and not strong_u:
                angle_deg = self._white_angle_deg + max_ang * (1.0 if d_ang > 0 else -1.0)
            self._white_angle_deg = a_ang * angle_deg + (1.0 - a_ang) * self._white_angle_deg
        self._white_miss = 0
        ang_out = float(self._white_angle_deg)

        conf = max(0.35, min(1.0, area / max(min_area * 8.0, 1.0)))
        conf *= max(0.55, min(1.0, med_w / max(self._white_width_px, 1.0)))
        if not getattr(self, "_white_off_ready", False):
            self._smooth_offset_px = geom_offset
            self._smooth_angle_deg = float(ang_out)
            self._smooth_ready = True
            self._white_off_ready = True
        else:
            d_off = geom_offset - self._smooth_offset_px
            if abs(d_off) > step_off and not strong_u:
                geom_offset = self._smooth_offset_px + step_off * (1.0 if d_off > 0 else -1.0)
            self._smooth_offset_px = a_off * geom_offset + (1.0 - a_off) * self._smooth_offset_px
            self._smooth_angle_deg = float(ang_out)
        offset_px = float(self._smooth_offset_px)
        self._white_center_px = float(cb_x)
        offset_cm = offset_px / max(float(getattr(config, "PIXELS_PER_CM", 5.0)), 1e-6)

        state.update({
            "valid": True,
            "offset_px": int(round(offset_px)),
            "offset_cm": float(offset_cm),
            "angle_deg": float(ang_out),
            "gutter_width_px": int(round(self._white_width_px)),
            "confidence": float(conf),
            "center_bottom_x": int(cb_x),
            "left_bottom_x": int(round(left_bot + roi_left)),
            "right_bottom_x": int(round(right_bot + roi_left)),
            "blue_mode": "WHITE",
        })
        _overlay_put_text(
            overlay,
            f"WHITE off={state['offset_px']}px ang={state['angle_deg']:+.1f} "
            f"w={state['gutter_width_px']} conf={conf:.2f}",
            (12, 28), 0.58, (0, 255, 255), 2,
        )
        _overlay_put_text(
            overlay,
            "green=cam  yellow=edges  red=mid",
            (12, 52), 0.45, (180, 180, 180), 1,
        )
        self._last_overlay = overlay
        self._last_state = dict(state)
        self._track_ready = True
        self._track_center_px = float(cb_x)
        self._track_width_px = float(self._white_width_px)
        return state

    def _candidate_lines(self, edges):
        min_len = getattr(config, "GUTTER_HOUGH_MIN_LINE_LEN", 55)
        max_gap = getattr(config, "GUTTER_HOUGH_MAX_GAP", 24)
        threshold = getattr(config, "GUTTER_HOUGH_THRESHOLD", 45)
        raw = cv2.HoughLinesP(edges, 1, np.pi / 180, threshold, minLineLength=min_len, maxLineGap=max_gap)
        if raw is None:
            return []

        y_eval = self.roi_bottom - self.roi_top - 1
        max_angle = getattr(config, "GUTTER_MAX_ANGLE_FROM_VERTICAL_DEG", 55.0)
        lines = []
        for item in raw[:, 0, :]:
            x1, y1, x2, y2 = [float(v) for v in item]
            dx = x2 - x1
            dy = y2 - y1
            length = float(np.hypot(dx, dy))
            if length < min_len or abs(dy) < 8:
                continue

            angle_from_vertical = abs(np.degrees(np.arctan2(dx, dy)))
            angle_from_vertical = min(angle_from_vertical, 180.0 - angle_from_vertical)
            if angle_from_vertical > max_angle:
                continue

            slope = dx / dy
            intercept = x1 - slope * y1
            x_bottom = slope * y_eval + intercept
            if x_bottom < -self.width * 0.15 or x_bottom > self.width * 1.15:
                continue

            pts = np.array([[x1, y1], [x2, y2]], dtype=np.float32)
            lines.append(FittedLine(slope=slope, intercept=intercept, length=length, points=pts))
        return lines

    def _score_pair(self, left: FittedLine, right: FittedLine, y_eval: int):
        lx = left.x_at(y_eval)
        rx = right.x_at(y_eval)
        sep = rx - lx
        min_w = getattr(config, "GUTTER_MIN_WIDTH_PX", 60)
        max_w = getattr(config, "GUTTER_MAX_WIDTH_PX", 520)
        if sep < min_w or sep > max_w:
            return None

        slope_penalty = abs(left.slope - right.slope) * 80.0
        center = (lx + rx) * 0.5
        center_margin = self.width * getattr(config, "GUTTER_CENTER_MARGIN_RATIO", 0.08)
        if center < -center_margin or center > self.width + center_margin:
            return None
        center_penalty = abs(center - self.cx) * getattr(config, "GUTTER_CENTER_PRIOR_WEIGHT", 0.08)
        expected_width = getattr(config, "GUTTER_EXPECTED_WIDTH_PX", 0)
        width_penalty = 0.0
        if expected_width > 0:
            width_penalty = abs(sep - expected_width) * getattr(config, "GUTTER_WIDTH_PRIOR_WEIGHT", 0.45)
        track_penalty = 0.0
        if self._track_ready:
            center_jump = abs(center - self._track_center_px)
            width_jump = abs(sep - self._track_width_px)
            if center_jump > getattr(config, "GUTTER_TRACK_CENTER_MAX_JUMP_PX", 90):
                return None
            if width_jump > getattr(config, "GUTTER_TRACK_WIDTH_MAX_JUMP_PX", 120):
                return None
            track_penalty = (center_jump + 0.35 * width_jump) * getattr(config, "GUTTER_TRACK_PRIOR_WEIGHT", 0.70)
        length_bonus = left.length + right.length
        score = length_bonus - slope_penalty - center_penalty - width_penalty - track_penalty
        return score

    def _select_pair(self, lines, y_eval: int):
        best = None
        for i, a in enumerate(lines):
            for b in lines[i + 1:]:
                ax = a.x_at(y_eval)
                bx = b.x_at(y_eval)
                left, right = (a, b) if ax < bx else (b, a)
                score = self._score_pair(left, right, y_eval)
                if score is None:
                    continue
                if best is None or score > best[0]:
                    best = (score, left, right)
        if best is None:
            return None, None, 0.0
        return best[1], best[2], best[0]

    def get_gutter_state(self) -> dict:
        now = time.time()
        state = {
            "valid": False,
            "offset_px": 0,
            "offset_cm": 0.0,
            "angle_deg": 0.0,
            "gutter_width_px": 0,
            "confidence": 0.0,
            "timestamp": now,
        }
        if self.cap is None:
            return state

        grab_skip = max(int(getattr(config, "CAMERA_GRAB_SKIP", 0)), 0)
        for _ in range(grab_skip):
            self.cap.grab()
        ret, frame = self.cap.read()
        if not ret:
            return state

        self._last_frame = frame
        self._auto_exp_guard(frame)
        mode = getattr(config, "GUTTER_MODE", "blue")
        if mode in ("blue", "single", "white", "seg"):
            self._fps_counter += 1
            if now - self._fps_timer >= 1.0:
                self._actual_fps = self._fps_counter / (now - self._fps_timer)
                self._fps_counter = 0
                self._fps_timer = now

            detect_every = max(int(getattr(config, "GUTTER_DETECT_EVERY_N", 1)), 1)
            self._detect_counter += 1
            if (
                detect_every > 1
                and self._cached_state is not None
                and (self._detect_counter % detect_every) != 0
            ):
                cached = dict(self._cached_state)
                cached["timestamp"] = now
                return cached

            scale = float(getattr(config, "GUTTER_DETECT_DOWNSCALE", 1.0))
            if mode == "seg":
                state = self._detect_seg_gutter(frame)
            elif mode == "white":
                state = self._detect_white_gutter(frame)
            elif mode == "single":
                state = self._detect_single_line(frame)
            elif 0.2 <= scale < 1.0:
                small = cv2.resize(frame, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
                state = self._detect_blue_marker(small, to_full_px=1.0 / scale)
            else:
                state = self._detect_blue_marker(frame)
            result = self._apply_hold(state)
            self._cached_state = dict(result)
            return result

        self._fps_counter += 1
        if now - self._fps_timer >= 1.0:
            self._actual_fps = self._fps_counter / (now - self._fps_timer)
            self._fps_counter = 0
            self._fps_timer = now

        roi, edges = self._preprocess(frame)
        self._last_edges = edges
        lines = self._candidate_lines(edges)
        y_eval = edges.shape[0] - 1
        left, right, score = self._select_pair(lines, y_eval)
        overlay = frame.copy()
        cv2.rectangle(overlay, (0, self.roi_top), (self.width - 1, self.roi_bottom - 1), (255, 180, 0), 1)

        for line in lines:
            pts = line.points.astype(int)
            cv2.line(
                overlay,
                (pts[0][0], pts[0][1] + self.roi_top),
                (pts[1][0], pts[1][1] + self.roi_top),
                (80, 80, 80),
                1,
            )

        if left is None or right is None:
            self._miss_count += 1
            if self._miss_count >= getattr(config, "GUTTER_TRACK_RESET_MISSES", 12):
                self._track_ready = False
            self._last_overlay = overlay
            return self._apply_hold(state)

        y_top = max(0, int(edges.shape[0] * 0.10))
        y_bottom = y_eval
        lx_top, lx_bottom = int(left.x_at(y_top)), int(left.x_at(y_bottom))
        rx_top, rx_bottom = int(right.x_at(y_top)), int(right.x_at(y_bottom))
        center_top = int((lx_top + rx_top) * 0.5)
        center_bottom = int((lx_bottom + rx_bottom) * 0.5)
        gutter_width = int(rx_bottom - lx_bottom)
        offset_px = center_bottom - self.cx

        dx = center_bottom - center_top
        dy = y_bottom - y_top
        angle_deg = float(np.degrees(np.arctan2(dx, dy))) if dy else 0.0
        offset_px, angle_deg = self._smooth(offset_px, angle_deg)
        offset_cm = offset_px / getattr(config, "PIXELS_PER_CM", 5.0)

        confidence = max(0.0, min(1.0, score / getattr(config, "GUTTER_CONF_SCORE_SCALE", 260.0)))
        state.update({
            "valid": confidence >= getattr(config, "GUTTER_MIN_CONFIDENCE", 0.20),
            "offset_px": int(round(offset_px)),
            "offset_cm": float(offset_cm),
            "angle_deg": float(angle_deg),
            "gutter_width_px": gutter_width,
            "confidence": float(confidence),
            "left_bottom_x": lx_bottom,
            "right_bottom_x": rx_bottom,
            "center_bottom_x": center_bottom,
        })
        if state["valid"]:
            self._track_center_px = float(center_bottom)
            self._track_width_px = float(gutter_width)
            self._track_ready = True
            self._miss_count = 0

        cv2.line(overlay, (lx_top, y_top + self.roi_top), (lx_bottom, y_bottom + self.roi_top), (0, 255, 255), 3)
        cv2.line(overlay, (rx_top, y_top + self.roi_top), (rx_bottom, y_bottom + self.roi_top), (0, 255, 255), 3)
        cv2.line(overlay, (center_top, y_top + self.roi_top), (center_bottom, y_bottom + self.roi_top), (0, 0, 255), 3)
        cv2.line(overlay, (self.cx, self.roi_top), (self.cx, self.roi_bottom), (0, 255, 0), 1)
        _overlay_put_text(
            overlay,
            f"valid={state['valid']} off={state['offset_px']}px angle={state['angle_deg']:+.1f} conf={confidence:.2f}",
            (12, 28),
            0.62,
            (0, 255, 255),
            2,
        )
        self._last_overlay = overlay
        self._last_state = dict(state)
        return self._apply_hold(state)

    def get_last_frame(self):
        return self._last_frame

    def get_last_edges(self):
        return self._last_edges

    def get_last_mask(self):
        return self._last_mask

    def get_last_overlay(self):
        return self._last_overlay

    def get_fps(self) -> float:
        return self._actual_fps

    def release(self):
        if self.cap:
            self.cap.release()
            self.cap = None
