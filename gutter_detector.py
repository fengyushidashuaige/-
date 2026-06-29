#!/usr/bin/env python3
"""Gutter detector for the forward-down camera.

This detector is intended for the early aluminium-channel test rig. It does
not require a trained model: it finds the two long gutter edges using Canny
edges + Hough line segments, fits a centerline, and returns offset/angle.
"""

import glob
import os
import subprocess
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
            # --- Position: original weighted-center polyfit (proven accurate) ---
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

        # Simple pair: top 2 markers by area = the two blue tapes
        if len(markers) >= 2:
            by_area = sorted(markers, key=lambda m: m["area"], reverse=True)
            a, b = by_area[0], by_area[1]
            ax = self._marker_cx_at(a, y_eval)
            bx = self._marker_cx_at(b, y_eval)
            left_m, right_m = (a, b) if ax < bx else (b, a)
            lx = self._marker_cx_at(left_m, y_eval)
            rx = self._marker_cx_at(right_m, y_eval)
            sep = rx - lx
            if min_sep <= sep <= max_sep:
                selected = (left_m, right_m)
                self._blue_last_pair_center = 0.5 * (lx + rx)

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
        if mode in ("blue", "single"):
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
            if mode == "single":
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
