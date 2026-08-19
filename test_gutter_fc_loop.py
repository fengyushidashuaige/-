#!/usr/bin/env python3
"""Gutter offset -> PID -> MAVLink velocity (closed loop test).

Safe progression:
  1) Dry run (no FC commands):
       CAMERA_DEVICE=23 python3 test_gutter_fc_loop.py --dry-run

  2) FC link only (stays in current RC mode, no mode change):
       python3 test_gutter_fc_loop.py --seconds 10

  3) Yaw-only align (recommended first test after takeoff):
       python3 test_gutter_fc_loop.py --armed-only --yaw-only --device 23

  4) Hover + align only (no forward). RC AltHold takeoff, then switch GUIDED:
       CAMERA_DEVICE=23 python3 test_gutter_fc_loop.py --armed-only --device 23

  5) First outdoor crawl (slow forward, FIRST_FLIGHT=1 in config):
       CAMERA_DEVICE=23 python3 test_gutter_fc_loop.py --armed-only --forward --device 23

  Preview (default on): http://192.168.137.12:8080/  shows actual vx/vy/yaw sent to FC.
"""
import argparse
import math
import os
import signal
import sys
import time

import config
from gutter_detector import GutterDetector
from gutter_flight_preview import GutterFlightPreview
from mavlink_comm import MAVLinkComm
from pid import PID, SlewLimiter, CommandCoast
from tof_reader import TFMiniReader

GUIDED_MODES = ("GUIDED", "GUIDED_NOGPS", "AUTO")


class GutterFCLoopTest:
    def __init__(self, args):
        self.args = args
        self.running = True
        self.detector = None
        self.fc = None
        self.preview = None
        self.left_tof = None
        self._left_tof_cm = None
        self._left_tof_time = 0.0
        self._tof_reason = ""
        self.line_pid = PID(
            kp=config.LINE_KP, ki=config.LINE_KI, kd=config.LINE_KD,
            max_i=config.LINE_MAX_I, max_out=config.LINE_MAX_OUT,
        )
        self.yaw_pid = PID(
            kp=config.YAW_KP, ki=config.YAW_KI, kd=config.YAW_KD,
            max_i=config.YAW_MAX_I, max_out=config.YAW_MAX_OUT,
        )
        if getattr(args, "yaw_only", False):
            self.yaw_pid = PID(
                kp=getattr(config, "YAW_ONLY_KP", config.YAW_KP),
                ki=getattr(config, "YAW_ONLY_KI", 0.0),
                kd=getattr(config, "YAW_ONLY_KD", config.YAW_KD),
                max_i=getattr(config, "YAW_ONLY_MAX_I", config.YAW_MAX_I),
                max_out=getattr(config, "YAW_ONLY_MAX_OUT", config.YAW_MAX_OUT),
            )
        if getattr(args, "center_only", False):
            self.line_pid = PID(
                kp=getattr(config, "CENTER_ONLY_KP", config.LINE_KP),
                ki=0.0,
                kd=getattr(config, "CENTER_ONLY_KD", config.LINE_KD),
                max_i=config.LINE_MAX_I,
                max_out=getattr(config, "CENTER_ONLY_MAX_OUT", config.LINE_MAX_OUT),
            )
        self.alt_pid = PID(
            kp=getattr(config, "ALT_RNG_KP", 1.0),
            ki=getattr(config, "ALT_RNG_KI", 0.06),
            kd=getattr(config, "ALT_RNG_KD", 0.30),
            max_i=getattr(config, "ALT_RNG_MAX_I", 0.12),
            max_out=getattr(config, "ALT_RNG_MAX_VZ", 0.18),
        )
        self._filtered_offset = 0.0
        self._filtered_angle = 0.0
        self._yaw_angle_warmed = False
        self._offset_warmed = False
        self._yaw_align_active = False
        self._stable_since = None
        self._smooth_vy = 0.0
        self._smooth_yaw = 0.0
        self._smooth_vx = 0.0
        self._smooth_vz = 0.0
        self._smooth_quality = 0.0
        self._filtered_rng_m = None
        self._alt_target_m = None
        self._fc_was_armed = False
        self._vy_slew = SlewLimiter(getattr(config, "CMD_SLEW_VY", 0.42))
        if getattr(args, "center_only", False):
            self._vy_slew = SlewLimiter(getattr(config, "CENTER_ONLY_SLEW", 0.05))
        yaw_slew = (
            getattr(config, "YAW_ONLY_SLEW", 0.07)
            if getattr(args, "yaw_only", False)
            else getattr(config, "CMD_SLEW_YAW", 0.48)
        )
        self._yaw_slew = SlewLimiter(yaw_slew)
        self._vx_slew = SlewLimiter(getattr(config, "CMD_SLEW_VX", 0.12))
        self._vz_slew = SlewLimiter(getattr(config, "ALT_RNG_SLEW", 0.45))
        self._coast = CommandCoast(getattr(config, "CMD_COAST_SEC", 1.40))
        self._track_lost_at = None
        self._emergency_latched = False
        self._last_log = 0.0
        self._t0 = time.time()
        self._align_stage = "SEARCH"
        self._armed_at = None
        self._last_fc_send = 0.0
        self._gate_reason = ""
        self._last_guided_req = 0.0
        self._last_fc_tx_log = 0.0

    def _update_smooth_quality(self, st: dict):
        if not st.get("valid"):
            return
        raw_q = self._track_quality(st)
        alpha_q = getattr(config, "QUALITY_SMOOTH_ALPHA", 0.32)
        self._smooth_quality = alpha_q * raw_q + (1.0 - alpha_q) * self._smooth_quality

    def _quality_gate(self, st: dict, vx: float, vy: float, yaw: float):
        self._gate_reason = ""
        if not st.get("valid"):
            self._gate_reason = "no track"
            return vx, 0.0, 0.0
        if self.args.forward:
            if self._smooth_quality < getattr(config, "CONTROL_MIN_QUALITY", 0.42):
                self._gate_reason = "low quality (vx blocked)"
                return 0.0, 0.0, 0.0
        if st.get("confidence", 0.0) < getattr(config, "CONTROL_MIN_CONFIDENCE", 0.28):
            self._gate_reason = "low confidence"
            return vx, 0.0, 0.0
        if st.get("flicker") and getattr(config, "CONTROL_DISABLE_ON_FLICKER", True):
            self._gate_reason = "flicker"
            return vx, 0.0, 0.0
        return vx, vy, yaw

    def _tracking_ok(self, st: dict) -> bool:
        return bool(st.get("valid"))

    def _safety_check(self, st: dict, now: float):
        """Return (error_or_None, request_loiter)."""
        if self.fc is None:
            return None, False

        if not self.fc.heartbeat_ok():
            return "MAVLink heartbeat lost", True

        if not self.fc.mode_allows_velocity():
            return f"FC mode is {self.fc.mode}, need GUIDED", False

        if self._tracking_ok(st):
            self._track_lost_at = None
            return None, False

        if self._track_lost_at is None:
            self._track_lost_at = now

        lost_for = now - self._track_lost_at
        timeout = getattr(config, "LINE_LOST_TIMEOUT", 1.2)
        if lost_for >= timeout:
            return f"NO GUTTER {lost_for:.1f}s", getattr(config, "LINE_LOST_REQUEST_LOITER", False)
        return f"NO GUTTER hover {lost_for:.1f}s", False

    def _emergency_fallback(self, reason: str):
        if self._emergency_latched or self.fc is None:
            return
        self._emergency_latched = True
        for _ in range(10):
            self.fc.send_velocity(0, 0, 0, 0)
            time.sleep(0.02)
        self.line_pid.reset()
        self.yaw_pid.reset()
        self._smooth_vy = 0.0
        self._smooth_yaw = 0.0
        self._smooth_vx = 0.0
        self._coast.reset()
        self._vy_slew.reset(0.0)
        self._yaw_slew.reset(0.0)
        self._vx_slew.reset(0.0)
        self._vz_slew.reset(0.0)
        self.alt_pid.reset()
        self._alt_target_m = None
        self._filtered_rng_m = None
        self._smooth_vz = 0.0
        mode = ""
        if (
            getattr(config, "AUTO_FALLBACK_MODE", True)
            and self.fc.armed
            and getattr(config, "LINE_LOST_REQUEST_LOITER", False)
        ):
            mode = self.fc.request_safe_mode()
        print(
            f"[SAFETY] {reason} -> hover, zero velocity"
            + (f", requested {mode}" if mode else " (RC: switch Loiter!)"),
            flush=True,
        )

    def _hover_zero(self):
        self._smooth_vx = 0.0
        self._smooth_vy = 0.0
        self._smooth_yaw = 0.0
        self._coast.reset()
        return 0.0, 0.0, 0.0

    def _update_armed_state(self, now: float):
        if self.fc is None:
            self._armed_at = None
            return
        if self.fc.armed:
            if self._armed_at is None:
                self._armed_at = now
                self.line_pid.reset()
                self.yaw_pid.reset()
                self._align_stage = "SEARCH"
        else:
            self._armed_at = None
            if self._emergency_latched:
                self._emergency_latched = False
                print("[SAFETY] disarm -> emergency latch cleared", flush=True)

    def _auto_guided_enabled(self) -> bool:
        return bool(
            self.args.request_guided
            or getattr(config, "AUTO_REQUEST_GUIDED", False)
        )

    def _ensure_guided_mode(self, now: float):
        if not self._auto_guided_enabled():
            return
        if self.fc is None or not self.fc.armed:
            return
        if self.fc.mode_allows_velocity():
            return
        interval = getattr(config, "GUIDED_KEEPALIVE_SEC", 2.5)
        if (now - self._last_guided_req) < interval:
            return
        self.fc.set_guided_mode()
        self._last_guided_req = now
        print(f"[MAVLINK] Re-request GUIDED (was {self.fc.mode})", flush=True)

    def _arm_settle_active(self, now: float) -> bool:
        if self._armed_at is None:
            return False
        settle = getattr(config, "ARM_SETTLE_SEC", 2.0)
        return (now - self._armed_at) < settle

    def _apply_cmd_deadzone(self, vx: float, vy: float, yaw: float, st: dict = None):
        st = st or {}
        ang = abs(float(st.get("angle_deg", 0.0) or 0.0))
        off = abs(float(st.get("offset_cm", 0.0) or 0.0))
        if abs(yaw) < getattr(config, "CMD_DEADZONE_YAW", 0.008):
            yaw = 0.0
        elif getattr(config, "CMD_USE_MIN_FLOOR", False) and ang >= config.ANGLE_DEADBAND_DEG:
            floor = getattr(config, "MIN_YAW_CMD", 0.045)
            if floor > 0 and 0.0 < abs(yaw) < floor:
                yaw = floor if yaw > 0 else -floor
        if abs(vy) < getattr(config, "CMD_DEADZONE_VY", 0.012):
            vy = 0.0
        elif getattr(config, "CMD_USE_MIN_FLOOR", False):
            floor = getattr(config, "MIN_VY_CMD", 0.035)
            if (
                floor > 0
                and off >= getattr(config, "LATERAL_ALIGN_OFFSET_CM", 8.0) * 0.5
                and 0.0 < abs(vy) < floor
            ):
                vy = floor if vy > 0 else -floor
        return vx, vy, yaw

    def _maybe_send_fc(self, send_fc: bool, now: float, vx: float, vy: float, vz: float, yaw: float):
        if not send_fc:
            return
        if self.fc is not None and not self.fc.mode_allows_velocity():
            return
        interval = 1.0 / max(getattr(config, "FC_CMD_RATE_HZ", 20), 1)
        if (now - self._last_fc_send) < interval:
            return
        self.fc.send_velocity(vx, vy, vz, yaw)
        self._last_fc_send = now
        if (abs(vy) > 0.005 or abs(yaw) > 0.005) and (now - self._last_fc_tx_log) >= 1.0:
            print(
                f"[FC TX] mode={self.fc.mode} vx={vx:+.3f} vy={vy:+.3f} yaw={yaw:+.3f}",
                flush=True,
            )
            self._last_fc_tx_log = now

    def _capture_alt_target_if_needed(self):
        fixed = getattr(config, "ALT_RNG_TARGET_M", 0.0)
        if fixed > 0:
            self._alt_target_m = fixed
            print(f"[ALT] Target height {self._alt_target_m:.2f}m (config)", flush=True)
            return
        if (
            getattr(config, "ALT_RNG_ARM_CAPTURE", True)
            and self._filtered_rng_m is not None
        ):
            self._alt_target_m = self._filtered_rng_m
            print(f"[ALT] Target height {self._alt_target_m:.2f}m (captured on arm)", flush=True)

    def _update_filtered_rng(self, rng: float):
        alpha = getattr(config, "ALT_RNG_FILTER_ALPHA", 0.30)
        if self._filtered_rng_m is None:
            self._filtered_rng_m = rng
        else:
            self._filtered_rng_m = alpha * rng + (1.0 - alpha) * self._filtered_rng_m

    def _alt_hold_active(self) -> bool:
        return getattr(config, "ALT_RNG_HOLD_ENABLED", False) and self.fc is not None

    def _compute_vz(self, dt: float) -> float:
        if not self._alt_hold_active() or not self.fc.armed:
            self.alt_pid.reset()
            self._alt_target_m = None
            self._filtered_rng_m = None
            self._smooth_vz = 0.0
            self._vz_slew.reset(0.0)
            self._fc_was_armed = False
            return 0.0

        if not self._fc_was_armed:
            self._fc_was_armed = True

        stale = getattr(config, "TOF_STALE_TIMEOUT", 1.0)
        if not self.fc.rangefinder_fresh(stale):
            self._smooth_vz *= max(0.0, 1.0 - dt / 0.45)
            return self._vz_slew.step(self._smooth_vz, dt)

        rng = self.fc.rangefinder_m
        lo = getattr(config, "ALT_RNG_MIN_M", 0.30)
        hi = getattr(config, "ALT_RNG_MAX_M", 6.0)
        if rng < lo or rng > hi:
            return self._vz_slew.step(0.0, dt)

        self._update_filtered_rng(rng)
        if self._alt_target_m is None:
            self._capture_alt_target_if_needed()
        if self._alt_target_m is None:
            return 0.0

        error = self._filtered_rng_m - self._alt_target_m
        deadband = getattr(config, "ALT_RNG_DEADBAND_M", 0.03)
        if abs(error) < deadband:
            return self._vz_slew.step(0.0, dt)

        vz = self.alt_pid.update(error, dt)
        self._smooth_vz = vz
        return self._vz_slew.step(vz, dt)

    def setup(self):
        dev = self.args.device
        if dev is None and os.getenv("CAMERA_DEVICE"):
            dev = int(os.getenv("CAMERA_DEVICE"))
        self.detector = GutterDetector(device=dev)
        if not self.detector.open():
            print("FAIL: camera", flush=True)
            return False
        if not self.args.no_preview:
            self.preview = GutterFlightPreview(port=self.args.preview_port)
            self.preview.start()
        if getattr(config, "LEFT_TOF_ENABLED", False):
            self.left_tof = TFMiniReader(
                getattr(config, "LEFT_TOF_PORT", "/dev/ttyS6"),
                getattr(config, "TOF_BAUD", 115200),
            )
            if self.left_tof.open():
                print(f"[TOF] Left TFMini opened on {self.left_tof.port}", flush=True)
            else:
                self.left_tof = None
        if self.args.dry_run and not self.args.telemetry_in_dry_run:
            return True
        self.fc = MAVLinkComm()
        if not self.fc.connect():
            if self.args.dry_run and self.args.telemetry_in_dry_run:
                print("WARN: MAVLink telemetry unavailable in dry-run", flush=True)
                self.fc = None
                return True
            print("FAIL: MAVLink", flush=True)
            return False
        if self.args.request_guided:
            self.fc.set_guided_mode()
            time.sleep(1.0)
            print(f"FC mode={self.fc.mode} armed={self.fc.armed}", flush=True)
        else:
            print(
                f"FC mode={self.fc.mode} armed={self.fc.armed} "
                "(RC takeoff in AltHold/Stabilize, then switch GUIDED manually)",
                flush=True,
            )
        return True

    def stop(self):
        self.running = False
        if self.fc:
            for _ in range(10):
                self.fc.send_velocity(0, 0, 0, 0)
                time.sleep(0.02)
            self.fc.close()
        if self.detector:
            self.detector.release()
        if self.left_tof:
            self.left_tof.close()

    def _update_left_tof(self, now: float):
        if self.left_tof is None:
            return
        d = self.left_tof.read_distance()
        if d is None:
            return
        if d < getattr(config, "LEFT_TOF_MIN_VALID_CM", 5):
            return
        if d > getattr(config, "LEFT_TOF_MAX_VALID_CM", 300):
            return
        self._left_tof_cm = float(d)
        self._left_tof_time = now

    def _left_tof_fresh(self, now: float) -> bool:
        if self._left_tof_cm is None:
            return False
        return (now - self._left_tof_time) <= getattr(config, "LEFT_TOF_STALE_SEC", 0.5)

    def _apply_left_tof_safety(self, vx: float, vy: float, yaw: float, now: float):
        self._tof_reason = ""
        if self.left_tof is None or not self._left_tof_fresh(now):
            return vx, vy, yaw, False

        left_cm = self._left_tof_cm
        mount = getattr(config, "LEFT_TOF_MOUNT_OFFSET_CM", 30)
        prop_cm = max(left_cm - mount, 0.0)
        emergency = getattr(config, "LEFT_TOF_EMERGENCY_CM", 50)
        block = getattr(config, "LEFT_TOF_BLOCK_CM", 60)
        push = getattr(config, "LEFT_TOF_PUSH_CM", 70)
        push_vy = getattr(config, "LEFT_TOF_PUSH_VY", 0.03)

        if left_cm <= emergency:
            self._tof_reason = f"LEFT_TOF_EMERG {left_cm:.0f}cm prop~{prop_cm:.0f}cm"
            return 0.0, 0.0, 0.0, True
        if left_cm <= block:
            if vy < 0.0:
                vy = 0.0
            vx = min(vx, 0.0)
            self._tof_reason = f"LEFT_TOF_BLOCK {left_cm:.0f}cm prop~{prop_cm:.0f}cm"
        elif left_cm <= push:
            vx = min(vx, 0.0)
            vy = max(vy, push_vy)
            self._tof_reason = f"LEFT_TOF_PUSH {left_cm:.0f}cm prop~{prop_cm:.0f}cm"
        return vx, vy, yaw, False

    def _track_quality(self, st: dict) -> float:
        if not st["valid"]:
            return 0.0
        off = abs(self._filtered_offset)
        ang = abs(st["angle_deg"])
        lose_off = max(getattr(config, "LOSE_ALIGN_OFFSET_CM", 12.0), 1.0)
        lose_ang = max(getattr(config, "LOSE_ALIGN_ANGLE_DEG", 12.0), 1.0)
        off_q = max(0.0, 1.0 - off / lose_off)
        ang_q = max(0.0, 1.0 - ang / lose_ang)
        conf = float(st.get("confidence", 1.0))
        return min(off_q, ang_q, conf)

    def _yaw_error_deg(self, angle_deg: float) -> float:
        invert = getattr(config, "YAW_PID_NEGATE", False)
        if self.args.yaw_only and os.getenv("YAW_INVERT", "0") in ("1", "true", "True"):
            invert = not invert
        if invert:
            return float(angle_deg)
        return -float(angle_deg)

    def _filter_yaw_angle(self, raw_ang: float) -> float:
        alpha = getattr(config, "YAW_ANGLE_FILTER_ALPHA", 0.04)
        if not self._yaw_angle_warmed:
            self._filtered_angle = raw_ang
            self._yaw_angle_warmed = True
        else:
            max_jump = getattr(config, "GUTTER_MAX_ANGLE_JUMP_DEG", 2.0)
            target = alpha * raw_ang + (1.0 - alpha) * self._filtered_angle
            delta = target - self._filtered_angle
            if abs(delta) > max_jump:
                target = self._filtered_angle + max_jump * (1.0 if delta > 0 else -1.0)
            self._filtered_angle = target
        return self._filtered_angle

    def _yaw_hyst_active(self, ang: float) -> bool:
        enter = getattr(config, "YAW_ONLY_ENTER_DEG", 7.0)
        exit_d = getattr(config, "YAW_ONLY_EXIT_DEG", 3.5)
        if self._yaw_align_active:
            if abs(ang) < exit_d:
                self._yaw_align_active = False
        elif abs(ang) >= enter:
            self._yaw_align_active = True
        return self._yaw_align_active

    def _yaw_rate_from_angle(self, ang: float, dt: float) -> float:
        if not self._yaw_hyst_active(ang):
            self.yaw_pid.reset()
            self._smooth_yaw *= max(0.0, 1.0 - dt / 0.55)
            if abs(self._smooth_yaw) < 0.002:
                self._smooth_yaw = 0.0
            return self._smooth_yaw

        err_deg = self._yaw_error_deg(ang)
        if getattr(config, "YAW_ONLY_USE_P_ONLY", True):
            p_gain = getattr(config, "YAW_ONLY_P_GAIN", 0.0028)
            yaw_target = p_gain * err_deg
        else:
            yaw_target = self.yaw_pid.update(err_deg, dt)

        alpha_yaw = getattr(config, "YAW_ONLY_SMOOTH_ALPHA", 0.08)
        self._smooth_yaw = alpha_yaw * yaw_target + (1.0 - alpha_yaw) * self._smooth_yaw
        yaw_cap = getattr(config, "YAW_ONLY_MAX_OUT", config.MAX_YAW_RATE_CAP)
        return max(-yaw_cap, min(yaw_cap, self._smooth_yaw))

    def _track_stable_ok(self, st: dict, now: float) -> bool:
        if not st.get("valid") or st.get("flicker"):
            self._stable_since = None
            return False
        if st.get("held") and getattr(config, "CMD_BLOCK_ON_HELD", True):
            self._stable_since = None
            return False
        mode = str(st.get("blue_mode", "") or "")
        if getattr(config, "CMD_REQUIRE_PAIR", True) and mode in ("SINGLE", "BLOB"):
            self._stable_since = None
            return False
        if float(st.get("confidence", 0.0)) < getattr(config, "CMD_MIN_CONFIDENCE", 0.38):
            self._stable_since = None
            return False
        if self._stable_since is None:
            self._stable_since = now
        return (now - self._stable_since) >= getattr(config, "CMD_STABLE_TRACK_SEC", 0.45)

    def _apply_stable_track_gate(self, st: dict, now: float, vx: float, vy: float, yaw: float):
        if self._track_stable_ok(st, now):
            return vx, vy, yaw
        return 0.0, 0.0, 0.0

    def _line_error_cm(self, offset_cm: float) -> float:
        if getattr(config, "LINE_PID_NEGATE", False):
            return -float(offset_cm)
        return float(offset_cm)

    def _compute_center_only_cmds(self, st, dt):
        """Move red centerline to green crosshair: vy only."""
        self._align_stage = "CENTER_ONLY"
        if not st["valid"]:
            vy, yaw = self._coast.update(False, 0.0, 0.0, dt)
            if vy == 0.0 and yaw == 0.0:
                self.line_pid.reset()
                self._filtered_offset = 0.0
                self._offset_warmed = False
                self._smooth_vy = 0.0
            return 0.0, vy, yaw, 0.0

        alpha = getattr(config, "OFFSET_FILTER_ALPHA_CENTER", 0.06)
        raw = float(st.get("offset_cm", 0.0))
        if not self._offset_warmed:
            self._filtered_offset = raw
            self._offset_warmed = True
        else:
            self._filtered_offset = alpha * raw + (1.0 - alpha) * self._filtered_offset

        dead_cm = getattr(config, "CENTER_ONLY_OFFSET_DEADBAND_CM", 2.5)
        if abs(self._filtered_offset) < dead_cm:
            self.line_pid.reset()
            self._smooth_vy *= max(0.0, 1.0 - dt / 0.50)
            if abs(self._smooth_vy) < 0.003:
                self._smooth_vy = 0.0
            vy = self._smooth_vy
        else:
            vy_raw = self.line_pid.update(self._line_error_cm(self._filtered_offset), dt)
            alpha_vy = getattr(config, "CENTER_ONLY_SMOOTH_ALPHA", 0.10)
            self._smooth_vy = alpha_vy * vy_raw + (1.0 - alpha_vy) * self._smooth_vy
            vy = self._smooth_vy

        cap = getattr(config, "CENTER_ONLY_MAX_OUT", config.MAX_LATERAL_SPEED_CAP)
        vy = max(-cap, min(cap, vy))
        vy = self._vy_slew.step(vy, dt)
        if st.get("held"):
            vy *= getattr(config, "GUTTER_HELD_CMD_SCALE", 1.0)
        vy, _ = self._coast.update(True, vy, 0.0, dt)
        return 0.0, vy, 0.0, self._filtered_offset

    def _compute_yaw_only_cmds(self, st, dt):
        """Dedicated yaw-only: P-only + hysteresis; vy=0; yaw blocked if off-center."""
        if not st["valid"]:
            self._align_stage = "YAW_ONLY"
            vy, yaw = self._coast.update(False, 0.0, 0.0, dt)
            if vy == 0.0 and yaw == 0.0:
                self.yaw_pid.reset()
                self._filtered_angle = 0.0
                self._yaw_angle_warmed = False
                self._yaw_align_active = False
                self._smooth_yaw = 0.0
            return 0.0, vy, yaw, 0.0

        off_cm = abs(float(st.get("offset_cm", 0.0)))
        raw_ang = abs(float(st.get("angle_deg", 0.0)))
        max_off = getattr(config, "YAW_ONLY_MAX_OFFSET_CM", 5.5)
        block_ang = getattr(config, "YAW_ONLY_OFFSET_BLOCK_MAX_ANG", 6.0)
        if off_cm > max_off and raw_ang < block_ang:
            self._align_stage = "YAW_WAIT_CENTER"
            self._yaw_align_active = False
            self.yaw_pid.reset()
            self._smooth_yaw *= max(0.0, 1.0 - dt / 0.45)
            yaw = self._yaw_slew.step(self._smooth_yaw, dt)
            vy, yaw = self._coast.update(True, 0.0, yaw, dt)
            return 0.0, vy, yaw, 0.0

        self._align_stage = "YAW_ONLY"
        ang = self._filter_yaw_angle(float(st.get("angle_deg", 0.0)))
        yaw = self._yaw_rate_from_angle(ang, dt)
        yaw = self._yaw_slew.step(yaw, dt)
        if st.get("held"):
            yaw *= getattr(config, "GUTTER_HELD_CMD_SCALE", 1.0)
        vy, yaw = self._coast.update(True, 0.0, yaw, dt)
        return 0.0, vy, yaw, ang

    def _update_align_stage(self, st: dict) -> str:
        if not st["valid"]:
            self._align_stage = "SEARCH"
            return self._align_stage

        if self.args.yaw_only:
            self._align_stage = "YAW_ONLY"
            return self._align_stage
        if self.args.center_only:
            self._align_stage = "CENTER_ONLY"
            return self._align_stage

        angle = abs(float(st.get("angle_deg", 0.0)))
        offset_cm = abs(self._filtered_offset)
        yaw_ok = getattr(config, "YAW_ALIGNED_ANGLE_DEG", 4.0)
        lat_ok = getattr(config, "LATERAL_ALIGN_OFFSET_CM", 2.5)

        if getattr(config, "SEQUENTIAL_ALIGN", False):
            yaw_start = getattr(config, "YAW_FIRST_ANGLE_DEG", 10.0)
            lat_start = getattr(config, "LATERAL_START_OFFSET_CM", 3.0)
            if angle > yaw_start or (self._align_stage == "YAW_ALIGN" and angle > yaw_ok):
                self._align_stage = "YAW_ALIGN"
            elif offset_cm > lat_start or (self._align_stage == "LAT_ALIGN" and offset_cm > lat_ok):
                self._align_stage = "LAT_ALIGN"
            elif offset_cm <= lat_ok and angle <= yaw_ok:
                self._align_stage = "ALIGNED"
            else:
                self._align_stage = "CRUISE_READY"
            return self._align_stage

        if angle <= yaw_ok and offset_cm <= lat_ok:
            self._align_stage = "ALIGNED"
        else:
            self._align_stage = "DUAL_ALIGN"
        return self._align_stage

    def _compute_vx(self, st: dict, dt: float) -> float:
        if not self.args.forward:
            self._smooth_vx = 0.0
            return 0.0

        if getattr(config, "REQUIRE_LINE_FOR_FORWARD", True) and not st["valid"]:
            self._smooth_vx *= max(0.0, 1.0 - dt / 0.35)
            if self._smooth_vx < 0.005:
                self._smooth_vx = 0.0
            return self._vx_slew.step(self._smooth_vx, dt)

        if getattr(config, "SEQUENTIAL_ALIGN", True) and self._align_stage != "CRUISE_READY":
            self._smooth_quality = 0.0
            self._smooth_vx *= max(0.0, 1.0 - dt / 0.35)
            if self._smooth_vx < 0.005:
                self._smooth_vx = 0.0
            return self._vx_slew.step(self._smooth_vx, dt)

        if getattr(config, "ALIGN_FIRST", True):
            raw_q = self._track_quality(st)
            alpha_q = getattr(config, "QUALITY_SMOOTH_ALPHA", 0.32)
            self._smooth_quality = alpha_q * raw_q + (1.0 - alpha_q) * self._smooth_quality
            power = getattr(config, "FORWARD_QUALITY_POWER", 3.2)
            vx_target = config.FORWARD_SPEED * (self._smooth_quality ** power)
        else:
            vx_target = config.FORWARD_SPEED

        alpha_vx = getattr(config, "VX_SMOOTH_ALPHA", 0.18)
        self._smooth_vx = alpha_vx * vx_target + (1.0 - alpha_vx) * self._smooth_vx
        cap = getattr(config, "MAX_FORWARD_SPEED_CAP", config.FORWARD_SPEED)
        vx = min(self._smooth_vx, cap)
        return self._vx_slew.step(vx, dt)

    def _compute_cmds(self, st, dt):
        if not st["valid"]:
            vy, yaw = self._coast.update(False, 0.0, 0.0, dt)
            if vy == 0.0 and yaw == 0.0:
                self.line_pid.reset()
                self.yaw_pid.reset()
                self._filtered_offset = 0.0
                self._filtered_angle = 0.0
                self._yaw_angle_warmed = False
                self._yaw_align_active = False
                self._align_stage = "SEARCH"
                self._smooth_vy = 0.0
                self._smooth_yaw = 0.0
            vx = self._compute_vx(st, dt)
            return vx, vy, yaw, 0.0

        self._update_smooth_quality(st)
        alpha = config.OFFSET_FILTER_ALPHA
        raw = st["offset_cm"]
        if self._align_stage == "SEARCH":
            self._filtered_offset = raw
        else:
            self._filtered_offset = alpha * raw + (1 - alpha) * self._filtered_offset
        off = 0.0
        if abs(self._filtered_offset * config.PIXELS_PER_CM) >= config.OFFSET_DEADBAND_PX:
            off = self._filtered_offset

        stage = self._update_align_stage(st)
        filt_ang = self._filter_yaw_angle(float(st.get("angle_deg", 0.0)))

        if getattr(config, "SEQUENTIAL_ALIGN", False):
            line_err = self._line_error_cm(off)
            vy_raw = self.line_pid.update(line_err, dt)
            angle_scale = max(
                0.15,
                1.0 - abs(st["angle_deg"]) / getattr(config, "VY_ANGLE_SCALE_DEG", 28.0),
            )
            vy = vy_raw * angle_scale
            ang = float(st.get("angle_deg", 0.0))
            if abs(ang) < config.ANGLE_DEADBAND_DEG:
                ang = 0.0
            yaw = 0.0
            if getattr(config, "ALIGN_USE_YAW", True) and stage != "YAW_ALIGN":
                yaw_raw = self.yaw_pid.update(self._yaw_error_deg(ang), dt)
                alpha_yaw = getattr(config, "YAW_SMOOTH_ALPHA", 0.22)
                self._smooth_yaw = alpha_yaw * yaw_raw + (1.0 - alpha_yaw) * self._smooth_yaw
                yaw = self._smooth_yaw
            if stage == "YAW_ALIGN":
                vy = 0.0
                self._smooth_vy = 0.0
                self.line_pid.reset()
                yaw = self._yaw_rate_from_angle(filt_ang, dt)
                self._smooth_yaw = yaw
            if stage in ("LAT_ALIGN", "ALIGNED", "CRUISE_READY"):
                if stage == "LAT_ALIGN":
                    yaw *= getattr(config, "LAT_ALIGN_YAW_SCALE", 0.0)
                    self._smooth_yaw *= getattr(config, "LAT_ALIGN_YAW_SCALE", 0.0)
                    if getattr(config, "LAT_ALIGN_YAW_SCALE", 0.0) <= 0.0:
                        self.yaw_pid.reset()
                elif stage == "ALIGNED":
                    vy *= 0.35
                    yaw *= 0.35
                    self._smooth_vy *= 0.5
                    self._smooth_yaw *= 0.5
        else:
            vy_raw = self.line_pid.update(self._line_error_cm(off), dt)
            angle_scale = max(
                0.25,
                1.0 - abs(filt_ang) / getattr(config, "VY_ANGLE_SCALE_DEG", 28.0),
            )
            vy = vy_raw * angle_scale
            if getattr(config, "ALIGN_SOFT_YAW_PRIORITY", True):
                if abs(filt_ang) > getattr(config, "YAW_PRIORITY_ANGLE_DEG", 7.0):
                    vy *= getattr(config, "VY_DURING_YAW_SCALE", 0.35)
            yaw = 0.0
            if getattr(config, "ALIGN_USE_YAW", True):
                yaw = self._yaw_rate_from_angle(filt_ang, dt)
                if abs(self._filtered_offset) > getattr(config, "LATERAL_START_OFFSET_CM", 3.0):
                    yaw *= getattr(config, "YAW_DURING_LAT_SCALE", 0.55)
            if stage == "ALIGNED":
                vy *= 0.35        # keep micro corrections, not hard zero
                yaw *= 0.35
                self._smooth_vy *= 0.5
                self._smooth_yaw *= 0.5

        alpha_vy = getattr(config, "VY_SMOOTH_ALPHA", 0.18)
        self._smooth_vy = alpha_vy * vy + (1.0 - alpha_vy) * self._smooth_vy
        vy = self._smooth_vy

        cap = getattr(config, "MAX_LATERAL_SPEED_CAP", config.MAX_LATERAL_SPEED)
        vy = max(-cap, min(cap, vy))
        yaw_cap = getattr(config, "MAX_YAW_RATE_CAP", config.YAW_MAX_OUT)
        if stage == "YAW_ALIGN":
            yaw_cap = min(yaw_cap, getattr(config, "YAW_ALIGN_MAX_OUT", yaw_cap))
        yaw = max(-yaw_cap, min(yaw_cap, yaw))

        if (
            stage == "CRUISE_READY"
            and off != 0.0
            and filt_ang != 0.0
        ):
            damp = getattr(config, "CROSS_AXIS_DAMP", 1.0)
            vy *= damp
            yaw *= damp

        vy = self._vy_slew.step(vy, dt)
        yaw = self._yaw_slew.step(yaw, dt)
        if st.get("held"):
            scale = getattr(config, "GUTTER_HELD_CMD_SCALE", 1.0)
            vy *= scale
            yaw *= scale
        vy, yaw = self._coast.update(True, vy, yaw, dt)

        vx = self._compute_vx(st, dt)
        max_horiz = getattr(config, "MAX_HORIZ_SPEED", 0.0)
        if max_horiz > 0:
            horiz = math.hypot(vx, vy)
            if horiz > max_horiz:
                scale = max_horiz / horiz
                vx *= scale
                vy *= scale
        return vx, vy, yaw, off

    def _log(self, st, vx, vy, yaw, vz, reason):
        hold_tag = " held" if st.get("held") else ""
        ff = " FIRST_FLIGHT" if getattr(config, "FIRST_FLIGHT", False) else ""
        yo = " YAW-ONLY" if self.args.yaw_only else (" CENTER-ONLY" if self.args.center_only else "")
        mode_tag = f" {st.get('blue_mode', st.get('mode', ''))}" if st.get("blue_mode") or st.get("mode") else ""
        tof_tag = ""
        if self._left_tof_cm is not None:
            mount = getattr(config, "LEFT_TOF_MOUNT_OFFSET_CM", 30)
            prop_cm = max(self._left_tof_cm - mount, 0.0)
            tof_tag = f" left={self._left_tof_cm:.0f}cm prop~{prop_cm:.0f}cm"
        alt_tag = ""
        if getattr(config, "ALT_RNG_HOLD_ENABLED", False) and self._alt_target_m is not None:
            alt_tag = f" tgt={self._alt_target_m:.2f}m vz={vz:+.3f}"
        print(
            f"valid={'Y' if st['valid'] else 'N'}{hold_tag}{mode_tag} stage={self._align_stage} "
            f"off={st['offset_cm']:+.1f}cm filt={self._filtered_offset:+.1f}cm "
            f"ang={st['angle_deg']:+.1f} filt_ang={self._filtered_angle:+.1f} q={self._smooth_quality:.2f}{tof_tag}{alt_tag} "
            f"vx={vx:+.3f} vy={vy:+.3f} yaw={yaw:+.3f} "
            f"[{reason}]{ff}{yo}",
            flush=True,
        )

    def run(self):
        mode = (
            "YAW-ONLY" if self.args.yaw_only
            else ("CENTER-ONLY" if self.args.center_only else ("vx+vy+yaw" if self.args.forward else "dual align vy+yaw"))
        )
        print("=" * 65, flush=True)
        print(f"GUTTER -> PID -> FC TEST  ({mode})", flush=True)
        if getattr(config, "FIRST_FLIGHT", False):
            print(
                f"FIRST_FLIGHT: vx_cap={config.MAX_FORWARD_SPEED_CAP:.2f} "
                f"vy_cap={config.MAX_LATERAL_SPEED_CAP:.2f} "
                f"yaw_cap={config.MAX_YAW_RATE_CAP:.2f}",
                flush=True,
            )
        if getattr(config, "ALT_RNG_HOLD_ENABLED", False):
            fixed_tgt = getattr(config, "ALT_RNG_TARGET_M", 0.0)
            if fixed_tgt > 0:
                print(f"ALT_HOLD: 3588 rng PID -> vz, target={fixed_tgt:.2f}m (fixed)", flush=True)
            else:
                print("ALT_HOLD: 3588 rng PID -> vz, target=capture on arm", flush=True)
        elif getattr(config, "FC_ALTITUDE_HOLD", True):
            print("ALT_HOLD: FC onboard (GUIDED, vz ignored; configure RFND on FC)", flush=True)
        if not self.args.dry_run:
            print(
                f"SAFETY: lost>{getattr(config, 'LINE_LOST_TIMEOUT', 1.2):.1f}s "
                f"-> Loiter | GUTTER_LOST_HOVER="
                f"{getattr(config, 'GUTTER_LOST_HOVER', True)}",
                flush=True,
            )
        if self.args.dry_run:
            telem = " + telemetry" if self.fc is not None else ""
            print(f"DRY RUN: PID only, no velocity commands{telem}", flush=True)
        print("=" * 65, flush=True)

        last = time.time()
        while self.running:
            now = time.time()
            if self.args.seconds > 0 and now - self._t0 >= self.args.seconds:
                break

            dt = now - last
            last = now
            if dt <= 0:
                dt = 0.001

            self._update_left_tof(now)
            self._update_armed_state(now)
            st = self.detector.get_gutter_state()
            is_single = st.get("mode", "") == "single"
            if self.args.yaw_only:
                vx, vy, yaw, _ = self._compute_yaw_only_cmds(st, dt)
            elif self.args.center_only:
                vx, vy, yaw, _ = self._compute_center_only_cmds(st, dt)
            elif is_single:
                # Simple PID path — same as original test_line_fc_loop.py
                if not st["valid"]:
                    vy, yaw = self._coast.update(False, 0.0, 0.0, dt)
                    if vy == 0.0 and yaw == 0.0:
                        self.line_pid.reset()
                        self.yaw_pid.reset()
                    vx = 0.0
                    self._align_stage = "SIMPLE"
                else:
                    alpha = config.OFFSET_FILTER_ALPHA
                    raw = st["offset_cm"]
                    self._filtered_offset = alpha * raw + (1.0 - alpha) * self._filtered_offset
                    raw_ang = float(st.get("angle_deg", 0.0))
                    self._filtered_angle = alpha * raw_ang + (1.0 - alpha) * self._filtered_angle
                    off = 0.0
                    if abs(self._filtered_offset * config.PIXELS_PER_CM) >= config.OFFSET_DEADBAND_PX:
                        off = self._filtered_offset
                    vy = self.line_pid.update(off, dt)
                    ang = st["angle_deg"]
                    if abs(ang) < config.ANGLE_DEADBAND_DEG:
                        ang = 0.0
                    yaw = self.yaw_pid.update(-ang, dt)
                    vy = max(-config.MAX_LATERAL_SPEED, min(config.MAX_LATERAL_SPEED, vy))
                    yaw_cap = getattr(config, "MAX_YAW_RATE_CAP", config.YAW_MAX_OUT)
                    yaw = max(-yaw_cap, min(yaw_cap, yaw))
                    vy, yaw = self._coast.update(True, vy, yaw, dt)
                    vx = 0.0
                    self._align_stage = "SIMPLE"
                tof_emergency = False
            else:
                vx, vy, yaw, _ = self._compute_cmds(st, dt)
            if not is_single:
                vx, vy, yaw = self._apply_stable_track_gate(st, now, vx, vy, yaw)
            vx, vy, yaw, tof_emergency = self._apply_left_tof_safety(vx, vy, yaw, now)
            if not is_single:
                vx, vy, yaw = self._quality_gate(st, vx, vy, yaw)
                vx, vy, yaw = self._apply_cmd_deadzone(vx, vy, yaw, st)
            if self._arm_settle_active(now):
                vx, vy, yaw = self._hover_zero()
            reason = "OK"
            vz = 0.0
            send_fc = (not self.args.dry_run) and (self.fc is not None)
            fc_live = send_fc
            fc_sending = False
            need_loiter = False
            err = None

            if self.args.dry_run:
                reason = self._tof_reason or "dry-run"
                if self.fc is not None:
                    vz = self._compute_vz(dt)
            elif self.fc is None:
                reason = "no-fc"
            elif self._emergency_latched:
                reason = f"EMERG->{self.fc.mode[:8]}"
                self._maybe_send_fc(send_fc, now, 0.0, 0.0, 0.0, 0.0)
            elif self.args.armed_only and not self.fc.armed:
                # On the ground the camera may not see the gutter yet. Do not
                # latch a lost-track emergency before takeoff/arming.
                reason = "need armed"
                vx, vy, yaw = self._hover_zero()
            else:
                self._ensure_guided_mode(now)
                if tof_emergency:
                    err, need_loiter = self._tof_reason, True
                else:
                    err, need_loiter = self._safety_check(st, now)
                if err:
                    if getattr(config, "GUTTER_LOST_HOVER", True) and not self._tracking_ok(st):
                        vx, vy, yaw = self._hover_zero()
                    if need_loiter:
                        self._emergency_fallback(err)
                        reason = f"EMERG->{self.fc.mode[:8]}"
                    else:
                        reason = err
                elif not self.fc.mode_allows_velocity():
                    reason = f"RC mode={self.fc.mode} (switch GUIDED when airborne)"
                    vx, vy, yaw = self._hover_zero()
                else:
                    if (
                        getattr(config, "GUTTER_LOST_HOVER", True)
                        and not self._tracking_ok(st)
                    ):
                        vx, vy, yaw = self._hover_zero()

                alt_ok = (
                    getattr(config, "ALT_RNG_HOLD_ENABLED", False)
                    and not tof_emergency
                    and not self._emergency_latched
                    and self.fc.mode_allows_velocity()
                    and not (err and need_loiter)
                )
                if self._arm_settle_active(now):
                    reason = "arm settle"
                elif self._gate_reason:
                    reason = self._gate_reason
                elif abs(vy) > 0.001 or abs(yaw) > 0.001:
                    if self.args.yaw_only:
                        reason = "YAW-ONLY"
                    elif self.args.center_only:
                        reason = "CENTER-ONLY"
                    elif not self._track_stable_ok(st, now):
                        reason = "wait stable PAIR"
                    else:
                        reason = f"GUIDED {self._align_stage}"
                if alt_ok:
                    vz = self._compute_vz(dt)
                self._maybe_send_fc(send_fc, now, vx, vy, vz, yaw)
                fc_sending = send_fc and self.fc.mode_allows_velocity() and not (err and need_loiter)

            if now - self._last_log >= self.args.log_every:
                self._log(st, vx, vy, yaw, vz, reason)
                self._last_log = now

            if self.preview:
                st["fps"] = self.detector.get_fps()
                self.preview.update(
                    self.detector, st, vx, vy, yaw,
                    extra={
                        "reason": reason,
                        "mode": self.fc.mode if self.fc else "dry-run",
                        "armed": self.fc.armed if self.fc else False,
                        "fc_live": fc_live,
                        "fc_sending": fc_sending,
                        "dry_run": self.args.dry_run,
                        "quality": self._smooth_quality,
                        "align_stage": self._align_stage,
                        "left_tof_cm": self._left_tof_cm if self._left_tof_fresh(now) else 0.0,
                        "left_tof_fresh": self._left_tof_fresh(now),
                        "left_prop_cm": max((self._left_tof_cm or 0.0) - getattr(config, "LEFT_TOF_MOUNT_OFFSET_CM", 30), 0.0) if self._left_tof_fresh(now) else 0.0,
                        "left_tof_push_cm": getattr(config, "LEFT_TOF_PUSH_CM", 70),
                        "left_tof_block_cm": getattr(config, "LEFT_TOF_BLOCK_CM", 60),
                        "left_tof_emergency_cm": getattr(config, "LEFT_TOF_EMERGENCY_CM", 50),
                        "emergency": self._emergency_latched,
                        "forward": self.args.forward,
                        "yaw_only": self.args.yaw_only,
                        "center_only": self.args.center_only,
                        "filtered_angle_deg": self._filtered_angle,
                        "yaw_align_active": self._yaw_align_active,
                        "altitude_m": self.fc.relative_alt_m if self.fc else 0.0,
                        "relative_alt_m": self.fc.relative_alt_m if self.fc else 0.0,
                        "rangefinder_m": self.fc.rangefinder_m if self.fc else 0.0,
                        "rangefinder_fresh": self.fc.rangefinder_fresh() if self.fc else False,
                        "alt_target_m": self._alt_target_m if self._alt_target_m is not None else 0.0,
                        "alt_hold": getattr(config, "ALT_RNG_HOLD_ENABLED", False),
                        "vz_cmd": vz,
                        "gate_reason": self._gate_reason,
                        "battery_v": self.fc.battery_voltage if self.fc else 0.0,
                        "battery_pct": self.fc.battery_remaining if self.fc else -1,
                    },
                )

            time.sleep(0.005)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--device", type=int, default=None, help="Camera /dev/videoN")
    parser.add_argument("--dry-run", action="store_true", help="PID only, no FC send")
    parser.add_argument("--telemetry-in-dry-run", action="store_true", default=True, help="Read FC telemetry during dry-run, but never send velocity")
    parser.add_argument("--armed-only", action="store_true", help="Send only when armed")
    parser.add_argument("--forward", action="store_true", help="Enable slow forward vx (ALIGN_FIRST)")
    parser.add_argument("--yaw-only", action="store_true", help="Yaw align only (vx=vy=0)")
    parser.add_argument("--center-only", action="store_true", help="Center on red line only (vx=yaw=0)")
    parser.add_argument("--no-preview", action="store_true", help="Disable HTTP preview on :8080")
    parser.add_argument("--preview-port", type=int, default=8080, help="Preview HTTP port")
    parser.add_argument("--request-guided", action="store_true", help="Auto-request GUIDED (default: RC switches mode manually)")
    parser.add_argument("--seconds", type=float, default=0.0, help="Stop after N sec (0=forever)")
    parser.add_argument("--log-every", type=float, default=0.4)
    args = parser.parse_args()

    t = GutterFCLoopTest(args)
    if not t.setup():
        sys.exit(1)

    def on_sig(*_):
        print("\nStopping...", flush=True)
        t.stop()
        sys.exit(0)

    signal.signal(signal.SIGINT, on_sig)
    signal.signal(signal.SIGTERM, on_sig)
    try:
        t.run()
    finally:
        t.stop()


if __name__ == "__main__":
    main()
