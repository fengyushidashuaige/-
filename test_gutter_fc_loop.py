#!/usr/bin/env python3
"""Gutter offset -> PID -> MAVLink velocity (closed loop test).

Safe progression:
  1) Dry run (no FC commands):
       CAMERA_DEVICE=23 python3 test_gutter_fc_loop.py --dry-run

  2) FC link only, GUIDED disarmed (zero velocity):
       python3 test_gutter_fc_loop.py --request-guided --seconds 10

  3) Hover + align only (no forward):
       CAMERA_DEVICE=23 python3 test_gutter_fc_loop.py --armed-only --device 23

  4) First outdoor crawl (slow forward, FIRST_FLIGHT=1 in config):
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
        self.alt_pid = PID(
            kp=getattr(config, "ALT_RNG_KP", 1.0),
            ki=getattr(config, "ALT_RNG_KI", 0.06),
            kd=getattr(config, "ALT_RNG_KD", 0.30),
            max_i=getattr(config, "ALT_RNG_MAX_I", 0.12),
            max_out=getattr(config, "ALT_RNG_MAX_VZ", 0.18),
        )
        self._filtered_offset = 0.0
        self._smooth_vy = 0.0
        self._smooth_yaw = 0.0
        self._smooth_vx = 0.0
        self._smooth_vz = 0.0
        self._smooth_quality = 0.0
        self._filtered_rng_m = None
        self._alt_target_m = None
        self._fc_was_armed = False
        self._vy_slew = SlewLimiter(getattr(config, "CMD_SLEW_VY", 0.42))
        self._yaw_slew = SlewLimiter(getattr(config, "CMD_SLEW_YAW", 0.48))
        self._vx_slew = SlewLimiter(getattr(config, "CMD_SLEW_VX", 0.12))
        self._vz_slew = SlewLimiter(getattr(config, "ALT_RNG_SLEW", 0.45))
        self._coast = CommandCoast(getattr(config, "CMD_COAST_SEC", 1.40))
        self._track_lost_at = None
        self._emergency_latched = False
        self._last_log = 0.0
        self._t0 = time.time()
        self._align_stage = "SEARCH"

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
            return f"NO GUTTER {lost_for:.1f}s", True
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
        if getattr(config, "AUTO_FALLBACK_MODE", True) and self.fc.armed:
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

    def _update_align_stage(self, st: dict) -> str:
        if not st["valid"]:
            self._align_stage = "SEARCH"
            return self._align_stage

        angle = abs(float(st.get("angle_deg", 0.0)))
        offset = abs(self._filtered_offset)
        yaw_first = getattr(config, "YAW_FIRST_ANGLE_DEG", 8.0)
        yaw_ok = getattr(config, "YAW_ALIGNED_ANGLE_DEG", 4.0)
        lat_ok = getattr(config, "LATERAL_ALIGN_OFFSET_CM", 8.0)
        recenter = getattr(config, "ALIGN_RECENTER_OFFSET_CM", 12.0)

        if angle > yaw_first:
            self._align_stage = "YAW_ALIGN"
        elif self._align_stage == "YAW_ALIGN" and angle > yaw_ok:
            self._align_stage = "YAW_ALIGN"
        elif offset > recenter:
            self._align_stage = "LAT_ALIGN"
        elif self._align_stage == "LAT_ALIGN" and offset > lat_ok:
            self._align_stage = "LAT_ALIGN"
        else:
            self._align_stage = "CRUISE_READY"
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
                self._align_stage = "SEARCH"
                self._smooth_vy = 0.0
                self._smooth_yaw = 0.0
            vx = self._compute_vx(st, dt)
            return vx, vy, yaw, 0.0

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
        line_err = -off if getattr(config, "LINE_PID_NEGATE", True) else off
        vy_raw = self.line_pid.update(line_err, dt)
        angle_scale = max(
            0.3,
            1.0 - abs(st["angle_deg"]) / getattr(config, "VY_ANGLE_SCALE_DEG", 28.0),
        )
        vy = vy_raw * angle_scale

        ang = st["angle_deg"]
        if abs(ang) < config.ANGLE_DEADBAND_DEG:
            ang = 0.0
        yaw_err = ang if getattr(config, "YAW_PID_NEGATE", True) else -ang
        yaw_raw = self.yaw_pid.update(yaw_err, dt)
        alpha_yaw = getattr(config, "YAW_SMOOTH_ALPHA", 0.22)
        self._smooth_yaw = alpha_yaw * yaw_raw + (1.0 - alpha_yaw) * self._smooth_yaw
        yaw = self._smooth_yaw

        if getattr(config, "SEQUENTIAL_ALIGN", True) and stage == "YAW_ALIGN":
            vy = 0.0
            self._smooth_vy = 0.0
            self.line_pid.reset()

        alpha_vy = getattr(config, "VY_SMOOTH_ALPHA", 0.18)
        self._smooth_vy = alpha_vy * vy + (1.0 - alpha_vy) * self._smooth_vy
        vy = self._smooth_vy

        cap = getattr(config, "MAX_LATERAL_SPEED_CAP", config.MAX_LATERAL_SPEED)
        vy = max(-cap, min(cap, vy))
        yaw_cap = getattr(config, "MAX_YAW_RATE_CAP", config.YAW_MAX_OUT)
        yaw = max(-yaw_cap, min(yaw_cap, yaw))
        vy = self._vy_slew.step(vy, dt)
        yaw = self._yaw_slew.step(yaw, dt)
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
            f"ang={st['angle_deg']:+.1f} q={self._smooth_quality:.2f}{tof_tag}{alt_tag} "
            f"vx={vx:+.3f} vy={vy:+.3f} yaw={yaw:+.3f} "
            f"[{reason}]{ff}",
            flush=True,
        )

    def run(self):
        mode = "vx+vy+yaw" if self.args.forward else "vy+yaw (vx=0)"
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
            st = self.detector.get_gutter_state()
            vx, vy, yaw, _ = self._compute_cmds(st, dt)
            vx, vy, yaw, tof_emergency = self._apply_left_tof_safety(vx, vy, yaw, now)
            reason = "OK"
            vz = 0.0
            send_fc = (not self.args.dry_run) and (self.fc is not None)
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
                if send_fc:
                    self.fc.send_velocity(0, 0, 0, 0)
            elif self.args.armed_only and not self.fc.armed:
                # On the ground the camera may not see the gutter yet. Do not
                # latch a lost-track emergency before takeoff/arming.
                reason = "need armed"
                vx, vy, yaw = self._hover_zero()
            else:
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
                    reason = f"mode={self.fc.mode}"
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
                if alt_ok:
                    vz = self._compute_vz(dt)
                if send_fc:
                    self.fc.send_velocity(vx, vy, vz, yaw)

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
                        "altitude_m": self.fc.relative_alt_m if self.fc else 0.0,
                        "relative_alt_m": self.fc.relative_alt_m if self.fc else 0.0,
                        "rangefinder_m": self.fc.rangefinder_m if self.fc else 0.0,
                        "rangefinder_fresh": self.fc.rangefinder_fresh() if self.fc else False,
                        "alt_target_m": self._alt_target_m if self._alt_target_m is not None else 0.0,
                        "alt_hold": getattr(config, "ALT_RNG_HOLD_ENABLED", False),
                        "vz_cmd": vz,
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
    parser.add_argument("--no-preview", action="store_true", help="Disable HTTP preview on :8080")
    parser.add_argument("--preview-port", type=int, default=8080, help="Preview HTTP port")
    parser.add_argument("--request-guided", action="store_true", help="Request GUIDED first")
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
