# Main flight controller: orchestrates line detection, TOF sensors, MAVLink
# Runs PID control loop at 30+ Hz to follow blue tape line

import argparse
import math
import time
import signal
import sys
from typing import Optional
import config
from pid import PID, SlewLimiter
from line_detector import LineDetector
from tof_reader import TFMiniReader
from mavlink_comm import MAVLinkComm
from flight_preview import FlightPreview


class FlightController:
    def __init__(self):
        self.line_detector = None
        self.wall_tof = None
        self.alt_tof = None
        self.mavlink = None

        self.line_pid = PID(
            kp=config.LINE_KP, ki=config.LINE_KI, kd=config.LINE_KD,
            max_i=config.LINE_MAX_I, max_out=config.LINE_MAX_OUT
        )
        self.wall_pid = PID(
            kp=config.WALL_KP, ki=config.WALL_KI, kd=config.WALL_KD,
            max_i=config.WALL_MAX_I, max_out=config.WALL_MAX_OUT
        )
        self.yaw_pid = PID(
            kp=config.YAW_KP, ki=config.YAW_KI, kd=config.YAW_KD,
            max_i=config.YAW_MAX_I, max_out=config.YAW_MAX_OUT
        )

        self.running = False
        self.line_lost_at = None
        self.wall_distance = None
        self.altitude = None

        # Low-pass filtered offset
        self._filtered_offset = 0.0
        self.preview = None
        self._enable_preview = True
        self._emergency_latched = False
        self._log_timer = 0.0
        self._loop_count = 0
        self._yaw_only = False
        self._no_forward = False
        self._lateral_only = False
        self._align_first = True
        self._smooth_vy = 0.0
        self._smooth_yaw = 0.0
        self._smooth_vx = 0.0
        self._smooth_quality = 0.0
        self._follow_phase = "ALIGN"
        self._vy_slew = SlewLimiter(getattr(config, "CMD_SLEW_VY", 0.28))
        self._yaw_slew = SlewLimiter(getattr(config, "CMD_SLEW_YAW", 0.35))
        self._last_fc_send = 0.0
        self._last_fc_tx_log = 0.0
        self._armed_at = None
        self._was_armed = False
        self._filt_yaw_angle = 0.0
        self._filt_yaw_inited = False
        self._center_locked = False
        self._center_enter_since = None
        self._guided_at = None
        self._was_guided_vel = False
        self._track_valid_since = None

    def _simple_filter_offset(self, raw_offset_cm: float) -> float:
        alpha = getattr(config, "OFFSET_FILTER_ALPHA", 0.25)
        self._filtered_offset = alpha * raw_offset_cm + (1.0 - alpha) * self._filtered_offset
        return self._filtered_offset

    def _simple_offset_for_control(self) -> float:
        dead = getattr(config, "OFFSET_CENTER_DEADBAND_CM", 2.5)
        if abs(self._filtered_offset) < dead:
            return 0.0
        return self._filtered_offset

    def _use_simple_pipeline(self) -> bool:
        return getattr(config, "SIMPLE_FC_PIPELINE", True)

    def _compute_simple_vy(self, offset_for_pid: float) -> float:
        if offset_for_pid == 0.0:
            return 0.0
        gain = getattr(config, "LINE_VY_GAIN", 0.005)
        return max(
            -config.MAX_LATERAL_SPEED,
            min(config.MAX_LATERAL_SPEED, gain * self._line_lateral_error(offset_for_pid)),
        )

    def setup(self) -> bool:
        self.line_detector = LineDetector()
        if not self.line_detector.open():
            print("[CTRL] Failed to open camera")
            return False

        self.wall_tof = None
        if getattr(config, "WALL_FOLLOW_ENABLED", False):
            self.wall_tof = TFMiniReader(config.WALL_TOF_PORT, config.TOF_BAUD)
            if self.wall_tof.open():
                print(f"[CTRL] Wall TOF open: {config.WALL_TOF_PORT}")
            else:
                print(f"[CTRL] Warning: wall TOF not available on {config.WALL_TOF_PORT}")
                self.wall_tof = None

        self.alt_tof = TFMiniReader(config.ALT_TOF_PORT, config.TOF_BAUD)
        if not self.alt_tof.open():
            print("[CTRL] Warning: alt TOF not available")

        self.mavlink = MAVLinkComm()
        if not self.mavlink.connect():
            print("[CTRL] Failed to connect MAVLink")
            return False

        if self._enable_preview:
            self.preview = FlightPreview()
            self.preview.start(self.line_detector)

        if self._yaw_only:
            mode = "YAW-ONLY"
        elif self._lateral_only:
            mode = "LATERAL-ONLY"
        elif self._no_forward:
            mode = "LAT+YAW"
        elif self._align_first and getattr(config, "ALIGN_FIRST", True):
            mode = "ALIGN->CRUISE"
        else:
            mode = "FULL"
        tank = " TANK-SAFE" if getattr(config, "TANK_SAFE_MODE", False) else ""
        print(f"[CTRL] All systems ready. control={mode}{tank}")
        return True

    def _update_preview(self, line_state, vx, vy, yaw_cmd, status, tx_vx=0.0, tx_vy=0.0, tx_yaw=0.0,
                        yaw_err=0.0, ctrl_auth=0.0, filt_offset_cm=0.0, tx_streaming=False):
        if not self.preview:
            return
        self.preview.update(
            valid=line_state["valid"],
            offset_cm=line_state["offset_cm"],
            raw_offset_cm=float(line_state.get("raw_offset_cm", line_state["offset_cm"])),
            filt_offset_cm=float(filt_offset_cm),
            angle_deg=line_state["angle_deg"],
            raw_angle_deg=float(line_state.get("raw_angle_deg", line_state["angle_deg"])),
            yaw_err=float(yaw_err),
            vx=vx,
            vy=vy,
            yaw=yaw_cmd,
            tx_vx=tx_vx,
            tx_vy=tx_vy,
            tx_yaw=tx_yaw,
            tx_active=(
                self.mavlink.armed
                and self.mavlink.mode_allows_velocity()
                and (abs(tx_vy) > 0.001 or abs(tx_yaw) > 0.001)
            ),
            tx_streaming=(
                self.mavlink.armed
                and (abs(tx_vy) > 0.001 or abs(tx_yaw) > 0.001)
            ),
            fc_accepts=self.mavlink.mode_allows_velocity(),
            ctrl_auth=float(ctrl_auth),
            mode=self.mavlink.mode,
            armed=self.mavlink.armed,
            status=status,
            line_status="BLUE OK" if line_state["valid"] else "NO BLUE",
            fps=float(self.line_detector.get_fps()),
            alt_m=self.mavlink.altitude,
            wall_cm=self.wall_distance if self.wall_distance is not None else -1,
            battery_v=float(self.mavlink.battery_voltage or 0.0),
            battery_pct=int(self.mavlink.battery_remaining),
        )
    def _abort_check(self):
        """Serious faults (not wrong FC mode). Returns (error, request_loiter)."""
        if not self.mavlink.heartbeat_ok():
            request_loiter = getattr(config, "HEARTBEAT_ABORT_REQUEST_LOITER", False)
            return "MAVLink heartbeat lost", request_loiter

        if self.wall_tof and self.wall_tof._ser:
            wd = self.wall_tof.get_last_distance()
            if wd is not None and 0 < wd < config.WALL_MIN_CM:
                return f"WALL TOO CLOSE: {wd}cm < {config.WALL_MIN_CM}cm", True

        if self.line_lost_at is not None:
            lost_for = time.time() - self.line_lost_at
            if lost_for > config.LINE_LOST_TIMEOUT:
                request_loiter = getattr(config, "LINE_LOST_REQUEST_LOITER", False)
                return f"Line lost for {lost_for:.1f}s", request_loiter

        return None, False

    def _arm_settle_active(self, now: float) -> bool:
        if self._no_forward:
            return False
        if self._armed_at is None:
            return False
        settle = getattr(config, "ARM_SETTLE_SEC", 2.0)
        return (now - self._armed_at) < settle

    def _maybe_send_velocity(self, vx: float, vy: float, vz: float, yaw: float, now: float):
        if self.mavlink is None:
            return
        interval = 1.0 / max(getattr(config, "FC_CMD_RATE_HZ", 20), 1)
        if (now - self._last_fc_send) < interval:
            return
        self.mavlink.send_velocity(vx, vy, vz, yaw)
        self._last_fc_send = now
        if (
            self.mavlink.armed
            and (abs(vy) > 0.005 or abs(yaw) > 0.005)
            and (now - self._last_fc_tx_log) >= 1.0
        ):
            print(
                f"[FC TX] mode={self.mavlink.mode} armed={self.mavlink.armed} "
                f"vx={vx:+.3f} vy={vy:+.3f} yaw={yaw:+.3f}",
                flush=True,
            )
            self._last_fc_tx_log = now
        elif (
            self.mavlink.armed
            and self.mavlink.mode_allows_velocity()
            and (now - self._last_fc_tx_log) >= 2.0
        ):
            print(
                f"[FC TX] mode={self.mavlink.mode} armed={self.mavlink.armed} "
                f"vx={vx:+.3f} vy={vy:+.3f} yaw={yaw:+.3f} (keepalive)",
                flush=True,
            )
            self._last_fc_tx_log = now

    @staticmethod
    def _line_lateral_error(offset_cm: float) -> float:
        """PID error for vy. offset=tape_x-center_x; tape right -> vy>0."""
        if getattr(config, "LINE_PID_NEGATE", False):
            return -offset_cm
        return offset_cm

    @staticmethod
    def _line_yaw_error(angle_deg: float) -> float:
        """yaw_rate ∝ -angle: CW positive angle -> CCW correction (yaw_rate<0)."""
        if getattr(config, "YAW_PID_NEGATE", False):
            return angle_deg
        return -angle_deg

    @staticmethod
    def _simple_yaw_rate(angle_deg: float, yaw_only: bool = False) -> float:
        gain = getattr(config, "YAW_RATE_GAIN", 0.012)
        err = FlightController._line_yaw_error(angle_deg)
        cap = getattr(config, "YAW_MAX_OUT", 0.15)
        out = max(-cap, min(cap, gain * err))
        if yaw_only:
            min_rate = getattr(config, "YAW_TEST_MIN_RATE", 0.0)
            min_ang = getattr(config, "YAW_TEST_MIN_ANGLE_DEG", 4.0)
            if min_rate > 0 and abs(angle_deg) >= min_ang:
                if out > 0:
                    out = max(out, min_rate)
                elif out < 0:
                    out = min(out, -min_rate)
        return out

    def _apply_safety_limits(self, vx: float, vy: float, yaw_cmd: float,
                             line_state: dict):
        """Hard caps for tank/indoor — safety over performance."""
        if not getattr(config, "TANK_SAFE_MODE", False):
            return vx, vy, yaw_cmd

        if getattr(config, "REQUIRE_LINE_FOR_FORWARD", True) and not line_state["valid"]:
            vx = 0.0

        vx = min(vx, getattr(config, "MAX_FORWARD_SPEED_CAP", vx))
        lat_cap = getattr(config, "MAX_LATERAL_SPEED_CAP", config.MAX_LATERAL_SPEED)
        vy = max(-lat_cap, min(lat_cap, vy))
        yaw_cap = getattr(config, "MAX_YAW_RATE_CAP", config.YAW_MAX_OUT)
        yaw_cmd = max(-yaw_cap, min(yaw_cap, yaw_cmd))

        max_horiz = getattr(config, "MAX_HORIZ_SPEED", 0.0)
        if max_horiz > 0:
            horiz = math.hypot(vx, vy)
            if horiz > max_horiz:
                scale = max_horiz / horiz
                vx *= scale
                vy *= scale
        return vx, vy, yaw_cmd

    def _emergency_fallback(self, reason: str):
        """Stop velocity cmds and request Loiter; latch until line OK + GUIDED again."""
        if self._emergency_latched:
            return
        self._emergency_latched = True
        self.mavlink.send_velocity(0, 0, 0, 0)
        self.line_pid.reset()
        self.wall_pid.reset()
        self.yaw_pid.reset()
        self._reset_track_state()
        self._smooth_vy = 0.0
        self._smooth_yaw = 0.0
        self._vy_slew.reset(0.0)
        self._yaw_slew.reset(0.0)
        mode = ""
        if getattr(config, "AUTO_FALLBACK_MODE", True) and self.mavlink.armed:
            mode = self.mavlink.request_safe_mode()
        print(
            f"[CTRL] EMERGENCY: {reason} -> zero velocity"
            + (f", requested {mode}" if mode else ", RC switch Loiter!"),
            flush=True,
        )

    def _log_state(self, line_state: dict, vy_cmd: float, yaw_cmd: float,
                   raw_offset: float, dt: float, vx_cmd: float = 0.0,
                   error_msg: str = None, phase: str = ""):
        now = time.time()
        if error_msg is None and now - self._log_timer < 0.5:
            return
        self._log_timer = now
        status = "SAFE" if error_msg is None else f"STOP:{error_msg[:30]}"
        print(
            f"[{status}] "
            f"line:{'OK' if line_state['valid'] else 'LOST'} "
            f"off={self._filtered_offset:+.1f}cm raw={raw_offset:+.1f}cm "
            f"ang={line_state['angle_deg']:+.1f}deg "
            f"vy={vy_cmd:+.3f}m/s "
            f"yaw={yaw_cmd:+.3f}rad/s "
            f"vx={vx_cmd:.2f}m/s "
            f"mode={self.mavlink.mode} armed={self.mavlink.armed} "
            f"{phase}"
            f"alt={self.mavlink.altitude:.1f}m "
            f"FPS={self.line_detector.get_fps():.0f} "
            f"dt={dt*1000:.0f}ms",
            flush=True,
        )

    def _reset_track_state(self):
        self._follow_phase = "ALIGN"
        self._smooth_quality = 0.0
        self._smooth_vx = 0.0

    def _raw_track_quality(self, line_state: dict) -> float:
        if not line_state["valid"]:
            return 0.0
        off = abs(self._filtered_offset)
        ang = abs(line_state["angle_deg"])
        lose_off = max(getattr(config, "LOSE_ALIGN_OFFSET_CM", 14.0), 1.0)
        lose_ang = max(getattr(config, "LOSE_ALIGN_ANGLE_DEG", 15.0), 1.0)
        off_q = max(0.0, 1.0 - off / lose_off)
        ang_q = max(0.0, 1.0 - ang / lose_ang)
        return min(off_q, ang_q)

    def _update_track_quality(self, line_state: dict) -> float:
        raw_q = self._raw_track_quality(line_state)
        alpha_q = getattr(config, "QUALITY_SMOOTH_ALPHA", 0.45)
        self._smooth_quality = alpha_q * raw_q + (1.0 - alpha_q) * self._smooth_quality
        thresh = getattr(config, "CRUISE_QUALITY_THRESHOLD", 0.55)
        self._follow_phase = "CRUISE" if self._smooth_quality >= thresh else "ALIGN"
        return self._smooth_quality

    def _compute_forward_speed(self, line_state: dict, now: float) -> float:
        if self._no_forward or self._yaw_only:
            return 0.0

        use_align = self._align_first and getattr(config, "ALIGN_FIRST", True)
        if use_align:
            quality = self._update_track_quality(line_state)
            power = getattr(config, "FORWARD_QUALITY_POWER", 2.0)
            vx_target = config.FORWARD_SPEED * (quality ** power)
            alpha_vx = getattr(config, "VX_SMOOTH_ALPHA", 0.38)
            self._smooth_vx = alpha_vx * vx_target + (1.0 - alpha_vx) * self._smooth_vx
            return self._smooth_vx

        if line_state["valid"]:
            max_off = max(abs(self._filtered_offset), 1.0)
            speed_factor = 1.0 - min(max_off / 35.0, 0.75)
            vx = config.FORWARD_SPEED_MIN + (
                config.FORWARD_SPEED - config.FORWARD_SPEED_MIN
            ) * speed_factor
        else:
            vx = config.FORWARD_SPEED_SLOW
        return max(config.FORWARD_SPEED_MIN, min(config.FORWARD_SPEED, vx))

    def run(self):
        self.running = True
        print("[CTRL] Control loop starting...")
        last_time = time.time()

        while self.running:
            now = time.time()
            dt = now - last_time
            last_time = now

            try:
                line_state = self.line_detector.get_line_state()
            except Exception as exc:
                print(f"[CTRL] detect error: {exc}", flush=True)
                time.sleep(0.02)
                continue

            self._loop_count += 1
            if self.wall_tof and self.wall_tof._ser:
                if self._loop_count % 5 == 0:
                    wd = self.wall_tof.read_distance()
                    if wd is not None:
                        self.wall_distance = wd
                elif self.wall_distance is None:
                    self.wall_distance = self.wall_tof.get_last_distance()

            if self.alt_tof and self.alt_tof._ser:
                if self._loop_count % 5 == 0:
                    ad = self.alt_tof.read_distance()
                    if ad is not None:
                        self.altitude = ad

            # 2. Track line lost time + arm edge
            if self.mavlink.armed and not self._was_armed:
                self._armed_at = now
            if not self.mavlink.armed:
                self._armed_at = None
            self._was_armed = self.mavlink.armed

            # Clear emergency latch as soon as FC accepts velocity (manual GUIDED).
            if self.mavlink.armed and self.mavlink.mode_allows_velocity():
                self._emergency_latched = False

            if line_state["valid"]:
                self.line_lost_at = None
            elif self.line_lost_at is None:
                self.line_lost_at = now
                self._filt_yaw_inited = False
                if getattr(config, "ALIGN_FIRST", True) and self._align_first:
                    self._reset_track_state()

            # 3. Abort check (heartbeat / wall / line lost+loiter)
            error, fallback = self._abort_check()
            if error and fallback:
                if self.mavlink.armed:
                    self._emergency_fallback(error)
                self._maybe_send_velocity(0, 0, 0, 0, now)
                status = f"EMERG->{self.mavlink.mode[:8]}" if self._emergency_latched else f"STOP:{error[:20]}"
                self._update_preview(line_state, 0, 0, 0, status, tx_vx=0, tx_vy=0, tx_yaw=0)
                self._log_state(line_state, 0, 0, line_state["offset_cm"], dt, error_msg=error)
                time.sleep(0.02)
                continue
            elif error and not fallback:
                self._maybe_send_velocity(0, 0, 0, 0, now)

            # 4. Adaptive offset filter (fast when far, smooth when centered)
            raw_offset = line_state["offset_cm"]
            self._simple_filter_offset(raw_offset)
            offset_for_pid = self._simple_offset_for_control()

            # 6. Compute control
            vy = 0.0
            yaw_cmd = 0.0
            vx = 0.0
            yaw_err = 0.0
            if line_state["valid"]:
                if self._lateral_only:
                    vy = self._compute_simple_vy(offset_for_pid)
                    yaw_cmd = 0.0
                else:
                    if self._yaw_only or self._no_forward:
                        aa = getattr(config, "YAW_ANGLE_SMOOTH_ALPHA", 0.20)
                        raw_ang = line_state["angle_deg"]
                        if not self._filt_yaw_inited:
                            self._filt_yaw_angle = raw_ang
                            self._filt_yaw_inited = True
                        else:
                            self._filt_yaw_angle = aa * raw_ang + (1.0 - aa) * self._filt_yaw_angle
                        angle = self._filt_yaw_angle
                    else:
                        angle = line_state["angle_deg"]
                    ang_db = (
                        getattr(config, "YAW_TEST_ANGLE_DEADBAND_DEG", 0.0)
                        if (self._yaw_only or self._no_forward)
                        else config.ANGLE_DEADBAND_DEG
                    )
                    if abs(angle) < ang_db:
                        angle = 0.0
                    yaw_err = self._line_yaw_error(angle)
                    if getattr(config, "LINE_SIMPLE_CONTROL", False):
                        yaw_cmd = self._simple_yaw_rate(angle, self._yaw_only)
                    else:
                        yaw_cmd = self.yaw_pid.update(yaw_err, dt)

                    if not self._yaw_only:
                        if getattr(config, "LINE_SIMPLE_CONTROL", False):
                            vy = self._compute_simple_vy(offset_for_pid)
                        else:
                            line_err = self._line_lateral_error(offset_for_pid)
                            vy_raw = self.line_pid.update(line_err, dt)
                            angle_deg = abs(line_state["angle_deg"])
                            scale_deg = getattr(config, "VY_ANGLE_SCALE_DEG", 22.0)
                            angle_scale = max(0.35, 1.0 - angle_deg / scale_deg)
                            if self._no_forward:
                                angle_scale = max(0.75, angle_scale)
                            vy = vy_raw * angle_scale

            if not self._yaw_only:
                if getattr(config, "WALL_FOLLOW_ENABLED", False):
                    if self.wall_tof and self.wall_tof._ser and self.wall_distance is not None:
                        if 0 < self.wall_distance < config.WALL_MAX_CM:
                            wall_error = config.WALL_SETPOINT_CM - self.wall_distance
                            vy += self.wall_pid.update(wall_error, dt)
                if not getattr(config, "LINE_SIMPLE_CONTROL", False):
                    if line_state["valid"]:
                        alpha_vy = getattr(config, "VY_SMOOTH_ALPHA", 0.28)
                        alpha_yaw = getattr(config, "YAW_SMOOTH_ALPHA", 0.48)
                    else:
                        self.line_pid.reset()
                        self.yaw_pid.reset()
                        alpha_vy = 0.62
                        alpha_yaw = 0.55
                    self._smooth_vy = alpha_vy * vy + (1.0 - alpha_vy) * self._smooth_vy
                    self._smooth_yaw = alpha_yaw * yaw_cmd + (1.0 - alpha_yaw) * self._smooth_yaw
                    vy = max(
                        -config.MAX_LATERAL_SPEED,
                        min(config.MAX_LATERAL_SPEED, self._smooth_vy),
                    )
                    yaw_cmd = max(
                        -config.YAW_MAX_OUT,
                        min(config.YAW_MAX_OUT, self._smooth_yaw),
                    )
                elif line_state["valid"]:
                    alpha_yaw = getattr(config, "YAW_SMOOTH_ALPHA", 0.28)
                    self._smooth_yaw = alpha_yaw * yaw_cmd + (1.0 - alpha_yaw) * self._smooth_yaw
                    yaw_cmd = max(
                        -config.YAW_MAX_OUT,
                        min(config.YAW_MAX_OUT, self._smooth_yaw),
                    )
                    if getattr(config, "LINE_SIMPLE_CONTROL", False):
                        alpha_vy = getattr(config, "VY_SMOOTH_ALPHA", 0.22)
                        self._smooth_vy = alpha_vy * vy + (1.0 - alpha_vy) * self._smooth_vy
                        vy = max(
                            -config.MAX_LATERAL_SPEED,
                            min(config.MAX_LATERAL_SPEED, self._smooth_vy),
                        )
                else:
                    self.yaw_pid.reset()
                    vy = 0.0
                    yaw_cmd = 0.0
                if not self._no_forward:
                    vx = self._compute_forward_speed(line_state, now)
            elif self._yaw_only:
                direct = getattr(config, "YAW_TEST_DIRECT", True)
                if not direct:
                    if line_state["valid"]:
                        alpha_yaw = getattr(config, "YAW_SMOOTH_ALPHA", 0.28)
                    else:
                        self.yaw_pid.reset()
                        alpha_yaw = 0.55
                    self._smooth_yaw = alpha_yaw * yaw_cmd + (1.0 - alpha_yaw) * self._smooth_yaw
                    yaw_cmd = max(
                        -config.YAW_MAX_OUT,
                        min(config.YAW_MAX_OUT, self._smooth_yaw),
                    )

            if self._yaw_only and getattr(config, "YAW_TEST_DIRECT", True):
                pass  # skip vy slew; yaw slew applied below with higher limit
            else:
                self._vy_slew.max_rate = getattr(config, "CMD_SLEW_VY", 0.35)
                vy = self._vy_slew.step(vy, dt)
            if self._yaw_only and getattr(config, "YAW_TEST_DIRECT", True):
                yaw_cmd = max(
                    -config.YAW_MAX_OUT,
                    min(config.YAW_MAX_OUT, yaw_cmd),
                )
                if getattr(config, "YAW_TEST_USE_SLEW", True):
                    yaw_cmd = self._yaw_slew.step(yaw_cmd, dt)
            else:
                yaw_cmd = self._yaw_slew.step(yaw_cmd, dt)

            vz = 0.0
            vx, vy, yaw_cmd = self._apply_safety_limits(vx, vy, yaw_cmd, line_state)

            send_vx, send_vy, send_yaw = vx, vy, yaw_cmd
            base = "LATERAL-ONLY" if self._lateral_only else (
                "YAW-ONLY" if self._yaw_only else (
                    "LAT+YAW" if self._no_forward else "FLYING"))
            fc_ok = self.mavlink.mode_allows_velocity()

            if not self.mavlink.armed:
                send_vx = send_vy = send_yaw = 0.0
                fly_status = f"{base} (disarmed)"
            elif self._emergency_latched:
                send_vx = send_vy = send_yaw = 0.0
                fly_status = "EMERG-HOLD"
            elif (
                not getattr(config, "ALWAYS_TX_WHEN_ARMED", True)
                and not fc_ok
            ):
                send_vx = send_vy = send_yaw = 0.0
                fly_status = f"{base} (need GUIDED)"
            else:
                fly_status = f"{base} FC-active" if fc_ok else f"{base} FC-idle"

            self._maybe_send_velocity(send_vx, send_vy, vz, send_yaw, now)

            self._update_preview(
                line_state, vx, vy, yaw_cmd, fly_status,
                tx_vx=send_vx, tx_vy=send_vy, tx_yaw=send_yaw,
                yaw_err=yaw_err if line_state["valid"] else 0.0,
                ctrl_auth=1.0 if fc_ok else 0.0,
                filt_offset_cm=self._filtered_offset,
            )
            phase_txt = ""
            if (
                self._align_first and getattr(config, "ALIGN_FIRST", True)
                and not self._yaw_only and not self._no_forward
            ):
                phase_txt = (
                    f"phase={self._follow_phase} "
                    f"q={self._smooth_quality:.2f} "
                )
            self._log_state(
                line_state, vy, yaw_cmd, raw_offset, dt, vx_cmd=vx, phase=phase_txt,
            )

            target_hz = getattr(config, "CONTROL_LOOP_HZ", 30)
            min_dt = 1.0 / max(float(target_hz), 1.0)
            loop_elapsed = time.time() - now
            if loop_elapsed < min_dt:
                time.sleep(min_dt - loop_elapsed)

    def stop(self):
        print("[CTRL] Stopping...")
        self.running = False
        if self.mavlink:
            self.mavlink.send_velocity(0, 0, 0, 0)
        if self.line_detector:
            self.line_detector.release()
        if self.wall_tof:
            self.wall_tof.close()
        if self.alt_tof:
            self.alt_tof.close()
        if self.preview:
            self.preview.stop()
        if self.mavlink:
            self.mavlink.close()
        print("[CTRL] Stopped.")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--no-preview", action="store_true", help="Disable HTTP video on :8080")
    parser.add_argument("--yaw-only", action="store_true", help="Only yaw; vx=vy=0")
    parser.add_argument(
        "--lateral-only", action="store_true",
        help="Only lateral vy; vx=yaw=0 (center-line test)",
    )
    parser.add_argument(
        "--no-forward", action="store_true",
        help="Lateral vy + yaw, no forward vx (stage-2 test)",
    )
    parser.add_argument(
        "--immediate-forward", action="store_true",
        help="Skip align-first; vx+vy+yaw together (old FULL mode)",
    )
    args = parser.parse_args()

    if args.yaw_only and args.lateral_only:
        parser.error("--yaw-only and --lateral-only are mutually exclusive")
    if args.lateral_only and args.no_forward:
        parser.error("--lateral-only already implies no forward; do not combine with --no-forward")

    fc = FlightController()
    fc._enable_preview = not args.no_preview
    fc._yaw_only = args.yaw_only
    fc._lateral_only = args.lateral_only
    fc._no_forward = args.no_forward or args.lateral_only
    fc._align_first = not args.immediate_forward

    def sig_handler(sig, frame):
        print("\n[CTRL] Signal received, stopping...")
        fc.stop()
        sys.exit(0)

    signal.signal(signal.SIGINT, sig_handler)
    signal.signal(signal.SIGTERM, sig_handler)

    if not fc.setup():
        print("[CTRL] Setup failed")
        sys.exit(1)

    try:
        fc.run()
    except KeyboardInterrupt:
        pass
    finally:
        fc.stop()


if __name__ == "__main__":
    main()
