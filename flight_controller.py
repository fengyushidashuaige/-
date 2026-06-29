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
        self._align_first = True
        self._smooth_vy = 0.0
        self._smooth_yaw = 0.0
        self._smooth_vx = 0.0
        self._smooth_quality = 0.0
        self._follow_phase = "ALIGN"
        self._vy_slew = SlewLimiter(getattr(config, "CMD_SLEW_VY", 0.28))
        self._yaw_slew = SlewLimiter(getattr(config, "CMD_SLEW_YAW", 0.35))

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
        elif self._no_forward:
            mode = "LAT+YAW"
        elif self._align_first and getattr(config, "ALIGN_FIRST", True):
            mode = "ALIGN->CRUISE"
        else:
            mode = "FULL"
        tank = " TANK-SAFE" if getattr(config, "TANK_SAFE_MODE", False) else ""
        print(f"[CTRL] All systems ready. control={mode}{tank}")
        return True

    def _update_preview(self, line_state, vx, vy, yaw_cmd, status):
        if not self.preview:
            return
        self.preview.update(
            valid=line_state["valid"],
            offset_cm=line_state["offset_cm"],
            angle_deg=line_state["angle_deg"],
            vx=vx,
            vy=vy,
            yaw=yaw_cmd,
            mode=self.mavlink.mode,
            armed=self.mavlink.armed,
            status=status,
            line_status="BLUE OK" if line_state["valid"] else "NO BLUE",
            fps=float(self.line_detector.get_fps()),
            alt_m=self.mavlink.altitude,
            wall_cm=self.wall_distance if self.wall_distance is not None else -1,
        )
    def _safety_check(self):
        """Return (error_message_or_None, request_fallback_mode)."""
        if not self.mavlink.mode_allows_velocity():
            return f"FC mode is {self.mavlink.mode}, need GUIDED", False

        if not self.mavlink.heartbeat_ok():
            return "MAVLink heartbeat lost", True

        if self.wall_tof and self.wall_tof._ser:
            wd = self.wall_tof.get_last_distance()
            if wd is not None and 0 < wd < config.WALL_MIN_CM:
                return f"WALL TOO CLOSE: {wd}cm < {config.WALL_MIN_CM}cm", True

        if self.line_lost_at is not None:
            if time.time() - self.line_lost_at > config.LINE_LOST_TIMEOUT:
                return f"Line lost for {time.time() - self.line_lost_at:.1f}s", True

        return None, False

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

            # 1. Read sensors
            line_state = self.line_detector.get_line_state()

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

            # 2. Track line lost time
            if line_state["valid"]:
                self.line_lost_at = None
                if self.mavlink.mode_allows_velocity():
                    self._emergency_latched = False
            elif self.line_lost_at is None:
                self.line_lost_at = now
                if getattr(config, "ALIGN_FIRST", True) and self._align_first:
                    self._reset_track_state()

            # 3. Safety check
            error, fallback = self._safety_check()
            if error:
                if fallback and self.mavlink.armed:
                    self._emergency_fallback(error)
                else:
                    self.mavlink.send_velocity(0, 0, 0, 0)
                self._filtered_offset = 0.0
                status = f"EMERG->{self.mavlink.mode[:8]}" if self._emergency_latched else f"STOP:{error[:20]}"
                self._update_preview(line_state, 0, 0, 0, status)
                self._log_state(line_state, 0, 0,
                                line_state["offset_cm"], dt, error_msg=error)
                time.sleep(0.02)
                continue

            # 4. Filter offset (1st-order low-pass)
            alpha = config.OFFSET_FILTER_ALPHA
            raw_offset = line_state["offset_cm"]
            self._filtered_offset = alpha * raw_offset + (1 - alpha) * self._filtered_offset

            # 5. Deadband on filtered offset
            if abs(self._filtered_offset * config.PIXELS_PER_CM) < config.OFFSET_DEADBAND_PX:
                offset_for_pid = 0.0
            else:
                offset_for_pid = self._filtered_offset

            # 6. Compute control
            vy = 0.0
            yaw_cmd = 0.0
            vx = 0.0
            if line_state["valid"]:
                angle = line_state["angle_deg"]
                if abs(angle) < config.ANGLE_DEADBAND_DEG:
                    angle = 0.0
                yaw_err = angle if getattr(config, "YAW_PID_NEGATE", True) else -angle
                yaw_raw = self.yaw_pid.update(yaw_err, dt)
                alpha_yaw = getattr(config, "YAW_SMOOTH_ALPHA", 0.48)
                self._smooth_yaw = alpha_yaw * yaw_raw + (1.0 - alpha_yaw) * self._smooth_yaw
                yaw_cmd = max(
                    -config.YAW_MAX_OUT,
                    min(config.YAW_MAX_OUT, self._smooth_yaw),
                )

                if not self._yaw_only:
                    line_err = -offset_for_pid if getattr(config, "LINE_PID_NEGATE", True) else offset_for_pid
                    vy_raw = self.line_pid.update(line_err, dt)
                    angle_deg = abs(line_state["angle_deg"])
                    scale_deg = getattr(config, "VY_ANGLE_SCALE_DEG", 22.0)
                    angle_scale = max(0.3, 1.0 - angle_deg / scale_deg)
                    vy += vy_raw * angle_scale

            if not self._yaw_only:
                if getattr(config, "WALL_FOLLOW_ENABLED", False):
                    if self.wall_tof and self.wall_tof._ser and self.wall_distance is not None:
                        if 0 < self.wall_distance < config.WALL_MAX_CM:
                            wall_error = config.WALL_SETPOINT_CM - self.wall_distance
                            vy += self.wall_pid.update(wall_error, dt)
                alpha_vy = getattr(config, "VY_SMOOTH_ALPHA", 0.28)
                self._smooth_vy = alpha_vy * vy + (1.0 - alpha_vy) * self._smooth_vy
                vy = max(
                    -config.MAX_LATERAL_SPEED,
                    min(config.MAX_LATERAL_SPEED, self._smooth_vy),
                )
                if not self._no_forward:
                    vx = self._compute_forward_speed(line_state, now)

            vy = self._vy_slew.step(vy, dt)
            yaw_cmd = self._yaw_slew.step(yaw_cmd, dt)

            vz = 0.0
            vx, vy, yaw_cmd = self._apply_safety_limits(vx, vy, yaw_cmd, line_state)

            # 7. Send command
            self.mavlink.send_velocity(vx, vy, vz, yaw_cmd)

            # 8. Preview + log
            if self._yaw_only:
                fly_status = "YAW-ONLY"
            elif self._no_forward:
                fly_status = "LAT+YAW"
            elif self._align_first and getattr(config, "ALIGN_FIRST", True):
                fly_status = self._follow_phase
            else:
                fly_status = "FLYING"
            self._update_preview(line_state, vx, vy, yaw_cmd, fly_status)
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
        "--no-forward", action="store_true",
        help="Lateral vy + yaw, no forward vx (stage-2 test)",
    )
    parser.add_argument(
        "--immediate-forward", action="store_true",
        help="Skip align-first; vx+vy+yaw together (old FULL mode)",
    )
    args = parser.parse_args()

    fc = FlightController()
    fc._enable_preview = not args.no_preview
    fc._yaw_only = args.yaw_only
    fc._no_forward = args.no_forward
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
