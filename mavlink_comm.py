# MAVLink communication with Cube Orange flight controller
# Sends velocity commands in GUIDED mode, receives telemetry

import time
import threading
from pymavlink import mavutil
import config


# Ignore pos + vz + accel + yaw angle; use vx/vy + yaw_rate (FC holds height when vz ignored).
VELOCITY_YAWRATE_TYPEMASK = 0b0101_1110_0111
VELOCITY_VZ_IGNORE_BIT = 0b100000


class MAVLinkComm:
    def __init__(self, port: str = None, baud: int = None):
        self.port = port if port is not None else config.FC_PORT
        self.baud = baud if baud is not None else config.FC_BAUD
        self.mav = None
        self._lock = threading.Lock()

        # Latest telemetry
        self.altitude = 0.0          # m, EKF relative (GLOBAL_POSITION_INT)
        self.relative_alt_m = 0.0    # alias for altitude
        self.rangefinder_m = 0.0     # m, downward DISTANCE_SENSOR / RANGEFINDER
        self.rangefinder_time = 0.0
        self.heading = 0.0           # degrees
        self.groundspeed = 0.0       # m/s
        self.mode = ""
        self.armed = False
        self.heartbeat_time = 0.0
        self.last_msg_time = 0.0
        self.battery_voltage = 0.0     # V, 0 = unknown
        self.battery_remaining = -1    # %, -1 = unknown
        self.servo_raw = None  # [pwm1..pwm4] from SERVO_OUTPUT_RAW

        self._running = False
        self._recv_thread = None

    def connect(self) -> bool:
        try:
            self.mav = mavutil.mavlink_connection(
                self.port, baud=self.baud,
                autoreconnect=True
            )
            # Wait for first heartbeat
            print(f"[MAVLINK] Waiting for heartbeat on {self.port}...")
            msg = self.mav.wait_heartbeat(timeout=5)
            if msg is None:
                print("[MAVLINK] No heartbeat received")
                return False

            self.mode = mavutil.mode_string_v10(msg)
            self.armed = msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
            self.heartbeat_time = time.time()
            print(f"[MAVLINK] Connected. Mode: {self.mode}, Armed: {self.armed}")

            try:
                self._request_servo_stream()
                self._request_rangefinder_stream()
                self._request_battery_stream()
            except Exception as e:
                print(f"[MAVLINK] Stream setup skipped: {e}")

            self._running = True
            self._recv_thread = threading.Thread(target=self._recv_loop, daemon=True)
            self._recv_thread.start()
            return True
        except Exception as e:
            print(f"[MAVLINK] Connection failed: {e}")
            return False

    def _recv_loop(self):
        while self._running:
            try:
                msg = self.mav.recv_match(blocking=True, timeout=0.5)
                if msg is None:
                    continue

                msg_type = msg.get_type()
                self.last_msg_time = time.time()

                if msg_type == "HEARTBEAT":
                    self.mode = mavutil.mode_string_v10(msg)
                    self.armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                    self.heartbeat_time = time.time()

                elif msg_type == "GLOBAL_POSITION_INT":
                    self.altitude = msg.relative_alt / 1000.0  # mm to m
                    self.relative_alt_m = self.altitude
                    self.heading = msg.hdg / 100.0            # cdeg to deg

                elif msg_type == "DISTANCE_SENSOR":
                    if self._is_downward_distance_sensor(msg):
                        self.rangefinder_m = float(msg.current_distance) / 100.0  # cm -> m
                        self.rangefinder_time = time.time()

                elif msg_type == "RANGEFINDER":
                    dist = float(getattr(msg, "distance", 0.0) or 0.0)
                    if dist > 0.0:
                        self.rangefinder_m = dist
                        self.rangefinder_time = time.time()

                elif msg_type == "VFR_HUD":
                    self.groundspeed = msg.groundspeed  # m/s

                elif msg_type == "SYS_STATUS":
                    if msg.voltage_battery not in (0, 65535):
                        self.battery_voltage = msg.voltage_battery / 1000.0
                    if msg.battery_remaining >= 0:
                        self.battery_remaining = int(msg.battery_remaining)

                elif msg_type == "BATTERY_STATUS":
                    volts = [v for v in msg.voltages if 0 < v < 65535]
                    if volts:
                        self.battery_voltage = sum(volts) / len(volts) / 1000.0
                    if msg.battery_remaining >= 0:
                        self.battery_remaining = int(msg.battery_remaining)

                elif msg_type == "SERVO_OUTPUT_RAW":
                    self.servo_raw = [
                        msg.servo1_raw, msg.servo2_raw,
                        msg.servo3_raw, msg.servo4_raw,
                    ]

            except Exception:
                time.sleep(0.01)

    def set_mode(self, mode_name: str) -> bool:
        if self.mav is None:
            return False
        mode_id = self.mav.mode_mapping().get(mode_name)
        if mode_id is None:
            print(f"[MAVLINK] Unknown mode: {mode_name}")
            return False
        self.mav.mav.set_mode_send(
            self.mav.target_system,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            mode_id,
        )
        print(f"[MAVLINK] Requested {mode_name} mode")
        return True

    def set_guided_mode(self) -> bool:
        return self.set_mode("GUIDED")

    def request_guided(self) -> bool:
        """Alias for set_guided_mode (legacy callers)."""
        return self.set_guided_mode()

    def set_guided_nogps_mode(self) -> bool:
        return self.set_mode("GUIDED_NOGPS")

    def request_safe_mode(self, modes=None) -> str:
        """Request emergency hold mode (LOITER preferred). Returns mode requested or ''."""
        if modes is None:
            modes = getattr(config, "FALLBACK_MODES", ("LOITER", "ALT_HOLD"))
        for name in modes:
            if self.set_mode(name):
                return name
        return ""

    def mode_allows_velocity(self) -> bool:
        return self.mode.upper() in ("GUIDED", "GUIDED_NOGPS", "AUTO")

    def set_param(self, name: str, value: float) -> bool:
        if self.mav is None:
            return False
        pid = name.encode("utf-8")[:16]
        if len(pid) < 16:
            pid += b"\x00" * (16 - len(pid))
        self.mav.mav.param_set_send(
            self.mav.target_system,
            self.mav.target_component,
            pid,
            float(value),
            mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
        )
        print(f"[MAVLINK] Set param {name}={value}")
        return True

    def bench_disable_auto_disarm(self, delay_sec: float = 0.0):
        """Prevent FC from auto-disarming on ground during bench tests."""
        self.set_param("DISARM_DELAY", delay_sec)

    def _request_servo_stream(self):
        if self.mav is None:
            return
        self.mav.mav.command_long_send(
            self.mav.target_system,
            self.mav.target_component,
            mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
            0,
            mavutil.mavlink.MAVLINK_MSG_ID_SERVO_OUTPUT_RAW,
            50000,  # 20 Hz
            0, 0, 0, 0, 0,
        )

    def _request_battery_stream(self):
        if self.mav is None:
            return
        for msg_id, hz in (
            (mavutil.mavlink.MAVLINK_MSG_ID_SYS_STATUS, 500000),
            (mavutil.mavlink.MAVLINK_MSG_ID_BATTERY_STATUS, 500000),
        ):
            try:
                self.mav.mav.command_long_send(
                    self.mav.target_system,
                    self.mav.target_component,
                    mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                    0,
                    msg_id,
                    hz,
                    0, 0, 0, 0, 0,
                )
            except Exception:
                pass

    def _request_rangefinder_stream(self):
        if self.mav is None:
            return
        for msg_id, hz in (
            (mavutil.mavlink.MAVLINK_MSG_ID_DISTANCE_SENSOR, 100000),  # 10 Hz
            (mavutil.mavlink.MAVLINK_MSG_ID_RANGEFINDER, 100000),
        ):
            try:
                self.mav.mav.command_long_send(
                    self.mav.target_system,
                    self.mav.target_component,
                    mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                    0,
                    msg_id,
                    hz,
                    0, 0, 0, 0, 0,
                )
            except Exception:
                pass

    @staticmethod
    def _is_downward_distance_sensor(msg) -> bool:
        ori = int(getattr(msg, "orientation", 0) or 0)
        # 0=default single RFND, 25=pitch-270 downward
        return ori in (0, 25)

    def rangefinder_fresh(self, max_age: float = None) -> bool:
        if self.rangefinder_time <= 0.0:
            return False
        age = max_age if max_age is not None else getattr(config, "TOF_STALE_TIMEOUT", 1.0)
        return (time.time() - self.rangefinder_time) <= age

    def get_servo_raw(self):
        return self.servo_raw

    def arm(self) -> bool:
        if self.mav is None:
            return False
        if self.armed:
            return True
        self.mav.mav.command_long_send(
            self.mav.target_system, self.mav.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0, 1, 0, 0, 0, 0, 0, 0
        )
        print("[MAVLINK] Arm command sent")
        return True

    def disarm(self):
        if self.mav is None:
            return
        self.mav.mav.command_long_send(
            self.mav.target_system, self.mav.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0, 0, 0, 0, 0, 0, 0, 0
        )

    def _velocity_type_mask(self) -> int:
        mask = VELOCITY_YAWRATE_TYPEMASK
        fc_hold = getattr(config, "FC_ALTITUDE_HOLD", True)
        board_hold = getattr(config, "ALT_RNG_HOLD_ENABLED", False)
        if fc_hold and not board_hold:
            mask |= VELOCITY_VZ_IGNORE_BIT
        return mask

    def send_velocity(self, vx: float, vy: float, vz: float, yaw_rate: float = 0.0):
        """Send velocity command in body frame (NED).
        vx = forward (m/s), vy = right (m/s), vz = down (m/s)
        """
        if self.mav is None:
            return
        with self._lock:
            self.mav.mav.set_position_target_local_ned_send(
                0,  # time_boot_ms (0 = use now)
                self.mav.target_system,
                self.mav.target_component,
                mavutil.mavlink.MAV_FRAME_BODY_NED,
                self._velocity_type_mask(),
                0, 0, 0,               # position (ignored)
                vx, vy, vz,            # velocity
                0, 0, 0,               # acceleration (ignored)
                0, yaw_rate            # yaw (ignored), yaw_rate
            )

    def send_velocity_ned(self, vx: float, vy: float, vz: float, yaw_rate: float = 0.0):
        """Send velocity in NED frame (vx=north, vy=east, vz=down)."""
        if self.mav is None:
            return
        with self._lock:
            self.mav.mav.set_position_target_local_ned_send(
                0, self.mav.target_system, self.mav.target_component,
                mavutil.mavlink.MAV_FRAME_LOCAL_NED,
                self._velocity_type_mask(),
                0, 0, 0,
                vx, vy, vz,
                0, 0, 0,
                0, yaw_rate
            )

    def heartbeat_ok(self) -> bool:
        return (time.time() - self.heartbeat_time) < config.HEARTBEAT_TIMEOUT

    def is_armed(self) -> bool:
        return self.armed

    def close(self):
        self._running = False
        if self._recv_thread:
            self._recv_thread.join(timeout=1.0)
        if self.mav:
            self.mav.close()
            self.mav = None
