#!/usr/bin/env python3
"""VIO bridge: camera VO + FC IMU fusion + MAVLink to Cube Orange.
IMU corrects VO direction ambiguity and provides scale.
"""

import cv2
import numpy as np
import time
import threading
import config
from pymavlink import mavutil

CAM_DEV = config.CAMERA_DEVICE
W, H = config.CAMERA_WIDTH, config.CAMERA_HEIGHT
FX = 400.0; FY = 400.0; CX = W/2; CY = H/2
K = np.array([[FX, 0, CX], [0, FY, CY], [0, 0, 1]], dtype=np.float32)

MIN_FEATURES = 150
MIN_PARALLAX = 5
POSE_HZ = 20
GRAVITY = 9.81


class VIOBridge:
    def __init__(self):
        self.cap = None
        self.mav = None
        self.running = False

        self.prev_gray = None
        self.prev_pts = None
        self.R_wc = np.eye(3, dtype=np.float64)
        self.t_wc = np.zeros((3, 1), dtype=np.float64)

        self.imu_lock = threading.Lock()
        self.imu_buf = []
        self.imu_count = 0
        self.imu_dir_confirmed = 0   # +1=VO matches IMU, -1=VO flipped
        self.scale = 1.0              # VO units -> meters
        self.gravity_vec = np.array([0.0, 0.0, -GRAVITY])  # estimated gravity
        self.initialized = False
        self.last_vo_t = 0
        self.last_imu_vel = np.zeros(3)
        self.mav_thread = None
        self.last_pose_time = 0

    def open_camera(self):
        self.cap = cv2.VideoCapture(f"/dev/video{CAM_DEV}", cv2.CAP_V4L2)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, W)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, H)
        self.cap.set(cv2.CAP_PROP_FPS, 60)
        ok = self.cap.isOpened()
        if ok:
            print("[VIO] Camera OK")
        return ok

    def open_mavlink(self):
        # Flush stale serial data to prevent pymavlink corruption
        import serial as _serial
        try:
            s = _serial.Serial(config.FC_PORT, config.FC_BAUD, timeout=1)
            s.reset_input_buffer()
            s.close()
            time.sleep(0.5)
        except:
            pass

        self.mav = mavutil.mavlink_connection(config.FC_PORT, baud=config.FC_BAUD)
        hb = self.mav.wait_heartbeat(timeout=5)
        if hb is None:
            print("[VIO] No FC")
            return False
        print("[VIO] FC: %s" % mavutil.mode_string_v10(hb))

        self.mav.mav.command_long_send(
            self.mav.target_system, self.mav.target_component,
            mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
            mavutil.mavlink.MAVLINK_MSG_ID_RAW_IMU, 10000, 0, 0, 0, 0, 0)
        print("[VIO] IMU request sent")

        self.running = True
        self.mav_thread = threading.Thread(target=self._mavlink_loop, daemon=True)
        self.mav_thread.start()
        return True

    def _mavlink_loop(self):
        while self.running:
            msg = self.mav.recv_match(blocking=True, timeout=0.1)
            if msg is None:
                continue
            t = msg.get_type()
            if t in ('RAW_IMU', 'HIGHRES_IMU', 'SCALED_IMU2'):
                try:
                    MG2MS2 = 9.81 / 1000.0  # milli-G → m/s²
                    if t == 'HIGHRES_IMU':
                        gx, gy, gz = msg.xgyro, msg.ygyro, msg.zgyro
                        ax, ay, az = msg.xacc, msg.yacc, msg.zacc
                        ts = msg.time_usec * 1e-6
                    elif t == 'SCALED_IMU2':
                        gx = msg.xgyro * 1e-3; gy = msg.ygyro * 1e-3; gz = msg.zgyro * 1e-3
                        ax = msg.xacc * MG2MS2; ay = msg.yacc * MG2MS2; az = msg.zacc * MG2MS2
                        ts = msg.time_boot_ms * 1e-3
                    else:  # RAW_IMU — units are also mG (verified: az≈-1000 = 1G)
                        gx = msg.xgyro * 1e-3; gy = msg.ygyro * 1e-3; gz = msg.zgyro * 1e-3
                        ax = msg.xacc * MG2MS2; ay = msg.yacc * MG2MS2; az = msg.zacc * MG2MS2
                        ts = msg.time_usec * 1e-6
                    with self.imu_lock:
                        self.imu_buf.append((ts, gx, gy, gz, ax, ay, az))
                        self.imu_count += 1
                        if len(self.imu_buf) > 1000:
                            self.imu_buf.pop(0)
                except Exception:
                    pass

    def _integrate_imu(self, t1, t2):
        """Integrate IMU between timestamps, return velocity change (m/s) in world frame.
        Removes estimated gravity."""
        with self.imu_lock:
            imus = [(m[0], m[4], m[5], m[6]) for m in self.imu_buf if t1 <= m[0] <= t2]
        if len(imus) < 2:
            return np.zeros(3), np.zeros(3)

        vel = np.zeros(3)
        disp = np.zeros(3)
        for i in range(1, len(imus)):
            dt = imus[i][0] - imus[i-1][0]
            if dt <= 0 or dt > 0.05:
                continue
            acc_body = np.array([imus[i][1], imus[i][2], imus[i][3]])
            # Remove gravity (approximate — no rotation integration yet)
            acc_world = acc_body - self.gravity_vec
            vel += acc_world * dt
            disp += vel * dt
        return vel, disp

    def _estimate_motion(self, pts1, pts2):
        if len(pts1) < 5:
            return None, None
        E, mask = cv2.findEssentialMat(pts1, pts2, K, cv2.RANSAC, 0.999, 1.0)
        if E is None or E.shape[0] < 3:
            return None, None
        _, R, t, _ = cv2.recoverPose(E, pts1, pts2, K)
        return R, t

    def _send_pose(self, t_usec, R, t):
        roll = np.arctan2(R[2, 1], R[2, 2])
        pitch = -np.arcsin(np.clip(R[2, 0], -1.0, 1.0))
        yaw = np.arctan2(R[1, 0], R[0, 0])
        cov = [0.1]*21
        self.mav.mav.vision_position_estimate_send(
            int(t_usec),
            float(t[0, 0]), float(t[1, 0]), float(t[2, 0]),
            roll, pitch, yaw, cov, 0)

    def run(self):
        fc = 0; kf = 0; t0 = time.time()
        cam_t0 = time.time()
        init_imu_count = 0

        while self.running:
            ret, frame = self.cap.read()
            if not ret:
                time.sleep(0.001)
                continue

            fc += 1
            now = time.time()
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

            # --- Calibrate gravity from static IMU ---
            if not self.initialized:
                with self.imu_lock:
                    if len(self.imu_buf) >= 100:
                        # Average accel during static period
                        acc_samples = np.array([(m[4], m[5], m[6]) for m in self.imu_buf[-100:]])
                        avg_acc = np.mean(acc_samples, axis=0)
                        acc_norm = np.linalg.norm(avg_acc)
                        if abs(acc_norm - GRAVITY) < 3.0:
                            self.gravity_vec = avg_acc / acc_norm * GRAVITY
                            init_imu_count += 1
                            if init_imu_count >= 30:  # ~1s of stable IMU
                                self.initialized = True
                                print("[VIO] Gravity calibrated: (%.2f, %.2f, %.2f)" %
                                      (self.gravity_vec[0], self.gravity_vec[1], self.gravity_vec[2]))

            # --- VO ---
            vo_motion = False
            if self.prev_gray is not None and self.prev_pts is not None and len(self.prev_pts) >= 8:
                curr_pts, status, _ = cv2.calcOpticalFlowPyrLK(
                    self.prev_gray, gray, self.prev_pts, None,
                    winSize=(21, 21), maxLevel=3,
                    criteria=(cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_COUNT, 30, 0.01))

                if curr_pts is not None:
                    s = status.ravel()
                    gc = curr_pts[s == 1].reshape(-1, 2).astype(np.float64)
                    gp = self.prev_pts[s == 1].reshape(-1, 2).astype(np.float64)

                    if len(gc) >= 8:
                        diff = gc - gp
                        px = np.mean(np.sqrt(diff[:, 0]**2 + diff[:, 1]**2))
                        if px > MIN_PARALLAX:
                            R_i, t_i = self._estimate_motion(gp, gc)
                            if R_i is not None and self.initialized:
                                # ---- IMU-Visual direction check ----
                                imu_vel, imu_disp = self._integrate_imu(self.last_vo_t, now)
                                self.last_vo_t = now

                                # Compare VO direction vs IMU direction
                                t_vo = t_i[:3, 0]  # VO translation direction
                                if np.linalg.norm(imu_disp) > 1e-5 and np.linalg.norm(t_vo) > 1e-5:
                                    dot = np.dot(imu_disp, t_vo)
                                    if dot < 0 and self.imu_dir_confirmed <= 0:
                                        # IMU disagrees with VO → flip VO
                                        t_i = -t_i
                                        if self.imu_dir_confirmed == 0:
                                            self.imu_dir_confirmed = -1
                                            print("[VIO] Direction FLIPPED by IMU")
                                    elif dot > 0 and self.imu_dir_confirmed >= 0:
                                        if self.imu_dir_confirmed == 0:
                                            self.imu_dir_confirmed = 1
                                            print("[VIO] Direction MATCHES IMU")

                                    # Scale estimation: imu displacement (m) / VO displacement (units)
                                    if np.linalg.norm(t_vo) > 0.1:
                                        ratio = np.linalg.norm(imu_disp) / (np.linalg.norm(t_vo) + 1e-8)
                                        alpha = 0.05
                                        self.scale = (1 - alpha) * self.scale + alpha * ratio

                                # Apply motion with scale
                                t_scaled = t_i * self.scale
                                self.t_wc = self.t_wc + self.R_wc.dot(t_scaled)
                                self.R_wc = R_i.dot(self.R_wc)
                                kf += 1
                                vo_motion = True

                    self.prev_pts = curr_pts[s == 1].reshape(-1, 1, 2).astype(np.float32)

            if self.prev_pts is None or len(self.prev_pts) < MIN_FEATURES:
                c = cv2.goodFeaturesToTrack(gray, MIN_FEATURES, 0.01, 15)
                if c is not None:
                    self.prev_pts = c.astype(np.float32)

            self.prev_gray = gray.copy()

            # --- Send pose to FC ---
            if kf > 0 and now - self.last_pose_time > 1.0 / POSE_HZ:
                t_usec = int((cam_t0 + now) * 1e6)
                try:
                    self._send_pose(t_usec, self.R_wc, self.t_wc)
                    self.last_pose_time = now
                except:
                    pass

            # --- Status ---
            if fc % 60 == 0:
                dt = time.time() - t0
                fps = 60 / dt
                t0 = time.time()
                pts = len(self.prev_pts) if self.prev_pts is not None else 0
                with self.imu_lock:
                    imu_hz = self.imu_count
                    self.imu_count = 0
                print("[VIO] fps=%.0f feats=%d kf=%d pos=(%.2f,%.2f,%.2f)m scale=%.4f imu=%dHz %s" % (
                    fps, pts, kf,
                    self.t_wc[0, 0], self.t_wc[1, 0], self.t_wc[2, 0],
                    self.scale, imu_hz,
                    "INIT" if not self.initialized else "OK"))

    def stop(self):
        self.running = False
        if self.mav_thread:
            self.mav_thread.join(timeout=1)
        if self.cap:
            self.cap.release()
        if self.mav:
            self.mav.close()
        print("[VIO] Stopped.")


if __name__ == "__main__":
    vio = VIOBridge()
    if not vio.open_camera():
        exit(1)
    fc_ok = vio.open_mavlink()
    try:
        vio.run()
    except KeyboardInterrupt:
        pass
    finally:
        vio.stop()
