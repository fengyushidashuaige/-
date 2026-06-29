from pymavlink import mavutil
import time

mav = mavutil.mavlink_connection('/dev/ttyS8', baud=115200)
mav.wait_heartbeat(timeout=3)

# Request RAW_IMU at 200Hz
mav.mav.command_long_send(
    mav.target_system, mav.target_component,
    mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
    0,
    mavutil.mavlink.MAVLINK_MSG_ID_RAW_IMU,
    5000,  # 5000us = 200Hz
    0, 0, 0, 0, 0
)

print("Listening for RAW_IMU at 200Hz...")
count = 0
t0 = time.time()
while time.time() - t0 < 5:
    msg = mav.recv_match(type='RAW_IMU', blocking=True, timeout=0.5)
    if msg:
        count += 1
        if count == 1:
            print("First msg: gx=%d gy=%d gz=%d  ax=%d ay=%d az=%d" % (
                msg.xgyro, msg.ygyro, msg.zgyro,
                msg.xacc, msg.yacc, msg.zacc))
            print("time_usec=%d" % msg.time_usec)

actual_hz = count / 5.0
print("Got %d msgs in 5s = %.0f Hz" % (count, actual_hz))
mav.close()
