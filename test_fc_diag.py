"""Quick diagnostic: connect to FC, print telemetry, verify everything works."""
import time
import config
from pymavlink import mavutil

PORT = config.FC_PORT
BAUD = config.FC_BAUD

print(f"Connecting to FC on {PORT} @ {BAUD}...")
mav = mavutil.mavlink_connection(PORT, baud=BAUD, autoreconnect=True)

print("Waiting for heartbeat (5s timeout)...")
msg = mav.wait_heartbeat(timeout=5)
if msg is None:
    print("FAIL: No heartbeat received")
    exit(1)

mode = mavutil.mode_string_v10(msg)
armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
print(f"OK! Mode={mode}, Armed={armed}")
print(f"System ID={msg.get_srcSystem()}, Component ID={msg.get_srcComponent()}")
print()

# Read 3 seconds of messages
print("Reading messages for 3 seconds...")
start = time.time()
msg_counts = {}
while time.time() - start < 3:
    msg = mav.recv_match(blocking=True, timeout=0.5)
    if msg is None:
        continue
    t = msg.get_type()
    msg_counts.setdefault(t, 0)
    msg_counts[t] += 1

    if t == "HEARTBEAT":
        mode = mavutil.mode_string_v10(msg)
        armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
        print(f"  HEARTBEAT: mode={mode}, armed={armed}")
    elif t == "GLOBAL_POSITION_INT":
        alt = msg.relative_alt / 1000.0
        hdg = msg.hdg / 100.0
        print(f"  GLOBAL_POSITION_INT: rel_alt={alt:.1f}m, heading={hdg:.0f}deg")
    elif t == "VFR_HUD":
        print(f"  VFR_HUD: groundspeed={msg.groundspeed:.1f}m/s, airspeed={msg.airspeed:.1f}, throttle={msg.throttle}")
    elif t == "ATTITUDE":
        print(f"  ATTITUDE: roll={msg.roll:.2f}, pitch={msg.pitch:.2f}, yaw={msg.yaw:.2f}")
    elif t == "SYS_STATUS":
        print(f"  SYS_STATUS: voltage={msg.voltage_battery/1000:.1f}V, current={msg.current_battery*0.1:.1f}A")
    elif t == "BATTERY_STATUS":
        print(f"  BATTERY_STATUS: {msg.voltages}")

print()
print("Message summary (3s window):")
for t, c in sorted(msg_counts.items()):
    print(f"  {t}: {c}")
print()

# Test GUIDED mode request
print("Mode mapping:", mav.mode_mapping())

mav.close()
print("Done.")
