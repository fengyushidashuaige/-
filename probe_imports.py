#!/usr/bin/env python3
import paramiko

c = paramiko.SSHClient()
c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
c.connect("192.168.1.243", username="amov", password="amov", timeout=20, allow_agent=False, look_for_keys=False)

mods = [
    "import math",
    "import cv2",
    "import numpy",
    "import config",
    "from pid import PID",
    "from line_detector import LineDetector",
    "from tof_reader import TFMiniReader",
    "from mavlink_comm import MAVLinkComm",
    "from flight_preview import FlightPreview",
]

for m in mods:
    cmd = f"cd /home && python3 -c '{m}; print(\"OK\", \"{m}\")' 2>&1"
    stdin, stdout, stderr = c.exec_command(cmd, timeout=15)
    out = (stdout.read() + stderr.read()).decode(errors="replace").strip()
    print(m, "->", out[:120])

c.close()
