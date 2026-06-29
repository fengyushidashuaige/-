#!/usr/bin/env python3
import paramiko, time
c = paramiko.SSHClient()
c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
c.connect("192.168.137.12", username="firefly", password="firefly", timeout=15)
script = r'''
import cv2, config
from gutter_detector import apply_camera_tuning, _frame_brightness, _frame_clip_pct

dev = 23
for exp, gain in [(80,80),(156,120),(200,130),(260,140),(300,150)]:
    apply_camera_tuning(dev, exposure=exp)
    cap = cv2.VideoCapture(f"/dev/video{dev}", cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    for _ in range(10): cap.grab()
    ok, f = cap.read()
    cap.release()
    if ok and f is not None:
        print(f"exp={exp} gain={gain} mean={_frame_brightness(f):.0f} clip={_frame_clip_pct(f):.1f}%")
    else:
        print(f"exp={exp} gain={gain} READ_FAIL")

# current controls
import subprocess
subprocess.run(["v4l2-ctl","-d","/dev/video23","-C","exposure_absolute","-C","gain","-C","exposure_auto"])
'''
_, o, e = c.exec_command("cd /home && python3 -c " + repr(script))
time.sleep(15)
print(o.read().decode())
print(e.read().decode())
c.close()
