"""Deploy exposure backlight fix and restart."""
import os
import time
import paramiko

WORK = r"D:\work\水槽无人机"
c = paramiko.SSHClient()
c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
c.connect("192.168.137.12", username="firefly", password="firefly", timeout=20)


def run(cmd, t=40):
    _, o, e = c.exec_command(cmd, timeout=t)
    chan = o.channel
    chan.settimeout(t)
    out = b""
    err = b""
    deadline = time.time() + t
    while True:
        if chan.recv_ready():
            out += chan.recv(65536)
            continue
        if chan.recv_stderr_ready():
            err += chan.recv_stderr(65536)
            continue
        if chan.exit_status_ready():
            while chan.recv_ready():
                out += chan.recv(65536)
            while chan.recv_stderr_ready():
                err += chan.recv_stderr(65536)
            break
        if time.time() > deadline:
            break
        time.sleep(0.1)
    return (out + err).decode("utf-8", "replace")


sftp = c.open_sftp()
for name in ("config.py", "main.py"):
    sftp.put(os.path.join(WORK, name), f"/home/firefly/{name}")
    print("PUT", name)
sftp.close()

print(run("pkill -9 -f 'main.py' || true"))
time.sleep(2)
print(run(
    "cd /home/firefly && PYTHONUNBUFFERED=1 nohup python3 -u main.py "
    "--no-preview --camera-id 23 >/tmp/gutter_flight.log 2>&1 &"
))
time.sleep(8)
print(run(
    "v4l2-ctl -d /dev/video23 -C exposure_auto -C backlight_compensation "
    "-C focus_absolute -C contrast; "
    "grep -E 'Camera|画质|曝光' /tmp/gutter_flight.log | head -15; "
    "echo ---; grep FPS /tmp/gutter_flight.log | tail -4"
))
c.close()
print("DONE")
