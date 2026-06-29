import os
import time

import paramiko


HOST, USER, PASS = "192.168.137.12", "firefly", "firefly"
FILES = ["config.py", "gutter_detector.py", "gutter_flight_preview.py", "mavlink_comm.py", "test_gutter_fc_loop.py"]
LOG = "/tmp/gutter_guided_yaw_roll.log"


def run(c, cmd, timeout=25):
    _stdin, stdout, stderr = c.exec_command(cmd, timeout=timeout)
    return stdout.read().decode(errors="replace"), stderr.read().decode(errors="replace")


def main():
    c = paramiko.SSHClient()
    c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    c.connect(HOST, username=USER, password=PASS, timeout=15, allow_agent=False, look_for_keys=False)

    sftp = c.open_sftp()
    for name in FILES:
        sftp.put(os.path.abspath(name), "/tmp/" + name)
        print("UPLOAD", name, flush=True)
    sftp.close()

    run(c, f"echo '{PASS}' | sudo -S cp " + " ".join("/tmp/" + f for f in FILES) + " /home/")
    run(c, "pids=$(pgrep -f '^python3 -u test_gutter_fc_loop.py' || true); if [ -n \"$pids\" ]; then kill $pids; fi; fuser -k 8080/tcp 2>/dev/null || true")
    start = (
        f"cd /home && rm -f {LOG} && "
        "nohup env OUTDOOR=1 CAMERA_EXPOSURE=5 CAMERA_GAIN=48 GUTTER_MODE=blue "
        "python3 -u test_gutter_fc_loop.py --device 23 --preview-port 8080 "
        "--request-guided --armed-only "
        f">{LOG} 2>&1 </dev/null & echo started"
    )
    c.exec_command(start, timeout=3)
    time.sleep(8)
    out, err = run(c, f"pgrep -af test_gutter_fc_loop.py; ss -ltnp 2>/dev/null | grep ':8080' || true; echo ---; tail -60 {LOG}", timeout=20)
    print(out, end="")
    if err:
        print(err, end="")
    c.close()
    print(f"OPEN http://{HOST}:8080/")


if __name__ == "__main__":
    main()
