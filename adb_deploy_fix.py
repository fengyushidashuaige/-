#!/usr/bin/env python3
"""Deploy code + offline Python deps via ADB when SSH/network is down."""
import glob
import os
import subprocess
import sys

ROOT = os.path.dirname(os.path.abspath(__file__))
FILES = [
    "config.py", "pid.py", "line_detector.py", "mavlink_comm.py", "tof_reader.py",
    "flight_controller.py", "flight_preview.py", "fix_opencv.sh", "fix_cam_now.sh",
    "test_fc_diag.py", "test_ground.py", "scan_fc_ports.py",
    "gutter_detector.py", "test_gutter_detect.py", "gutter_preview.py",
    "start_gutter_test.sh", "start_gutter_preview.sh",
    "test_fc_velocity.py", "test_line_fc_loop.py", "test_gutter_fc_loop.py",
    "start_preview_now.sh",
]
PY_SITE = "/usr/local/lib/python3.8/dist-packages"
WHEEL_DIRS = [
    os.path.join(ROOT, "wheels"),
    os.path.join(os.environ.get("TEMP", "/tmp"), "w3588"),
]


def adb(*args, check=True):
    cmd = ["adb"] + list(args)
    print(">", " ".join(cmd))
    r = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, universal_newlines=True)
    out = (r.stdout or "") + (r.stderr or "")
    if out.strip():
        print(out.strip())
    if check and r.returncode != 0:
        raise SystemExit(r.returncode)
    return r


def collect_wheels():
    seen = {}
    for d in WHEEL_DIRS:
        if not os.path.isdir(d):
            continue
        for path in glob.glob(os.path.join(d, "*.whl")):
            name = os.path.basename(path)
            # Skip Windows wheels when deploying to RK3588 aarch64
            if "win_amd64" in name or "win32" in name:
                continue
            seen[name] = path
    return sorted(seen.items())


def install_wheels_shell():
    lines = [
        "set -e",
        f"PY_SITE={PY_SITE}",
        "mkdir -p /data/local/tmp/wheels",
    ]
    for name, _ in collect_wheels():
        lines.append(f"if [ -f /data/local/tmp/{name} ]; then")
        lines.append(f"  echo '[deploy] wheel {name}'")
        lines.append(f"  python3 -m zipfile -e /data/local/tmp/{name} \"$PY_SITE\"")
        lines.append("fi")
    lines.append(
        "python3 -c \"import cv2; print('cv2', cv2.__version__)\" 2>/dev/null || true"
    )
    lines.append(
        "python3 -c \"from pymavlink import mavutil; print('pymavlink OK')\" "
        "2>/dev/null || echo 'WARN: pymavlink missing — add wheels/*.whl on PC'"
    )
    return "\n".join(lines)


def main():
    r = adb("devices")
    if "\tdevice" not in r.stdout:
        print("No ADB device. Check USB cable and: adb devices")
        sys.exit(1)

    for name in FILES:
        local = os.path.join(ROOT, name)
        if not os.path.isfile(local):
            print(f"SKIP missing: {name}")
            continue
        adb("push", local, "/data/local/tmp/" + name)

    for name, local in collect_wheels():
        adb("push", local, "/data/local/tmp/" + name)

    cp_files = " ".join(f"/data/local/tmp/{n}" for n in FILES if os.path.isfile(os.path.join(ROOT, n)))
    script = f"""
set -e
sudo cp {cp_files} /home/
sudo chmod +x /home/fix_opencv.sh /home/fix_cam_now.sh /home/start_gutter_test.sh /home/start_gutter_preview.sh
bash /home/fix_opencv.sh
{install_wheels_shell()}
echo '--- imports ---'
cd /home && python3 -c "import config; print('FC', config.FC_PORT, config.FC_BAUD)"
cd /home && python3 -c "from line_detector import LineDetector; print('line_detector OK')"
cd /home && python3 -c "from gutter_detector import GutterDetector; print('gutter_detector OK')"
cd /home && python3 -c "from mavlink_comm import MAVLinkComm; print('mavlink_comm OK')"
ls -la /dev/ttyS8 /dev/video* 2>/dev/null | head -5 || true
"""
    adb("shell", script)

    adb("forward", "tcp:8080", "tcp:8080", check=False)
    print("\nDone. Next: adb shell \"cd /home && python3 test_fc_diag.py\"")


if __name__ == "__main__":
    main()
