#!/usr/bin/env python3
"""SSH helper for Firefly board (password auth)."""
import argparse
import os
import sys

HOST = os.environ.get("BOARD_HOST", "192.168.137.12")
USER = os.environ.get("BOARD_USER", "firefly")
PASSWORD = os.environ.get("BOARD_PASS", "firefly")
REMOTE_HOME = os.environ.get("BOARD_HOME", "/home/firefly")


def get_client():
    try:
        import paramiko
    except ImportError:
        print("Install paramiko: py -3 -m pip install paramiko", file=sys.stderr)
        sys.exit(1)
    c = paramiko.SSHClient()
    c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    c.connect(HOST, username=USER, password=PASSWORD, timeout=10, allow_agent=False, look_for_keys=False)
    return c


def run_cmd(cmd, timeout=120, detach=False):
    c = get_client()
    try:
        if detach:
            inner = cmd.replace("'", "'\"'\"'")
            cmd = (
                "bash -lc 'fuser -k 8080/tcp 2>/dev/null; "
                f"nohup bash -lc \"cd {REMOTE_HOME} && {inner}\" >>/tmp/remote_bg.log 2>&1 </dev/null &'"
            )
        stdin, stdout, stderr = c.exec_command(cmd, timeout=timeout)
        out = stdout.read().decode(errors="replace")
        err = stderr.read().decode(errors="replace")
        code = stdout.channel.recv_exit_status()
        if out:
            print(out, end="" if out.endswith("\n") else "\n")
        if err:
            print(err, end="" if err.endswith("\n") else "\n", file=sys.stderr)
        return code
    finally:
        c.close()


def upload_files(local_dir, names):
    try:
        import paramiko
    except ImportError:
        sys.exit(1)
    c = get_client()
    try:
        sftp = c.open_sftp()
        for name in names:
            local = os.path.join(local_dir, name)
            remote = REMOTE_HOME + "/" + name
            if not os.path.isfile(local):
                print(f"SKIP missing: {local}")
                continue
            sftp.put(local, remote)
            print(f"UPLOAD {name} -> {remote}")
        sftp.close()
    finally:
        c.close()


def main():
    p = argparse.ArgumentParser()
    p.add_argument("command", nargs="?", help="Remote shell command")
    p.add_argument("--push", action="store_true", help="Push core py files to /home")
    p.add_argument("--local", default=os.path.dirname(os.path.abspath(__file__)))
    p.add_argument("--detach", action="store_true", help="Run remote command in background")
    args = p.parse_args()

    if args.push:
        files = [
            "config.py",
            "pid.py",
            "line_detector.py",
            "mavlink_comm.py",
            "tof_reader.py",
            "flight_controller.py",
            "blue_line_viewer.py",
            "focus_fast_viewer.py",
            "test_camera.py",
            "test_line_detect.py",
            "test_ground.py",
            "test_fc_diag.py",
            "test_fc_velocity.py",
            "test_line_fc_loop.py",
            "probe_cameras.py",
            "scan_fc_ports.py",
            "start_blue_viewer.sh",
            "debug_session.sh",
            "mavlink_relay.py",
            "start_mavlink_relay.sh",
            "bench_hud.py",
            "test_yaw_only.py",
            "flight_preview.py",
        ]
        upload_files(args.local, files)
        return

    if not args.command:
        p.print_help()
        sys.exit(1)
    sys.exit(run_cmd(args.command, detach=args.detach))


if __name__ == "__main__":
    main()
