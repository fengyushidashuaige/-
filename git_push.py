#!/usr/bin/env python3
"""Commit and push using GITHUB_TOKEN from local .env (gitignored).

Usage:
  python git_push.py -m "fix: tune left ToF thresholds"
  python git_push.py -m "update config" config.py test_gutter_fc_loop.py
  python git_push.py --push-only
  python git_push.py --status
"""
import argparse
import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent


def load_dotenv(path: Path):
    if not path.is_file():
        return
    for line in path.read_text(encoding="utf-8-sig").splitlines():
        line = line.strip()
        if not line or line.startswith("#") or "=" not in line:
            continue
        key, val = line.split("=", 1)
        key = key.strip()
        val = val.strip().strip('"').strip("'")
        os.environ.setdefault(key, val)


def run(cmd, check=True):
    print("+", " ".join(cmd), flush=True)
    proc = subprocess.run(cmd, cwd=str(ROOT))
    if check and proc.returncode:
        sys.exit(proc.returncode)
    return proc.returncode


def git_output(cmd):
    out = subprocess.check_output(cmd, cwd=str(ROOT), universal_newlines=True)
    return out.strip()


def has_staged_changes() -> bool:
    return subprocess.run(
        ["git", "diff", "--cached", "--quiet"],
        cwd=str(ROOT),
    ).returncode != 0


def push_with_token(token: str):
    import base64

    branch = git_output(["git", "branch", "--show-current"])
    print(f"+ git push origin {branch}", flush=True)
    basic = base64.b64encode(("x-access-token:" + token).encode()).decode()
    env = os.environ.copy()
    env["GIT_TERMINAL_PROMPT"] = "0"
    proc = subprocess.run(
        [
            "git",
            "-c", "credential.helper=",
            "-c", f"http.extraHeader=Authorization: Basic {basic}",
            "push",
            "-u",
            "origin",
            branch,
        ],
        cwd=str(ROOT),
        env=env,
    )
    if proc.returncode:
        sys.exit(proc.returncode)


def main():
    parser = argparse.ArgumentParser(description="Local git commit + push helper")
    parser.add_argument("-m", "--message", help="Commit message")
    parser.add_argument("files", nargs="*", help="Optional paths to stage")
    parser.add_argument("--push-only", action="store_true", help="Push existing commits only")
    parser.add_argument("--status", action="store_true", help="Show git status")
    args = parser.parse_args()

    load_dotenv(ROOT / ".env")

    if args.status:
        run(["git", "status", "-sb"], check=False)
        return

    if not args.push_only:
        if not args.message:
            print("error: -m/--message is required unless --push-only", file=sys.stderr)
            sys.exit(1)
        if args.files:
            run(["git", "add", "--", *args.files])
        else:
            run(["git", "add", "-A"])
        if has_staged_changes():
            run(["git", "commit", "-m", args.message])
        else:
            print("nothing to commit", flush=True)

    token = os.environ.get("GITHUB_TOKEN") or os.environ.get("GH_TOKEN")
    if not token:
        print(
            "error: set GITHUB_TOKEN in .env (copy from .env.example)\n"
            "       generate token: https://github.com/settings/tokens",
            file=sys.stderr,
        )
        sys.exit(1)
    push_with_token(token)
    print("push ok", flush=True)


if __name__ == "__main__":
    main()
