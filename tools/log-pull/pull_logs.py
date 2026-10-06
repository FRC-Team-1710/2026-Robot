#!/usr/bin/env python3
"""Fetch the newest .uilog from the roboRIO over your shop WiFi to logs/.

Usage:
  python tools/log-pull/pull_logs.py --host 10.17.10.2 --count 1
"""
import argparse
import sys
from pathlib import Path

RIO_HOST = "10.17.10.2"
REMOTE_DIRS = ["/u/logs", "/home/lvuser/logs"]


def pull_sftp(host, out, count):
    """Try paramiko (lvuser, blank) first"""
    try:
        import paramiko
    except ImportError:
        return []
    ssh = paramiko.SSHClient()
    ssh.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    ssh.connect(host, username="lvuser", password="")
    hits = []
    try:
        sftp = ssh.open_sftp()
        for rd in REMOTE_DIRS:
            try:
                for attr in sftp.listdir_attr(rd):
                    if attr.filename.endswith(".wpilog"):
                        hits.append((rd, attr.filename, attr.st_mtime))
            except FileNotFoundError:
                pass
        hits.sort(key=lambda x: -x[2])
        got = []
        for rd, name, _ in hits[:count]:
            local = out / name
            with local.open("wb+") as f:
                sftp.get(f"{rd}/{name}", str(local))
            print(f"  ← {name}  ({rd})")
            got.append(local)
    finally:
        sftp.close(); ssh.close()
    return got


def pull_ftp(out, count):
    """No-dep fallback: anonymous FTP."""
    from ftplib import FTP
    got = []
    try:
        f = FTP(RIO_HOST, timeout=8)
        f.login()
        names = sorted(f.nlst() if False else _glob( f))
    except Exception as e:
        print("  FTP fallback failed:", e, file=sys.stderr)
    return got


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--host", default=RIO_HOST)
    ap.add_argument("--count", type=int, default=3)
    ap.add_argument("--out", default="logs")
    a = ap.parse_args()
    out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    got = pull_sftp(a.host, out, a.count) or pull_ftp(a.out, a.count)
    if not got:
        print("Nothing pulled. Is 10.17.10.2 reachable, and is a USB in slot 1 with /u/logs?")
        sys.exit(1)
    print("ok")


if __name__ == "__main__":
    main()