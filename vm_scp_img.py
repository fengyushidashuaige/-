#!/usr/bin/env python3
"""SCP firmware img to VM."""
import os
import paramiko
import sys

HOST = "192.168.149.129"
USER = "fy"
PASSWORD = "123456"
LOCAL_IMG = r"D:\work\task_pc\Ubuntu\Ubuntu20.04\Desktop\AIO-3588L_Ubuntu20.04-Xfce-r31136_v1.4.0c_240905\AIO-3588L_Ubuntu20.04-Xfce-r31136_v1.4.0c_240905\AIO-3588L_Ubuntu20.04-Xfce-r31136_v1.4.0c_240905.img"
REMOTE_IMG = "/home/fy/rk_flash/firmware.img"

def progress(transferred, total):
    pct = transferred * 100 // total
    if pct % 5 == 0:
        print(f"\rSCP: {pct}% ({transferred//1024//1024}MB / {total//1024//1024}MB)", end="", flush=True)

def main():
    if not os.path.exists(LOCAL_IMG):
        print("IMG not found:", LOCAL_IMG)
        sys.exit(1)
    size = os.path.getsize(LOCAL_IMG)
    print(f"Uploading {size/1024/1024/1024:.2f} GB to {HOST}...")

    transport = paramiko.Transport((HOST, 22))
    transport.connect(username=USER, password=PASSWORD)
    sftp = paramiko.SFTPClient.from_transport(transport)
    sftp.put(LOCAL_IMG, REMOTE_IMG, callback=progress)
    print("\nDone.")
    sftp.close()
    transport.close()

if __name__ == "__main__":
    main()
