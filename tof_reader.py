# TFMini LiDAR UART reader
# Protocol: 9 bytes per frame, 115200 8N1
# HEADER(0x59 0x59) DIST_L DIST_H STRENGTH_L STRENGTH_H MODE RESERVED CHECKSUM

import serial
import time
from typing import Optional


class TFMiniReader:
    def __init__(self, port: str, baud: int = 115200, timeout: float = 0.1):
        self.port = port
        self._ser = None
        self._baud = baud
        self._timeout = timeout
        self._last_distance = None
        self._last_time = 0

    def open(self) -> bool:
        try:
            self._ser = serial.Serial(
                self.port, self._baud,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=self._timeout
            )
            self._ser.reset_input_buffer()
            return True
        except Exception as e:
            print(f"[TOF] Failed to open {self.port}: {e}")
            return False

    def read_distance(self) -> Optional[int]:
        """Non-blocking: returns distance in cm, or None if no valid frame."""
        if self._ser is None:
            return None

        buf = bytearray()
        while self._ser.in_waiting > 0:
            buf.append(self._ser.read(1)[0])

        # Search for frame header 0x59 0x59
        dist = None
        i = 0
        while i <= len(buf) - 9:
            if buf[i] == 0x59 and buf[i + 1] == 0x59:
                frame = buf[i:i + 9]
                # Verify checksum: sum of first 8 bytes, lower 8 bits
                chk = sum(frame[:8]) & 0xFF
                if chk == frame[8]:
                    dist = frame[2] | (frame[3] << 8)
                    self._last_distance = dist
                    self._last_time = time.time()
                i += 9
            else:
                i += 1

        return dist

    def get_last_distance(self) -> Optional[int]:
        """Get most recent valid reading (non-blocking, no serial read)."""
        return self._last_distance

    def get_elapsed(self) -> float:
        """Seconds since last valid reading."""
        return time.time() - self._last_time

    def close(self):
        if self._ser:
            self._ser.close()
            self._ser = None
