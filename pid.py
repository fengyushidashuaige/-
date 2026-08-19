# Generic PID controller with anti-windup and output limiting

import time
import math


class PID:
    def __init__(self, kp=0.0, ki=0.0, kd=0.0, max_i=0.0, max_out=1.0):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.max_i = max_i
        self.max_out = max_out
        self.reset()

    def reset(self):
        self._integral = 0.0
        self._prev_error = 0.0
        self._prev_time = None

    def update(self, error: float, dt: float = None) -> float:
        now = time.time()
        if self._prev_time is None:
            self._prev_time = now
            self._prev_error = error
            # First sample: still apply P so motion starts immediately after reset.
            p0 = self.kp * error
            return max(-self.max_out, min(self.max_out, p0))

        if dt is None:
            dt = now - self._prev_time
        if dt <= 0:
            dt = 0.001

        # Proportional
        p = self.kp * error

        # Integral with anti-windup
        self._integral += error * dt
        self._integral = max(-self.max_i, min(self.max_i, self._integral))
        i = self.ki * self._integral

        # Derivative
        d = self.kd * (error - self._prev_error) / dt

        output = p + i + d
        output = max(-self.max_out, min(self.max_out, output))

        self._prev_error = error
        self._prev_time = now
        return output


class SlewLimiter:
    """Rate-limit control output changes for smoother flight."""

    def __init__(self, max_rate: float):
        self.max_rate = max(0.0, float(max_rate))
        self._value = 0.0

    def reset(self, value: float = 0.0):
        self._value = float(value)

    def step(self, target: float, dt: float) -> float:
        if dt <= 0:
            dt = 0.001
        if self.max_rate <= 0:
            self._value = float(target)
            return self._value
        max_delta = self.max_rate * dt
        delta = float(target) - self._value
        delta = max(-max_delta, min(max_delta, delta))
        self._value += delta
        return self._value


class CommandCoast:
    """Decay last vy/yaw smoothly when track is lost — avoid hard zero stutter."""

    def __init__(self, decay_sec: float = 0.85):
        self.decay_sec = max(0.05, float(decay_sec))
        self.vy = 0.0
        self.yaw = 0.0
        self._lost_for = 0.0

    def reset(self):
        self.vy = 0.0
        self.yaw = 0.0
        self._lost_for = 0.0

    def update(self, active: bool, vy: float, yaw: float, dt: float) -> tuple:
        if active:
            self._lost_for = 0.0
            self.vy = float(vy)
            self.yaw = float(yaw)
            return self.vy, self.yaw
        if self.vy == 0.0 and self.yaw == 0.0:
            return 0.0, 0.0
        self._lost_for += max(dt, 0.001)
        fade = math.exp(-self._lost_for / self.decay_sec)
        self.vy *= fade
        self.yaw *= fade
        if abs(self.vy) < 0.002 and abs(self.yaw) < 0.002:
            self.vy = 0.0
            self.yaw = 0.0
            self._lost_for = 0.0
        return self.vy, self.yaw
