"""Shared helpers for the simulated-hardware tests.

Provides:
  * Scenario      - the motion described in tests/scenario.txt and its ground truth.
  * python_stream - a pure-Python generator that mimics what the ESP32 firmware sends
                    over serial. It is the fallback when no C++ compiler is available,
                    so the processing and GUI tests can run on any computer.
"""
import math
import random

SAMPLE_PERIOD_US = 10_000        # 100 Hz
START_TIMESTAMP_US = 5_000_000   # arbitrary micros() value of the first sample
ACCEL_NOISE_G = 0.004            # same noise as firmware_sim/sim_main.cpp
GYRO_NOISE_DPS = 0.05


class Scenario:
    """Motion scenario: single-axis rotation segments plus test events."""

    def __init__(self, segments, i2c_fail=None, recalibrate_at=None):
        self.segments = segments          # list of (duration_s, gx, gy, gz)
        self.i2c_fail = i2c_fail          # (start_s, end_s) or None
        self.recalibrate_at = recalibrate_at

    @property
    def duration(self):
        return sum(seg[0] for seg in self.segments)

    def angles(self, t):
        """True (roll, pitch, yaw) in degrees at stream time t (seconds)."""
        roll = pitch = yaw = 0.0
        elapsed = 0.0
        for duration, gx, gy, gz in self.segments:
            remaining = t - elapsed
            if remaining <= 0:
                break
            used = min(remaining, duration)
            roll += gx * used
            pitch += gy * used
            yaw += gz * used
            elapsed += duration
        return roll, pitch, yaw

    def rates(self, t):
        """True body rates (gx, gy, gz) in deg/s at stream time t."""
        elapsed = 0.0
        for duration, gx, gy, gz in self.segments:
            if elapsed <= t < elapsed + duration:
                return gx, gy, gz
            elapsed += duration
        return 0.0, 0.0, 0.0

    def is_settled(self, t, margin_s):
        """True if the sensor is not rotating and has not rotated for `margin_s`."""
        elapsed = 0.0
        for duration, gx, gy, gz in self.segments:
            moving = (gx, gy, gz) != (0, 0, 0)
            if moving and elapsed <= t < elapsed + duration + margin_s:
                return False
            elapsed += duration
        return True


def load_scenario(path):
    """Parse tests/scenario.txt."""
    segments, i2c_fail, recalibrate_at = [], None, None
    with open(path, encoding="utf-8") as handle:
        for raw_line in handle:
            line = raw_line.split("#", 1)[0].split()
            if not line:
                continue
            if line[0] == "i2c_fail":
                i2c_fail = (float(line[1]), float(line[2]))
            elif line[0] == "recalibrate":
                recalibrate_at = float(line[1])
            else:
                segments.append(tuple(float(v) for v in line[:4]))
    return Scenario(segments, i2c_fail, recalibrate_at)


def gravity(roll_deg, pitch_deg):
    """Gravity vector (g) in the sensor frame, as used by the GUI convention:
    roll = atan2(ay, az), pitch = atan2(-ax, hypot(ay, az))."""
    roll, pitch = math.radians(roll_deg), math.radians(pitch_deg)
    return (-math.sin(pitch),
            math.sin(roll) * math.cos(pitch),
            math.cos(roll) * math.cos(pitch))


def python_stream(scenario, seed=42):
    """Yield the serial lines a calibrated ESP32 would send for `scenario`.

    The firmware removes the sensor biases at startup, so only noise is added here.
    Samples inside the I2C failure window are skipped, like the real firmware does.
    """
    rng = random.Random(seed)
    yield "# Calibrating... keep sensor flat and still!"
    yield "# Calibration complete."
    fail_us = None
    if scenario.i2c_fail:
        fail_us = (round(scenario.i2c_fail[0] * 1e6), round(scenario.i2c_fail[1] * 1e6))
    warned = False
    total_samples = int((scenario.duration + 0.5) * 1e6 / SAMPLE_PERIOD_US)
    for k in range(total_samples):
        t_us = k * SAMPLE_PERIOD_US
        if fail_us and fail_us[0] <= t_us < fail_us[1]:
            if not warned:
                yield "# WARNING: I2C read failed, sample skipped."
                warned = True
            continue
        t = t_us / 1e6
        roll, pitch, _ = scenario.angles(t)
        gx, gy, gz = scenario.rates(t)
        ax, ay, az = gravity(roll, pitch)
        values = [ax + rng.gauss(0, ACCEL_NOISE_G),
                  ay + rng.gauss(0, ACCEL_NOISE_G),
                  az + rng.gauss(0, ACCEL_NOISE_G),
                  gx + rng.gauss(0, GYRO_NOISE_DPS),
                  gy + rng.gauss(0, GYRO_NOISE_DPS),
                  gz + rng.gauss(0, GYRO_NOISE_DPS)]
        yield ",".join(f"{v:.4f}" for v in values) + f",{START_TIMESTAMP_US + t_us}"
