"""Complementary filter for tilt (roll and pitch) from accelerometer and gyroscope.

The gyroscope is smooth but drifts. The accelerometer is drift free but noisy
and corrupted by motion. The filter integrates the gyro and pulls the result
slowly toward the accelerometer angle:

    angle = alpha * (angle + rate * dt) + (1 - alpha) * accel_angle

Dependency free. Angles are in degrees, rates in degrees per second, and
accelerations in any unit (only the ratios matter).
"""

from __future__ import annotations

import math
from typing import Tuple

__all__ = ["accel_to_angles", "alpha_from_time_constant", "ComplementaryFilter"]


def accel_to_angles(ax: float, ay: float, az: float) -> Tuple[float, float]:
    """Roll and pitch in degrees from a gravity vector.

    Uses the common aerospace convention: roll about X, pitch about Y.
    Raises ValueError for a zero vector, which has no direction.
    """
    if ax == 0 and ay == 0 and az == 0:
        raise ValueError("acceleration vector must not be zero")
    roll = math.degrees(math.atan2(ay, az))
    pitch = math.degrees(math.atan2(-ax, math.hypot(ay, az)))
    return roll, pitch


def alpha_from_time_constant(tau: float, dt: float) -> float:
    """Filter weight for a time constant ``tau`` seconds at sample step ``dt``."""
    if tau <= 0:
        raise ValueError("tau must be positive")
    if dt <= 0:
        raise ValueError("dt must be positive")
    return tau / (tau + dt)


class ComplementaryFilter:
    """Streaming roll/pitch estimator.

    ``alpha`` close to 1 trusts the gyro more. ``accel_gate`` ignores the
    accelerometer when the measured magnitude differs from 1 g by more than
    that fraction, since the reading is then dominated by motion, not gravity.
    The first update initialises the angles from the accelerometer.
    """

    def __init__(self, alpha: float = 0.98, accel_gate: float = 0.3, gravity: float = 1.0) -> None:
        if not 0.0 <= alpha <= 1.0:
            raise ValueError("alpha must be between 0 and 1")
        if accel_gate < 0:
            raise ValueError("accel_gate must not be negative")
        if gravity <= 0:
            raise ValueError("gravity must be positive")
        self.alpha = alpha
        self.accel_gate = accel_gate
        self.gravity = gravity
        self.roll = 0.0
        self.pitch = 0.0
        self._ready = False
        self.gated_updates = 0

    def update(self, accel: Tuple[float, float, float], gyro: Tuple[float, float, float], dt: float) -> Tuple[float, float]:
        """Feed one sample. ``gyro`` is (x, y, z) deg/s; only x and y are used."""
        if dt <= 0:
            raise ValueError("dt must be positive")
        ax, ay, az = accel
        magnitude = math.sqrt(ax * ax + ay * ay + az * az)
        usable = magnitude > 0 and abs(magnitude - self.gravity) <= self.accel_gate * self.gravity
        if not self._ready:
            if magnitude == 0:
                raise ValueError("first sample needs a non-zero acceleration")
            self.roll, self.pitch = accel_to_angles(ax, ay, az)
            self._ready = True
            return self.roll, self.pitch
        roll = self.roll + gyro[0] * dt
        pitch = self.pitch + gyro[1] * dt
        if usable:
            acc_roll, acc_pitch = accel_to_angles(ax, ay, az)
            roll = self.alpha * roll + (1.0 - self.alpha) * acc_roll
            pitch = self.alpha * pitch + (1.0 - self.alpha) * acc_pitch
        else:
            self.gated_updates += 1
        self.roll, self.pitch = roll, pitch
        return roll, pitch
