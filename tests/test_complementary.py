import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from complementary import ComplementaryFilter, accel_to_angles, alpha_from_time_constant


def gravity_at(roll_deg, pitch_deg):
    r, p = math.radians(roll_deg), math.radians(pitch_deg)
    return (-math.sin(p), math.sin(r) * math.cos(p), math.cos(r) * math.cos(p))


def test_flat_is_zero():
    assert accel_to_angles(0, 0, 1) == pytest.approx((0.0, 0.0))


@pytest.mark.parametrize("roll,pitch", [(30, 0), (-45, 10), (10, -60), (80, 20)])
def test_angles_round_trip(roll, pitch):
    assert accel_to_angles(*gravity_at(roll, pitch)) == pytest.approx((roll, pitch), abs=1e-9)


def test_zero_vector_rejected():
    with pytest.raises(ValueError):
        accel_to_angles(0, 0, 0)


def test_alpha_from_time_constant():
    assert alpha_from_time_constant(0.5, 0.5) == pytest.approx(0.5)
    assert alpha_from_time_constant(1.0, 0.01) == pytest.approx(1.0 / 1.01)
    with pytest.raises(ValueError):
        alpha_from_time_constant(0, 0.01)


def test_invalid_parameters():
    with pytest.raises(ValueError):
        ComplementaryFilter(alpha=1.5)
    with pytest.raises(ValueError):
        ComplementaryFilter(accel_gate=-1)
    with pytest.raises(ValueError):
        ComplementaryFilter().update((0, 0, 1), (0, 0, 0), 0)


def test_first_update_uses_accelerometer():
    f = ComplementaryFilter()
    assert f.update(gravity_at(20, -5), (0, 0, 0), 0.01) == pytest.approx((20, -5))


def test_first_update_zero_vector_rejected():
    with pytest.raises(ValueError):
        ComplementaryFilter().update((0, 0, 0), (0, 0, 0), 0.01)


def test_gyro_integrates_when_alpha_is_one():
    f = ComplementaryFilter(alpha=1.0)
    f.update((0, 0, 1), (0, 0, 0), 0.01)
    for _ in range(100):
        f.update((0, 0, 1), (10, 0, 0), 0.01)
    assert f.roll == pytest.approx(10.0)


def test_gyro_bias_is_corrected_by_accelerometer():
    f = ComplementaryFilter(alpha=0.98)
    f.update((0, 0, 1), (0, 0, 0), 0.01)
    for _ in range(3000):
        f.update((0, 0, 1), (1.0, 0, 0), 0.01)  # constant bias, true angle 0
    assert abs(f.roll) < 1.0


def test_gate_ignores_shaken_accelerometer():
    f = ComplementaryFilter(alpha=0.5, accel_gate=0.2)
    f.update((0, 0, 1), (0, 0, 0), 0.01)
    f.update((0, 3, 3), (0, 0, 0), 0.01)  # magnitude ~4.2 g
    assert f.roll == pytest.approx(0.0)
    assert f.gated_updates == 1
