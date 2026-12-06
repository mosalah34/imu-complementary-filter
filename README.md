# imu-complementary-filter

Roll and pitch from an accelerometer and a gyroscope with a complementary
filter. Pure Python, no dependencies.

The gyroscope is smooth but drifts. The accelerometer has no drift but is noisy
and wrong whenever the device accelerates. The filter integrates the gyro and
pulls the result slowly toward the accelerometer angle:

```
angle = alpha * (angle + rate * dt) + (1 - alpha) * accel_angle
```

## Usage

```python
from complementary import ComplementaryFilter

flt = ComplementaryFilter(alpha=0.98, accel_gate=0.3)
roll, pitch = flt.update((ax, ay, az), (gx, gy, gz), dt)
```

Accelerations are in any unit (the filter uses ratios and the magnitude check
assumes 1.0 means gravity, change `gravity` if you use m/s^2). Gyro rates are in
degrees per second. Only the x and y rates are used.

## API

- `accel_to_angles(ax, ay, az)` returns `(roll, pitch)` in degrees from a gravity
  vector. Roll is about X, pitch about Y. A zero vector raises `ValueError`.
- `alpha_from_time_constant(tau, dt)` gives `tau / (tau + dt)`, so you can choose
  the filter by how many seconds the gyro is trusted for.
- `ComplementaryFilter(alpha=0.98, accel_gate=0.3, gravity=1.0)`
  - `update(accel, gyro, dt)` returns the new `(roll, pitch)`. The first call
    initialises the angles from the accelerometer.
  - `accel_gate` skips the accelerometer correction when its magnitude differs
    from gravity by more than that fraction, because the sample is then mostly
    motion. `gated_updates` counts how often that happened.

## Simulation

`examples/simulate_tilt.py` runs a synthetic 30 s roll motion at 100 Hz with a
gyro that has a constant bias of 0.8 deg/s plus noise, and an accelerometer with
noise and six shaken samples. The data is seeded, so the output reproduces.

```
Synthetic tilt: seed=20261206, 30 s at 100 Hz, gyro bias 0.8 deg/s
Shaken accelerometer samples gated: 6

estimator         RMSE deg
gyro only            13.32
accel only            3.18
complementary         0.40
```

The gyro-only estimate drifts because of the bias. The accelerometer-only
estimate is noisy and takes hits on the shaken samples. The complementary filter
has neither problem in this setup.

## Tests

```
python3 -m pytest tests -q
```

13 tests, no I/O. They cover the angle conversion round trip, the time constant
helper, initialisation, pure gyro integration, correction of a constant gyro
bias, and gating of a shaken accelerometer.

## Limitations

- The results above come from a synthetic simulation, not from a real IMU. The
  code has not been run on hardware, and the numbers are not measurements.
- Tilt only. Yaw cannot be observed from gravity, so it is not estimated. For
  heading you need a magnetometer or another reference.
- Fixed `alpha`. A Kalman or Madgwick filter adapts better but is more complex.
- Near pitch of +/-90 degrees roll becomes ill defined (gimbal lock).

## Layout

```
complementary.py              the library
tests/test_complementary.py   pytest suite
examples/simulate_tilt.py     synthetic simulation
```
