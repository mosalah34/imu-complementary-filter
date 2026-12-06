"""Compare gyro-only, accelerometer-only and complementary tilt estimates.

All data is synthetic and seeded: a made-up tilt motion, a gyro with constant
bias and noise, an accelerometer with noise and a few shaken samples.
No sensor is involved.

    python3 examples/simulate_tilt.py
"""

import math
import random
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from complementary import ComplementaryFilter, accel_to_angles  # noqa: E402

SEED = 20261206
DT = 0.01
STEPS = 3000  # 30 s
GYRO_BIAS = 0.8  # deg/s
GYRO_NOISE = 0.5
ACC_NOISE = 0.03


def true_roll(t):
    return 25.0 * math.sin(2 * math.pi * t / 10.0)


def main():
    rng = random.Random(SEED)
    flt = ComplementaryFilter(alpha=0.98, accel_gate=0.3)
    gyro_angle = None
    errs = {"gyro only": 0.0, "accel only": 0.0, "complementary": 0.0}
    for i in range(STEPS):
        t = i * DT
        r = math.radians(true_roll(t))
        rate = (true_roll(t + DT) - true_roll(t)) / DT
        shake = 1.0 if i % 500 == 250 else 0.0
        acc = (
            rng.gauss(0, ACC_NOISE) + shake * 1.5,
            math.sin(r) + rng.gauss(0, ACC_NOISE) + shake * 1.5,
            math.cos(r) + rng.gauss(0, ACC_NOISE),
        )
        gyro = (rate + GYRO_BIAS + rng.gauss(0, GYRO_NOISE), 0.0, 0.0)
        est = flt.update(acc, gyro, DT)[0]
        acc_roll = accel_to_angles(*acc)[0]
        gyro_angle = acc_roll if gyro_angle is None else gyro_angle + gyro[0] * DT
        truth = true_roll(t)
        errs["gyro only"] += (gyro_angle - truth) ** 2
        errs["accel only"] += (acc_roll - truth) ** 2
        errs["complementary"] += (est - truth) ** 2
    print("Synthetic tilt: seed={}, {} s at {} Hz, gyro bias {} deg/s".format(
        SEED, int(STEPS * DT), int(1 / DT), GYRO_BIAS))
    print("Shaken accelerometer samples gated: {}".format(flt.gated_updates))
    print()
    print("{:<15} {:>10}".format("estimator", "RMSE deg"))
    for name, total in errs.items():
        print("{:<15} {:>10.2f}".format(name, math.sqrt(total / STEPS)))


if __name__ == "__main__":
    main()
