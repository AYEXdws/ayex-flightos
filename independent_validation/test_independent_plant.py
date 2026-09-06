#!/usr/bin/env python3
from __future__ import annotations

import numpy as np
from plant import IndependentTiltrotorPlant


def main() -> int:
    plant = IndependentTiltrotorPlant(seed=1)
    plant.act[4:] = [1e-10, -1e-10, 1e-10]
    command = np.zeros(7)
    for _ in range(200):
        plant._actuator_step(command, 0.01)
    assert np.all(plant.act[4:] == 0.0), plant.act
    print("Independent plant actuator denormal flush passed.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
