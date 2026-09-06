#!/usr/bin/env python3
from __future__ import annotations

import argparse
import ctypes as C
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from ayex_bridge import BridgeInput, BridgeOutput, FlightOSBridge


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Validate the Python/C++ bridge ABI and one closed-loop step."
    )
    parser.add_argument(
        "--library",
        type=Path,
        required=True,
        help="Exact CMake-built ayex_flight_bridge shared-library path.",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    if not args.library.is_file():
        raise FileNotFoundError(f"FlightOS bridge library not found: {args.library}")

    with FlightOSBridge(args.library) as bridge:
        sample = {
            "dt_s": 0.002,
            "gyro_rad_s": (0.0, 0.0, 0.0),
            "specific_force_m_s2": (0.0, 0.0, 9.80665),
            "altitude_m": 12.0,
            "vertical_velocity_m_s": 0.0,
            "airspeed_m_s": 0.0,
            "navigation_velocity_m_s": (0.0, 0.0, 0.0),
        }
        output = bridge.step(sample, request=1)
        assert output.mode == 1
        assert output.estimator_initialized == 1

    print(
        "Python/C++ bridge layout and first closed-loop step passed.",
        C.sizeof(BridgeInput),
        C.sizeof(BridgeOutput),
    )


if __name__ == "__main__":
    main()
