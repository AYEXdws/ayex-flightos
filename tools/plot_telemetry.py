#!/usr/bin/env python3
"""Generate separate telemetry plots from an AYEX simulation CSV."""

from __future__ import annotations

import argparse
import csv
from pathlib import Path

import matplotlib.pyplot as plt


def read_columns(path: Path) -> dict[str, list[float]]:
    with path.open(newline="", encoding="utf-8") as source:
        rows = list(csv.DictReader(source))
    if not rows:
        raise ValueError(f"No telemetry rows in {path}")
    return {
        key: [float(row[key]) for row in rows]
        for key in rows[0]
    }


def save_attitude(data: dict[str, list[float]], path: Path) -> None:
    fig = plt.figure(figsize=(11, 6))
    ax = fig.add_subplot(111)
    ax.plot(data["time_s"], data["true_roll_deg"], label="True roll")
    ax.plot(data["time_s"], data["est_roll_deg"], label="Estimated roll")
    ax.plot(data["time_s"], data["true_pitch_deg"], label="True pitch")
    ax.plot(data["time_s"], data["est_pitch_deg"], label="Estimated pitch")
    ax.set_title("AYEX VTOL — Attitude")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Angle (deg)")
    ax.grid(True)
    ax.legend()
    fig.tight_layout()
    fig.savefig(path, dpi=160)
    plt.close(fig)


def save_altitude(data: dict[str, list[float]], path: Path) -> None:
    fig = plt.figure(figsize=(11, 6))
    ax = fig.add_subplot(111)
    ax.plot(data["time_s"], data["altitude_m"], label="True altitude")
    ax.plot(data["time_s"], data["altitude_sensor_m"], label="Sensor altitude")
    ax.axhline(1.5, label="Target altitude")
    ax.set_title("AYEX VTOL — Altitude")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Altitude (m)")
    ax.grid(True)
    ax.legend()
    fig.tight_layout()
    fig.savefig(path, dpi=160)
    plt.close(fig)


def save_actuators(data: dict[str, list[float]], path: Path) -> None:
    fig = plt.figure(figsize=(11, 6))
    ax = fig.add_subplot(111)
    ax.plot(data["time_s"], data["left_thrust_n"], label="Left thrust")
    ax.plot(data["time_s"], data["right_thrust_n"], label="Right thrust")
    ax.plot(data["time_s"], data["left_tilt_deg"], label="Left tilt")
    ax.plot(data["time_s"], data["right_tilt_deg"], label="Right tilt")
    ax.set_title("AYEX VTOL — Actuators")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("N / deg")
    ax.grid(True)
    ax.legend()
    fig.tight_layout()
    fig.savefig(path, dpi=160)
    plt.close(fig)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("csv", type=Path)
    parser.add_argument("--output-dir", type=Path, default=Path("out/plots"))
    parser.add_argument("--prefix", default=None)
    args = parser.parse_args()

    data = read_columns(args.csv)
    args.output_dir.mkdir(parents=True, exist_ok=True)
    prefix = args.prefix or args.csv.stem
    save_attitude(data, args.output_dir / f"{prefix}_attitude.png")
    save_altitude(data, args.output_dir / f"{prefix}_altitude.png")
    save_actuators(data, args.output_dir / f"{prefix}_actuators.png")
    print(args.output_dir)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
