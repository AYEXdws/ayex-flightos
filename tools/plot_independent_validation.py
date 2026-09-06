#!/usr/bin/env python3
"""Plot independent Python 6-DoF cross-validation telemetry.

Each output file contains one chart (no subplot grids) so results remain legible
when embedded in reports.
"""
from __future__ import annotations

import argparse
import csv
import math
from pathlib import Path

import matplotlib.pyplot as plt


def rows(path: Path) -> list[dict[str, str]]:
    with path.open(newline="", encoding="utf-8") as handle:
        data = list(csv.DictReader(handle))
    if not data:
        raise ValueError(f"No telemetry in {path}")
    return data


def values(data: list[dict[str, str]], name: str) -> list[float]:
    return [float(row[name]) for row in data]


def mode_lines(ax: plt.Axes, data: list[dict[str, str]]) -> None:
    previous = data[0]["mode"]
    for row in data[1:]:
        current = row["mode"]
        if current != previous:
            t = float(row["time_s"])
            ax.axvline(t, linestyle="--", linewidth=0.8, alpha=0.6)
            ax.text(t, 0.98, current, rotation=90, va="top", ha="right",
                    transform=ax.get_xaxis_transform(), fontsize=8)
            previous = current


def save_attitude(data: list[dict[str, str]], path: Path, title: str) -> None:
    t = values(data, "time_s")
    fig = plt.figure(figsize=(12, 6.5))
    ax = fig.add_subplot(111)
    ax.plot(t, values(data, "truth_roll_deg"), label="True roll")
    ax.plot(t, values(data, "hover_roll_target_deg"), linestyle="--", label="Hover roll target")
    ax.plot(t, values(data, "truth_pitch_deg"), label="True pitch")
    ax.plot(t, values(data, "hover_pitch_target_deg"), linestyle="--", label="Hover pitch target")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Angle (deg)")
    ax.grid(True)
    mode_lines(ax, data)
    ax.legend(loc="best")
    ax.set_title(f"{title} — Attitude and hover targets")
    fig.tight_layout()
    fig.savefig(path, dpi=180)
    plt.close(fig)


def save_velocity(data: list[dict[str, str]], path: Path, title: str) -> None:
    t = values(data, "time_s")
    fig = plt.figure(figsize=(12, 6.5))
    ax = fig.add_subplot(111)
    ax.plot(t, values(data, "ground_speed_m_s"), label="Ground speed")
    ax.plot(t, values(data, "velocity_x_m_s"), label="World velocity X")
    ax.plot(t, values(data, "velocity_y_m_s"), label="World velocity Y")
    ax.axhline(0.0, linewidth=0.8)
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Speed (m/s)")
    ax.grid(True)
    mode_lines(ax, data)
    ax.legend(loc="best")
    ax.set_title(f"{title} — Horizontal recovery")
    fig.tight_layout()
    fig.savefig(path, dpi=180)
    plt.close(fig)


def save_nacelles(data: list[dict[str, str]], path: Path, title: str) -> None:
    t = values(data, "time_s")
    fig = plt.figure(figsize=(12, 6.5))
    ax = fig.add_subplot(111)
    ax.plot(t, values(data, "left_tilt_deg"), label="Actual left nacelle")
    ax.plot(t, values(data, "right_tilt_deg"), label="Actual right nacelle")
    ax.plot(t, values(data, "commanded_base_tilt_deg"), linestyle="--", label="Base schedule")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Nacelle angle (deg)")
    ax.grid(True)
    mode_lines(ax, data)
    ax.legend(loc="best")
    ax.set_title(f"{title} — Nacelle recovery")
    fig.tight_layout()
    fig.savefig(path, dpi=180)
    plt.close(fig)


def save_authority(data: list[dict[str, str]], path: Path, title: str) -> None:
    t = values(data, "time_s")
    fig = plt.figure(figsize=(12, 6.5))
    ax = fig.add_subplot(111)
    ax.plot(t, values(data, "rotor_hover_authority"), label="Rotor hover authority")
    ax.plot(t, values(data, "surface_authority"), label="Surface authority")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Authority (0–1)")
    ax.set_ylim(-0.05, 1.05)
    ax.grid(True)
    mode_lines(ax, data)
    ax.legend(loc="best")
    ax.set_title(f"{title} — Control-authority hand-off")
    fig.tight_layout()
    fig.savefig(path, dpi=180)
    plt.close(fig)


def save_altitude(data: list[dict[str, str]], path: Path, title: str) -> None:
    t = values(data, "time_s")
    fig = plt.figure(figsize=(12, 6.5))
    ax = fig.add_subplot(111)
    ax.plot(t, values(data, "altitude_m"), label="Altitude")
    ax.axhline(12.0, linestyle="--", label="Target")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Altitude (m)")
    ax.grid(True)
    mode_lines(ax, data)
    ax.legend(loc="best")
    ax.set_title(f"{title} — Altitude")
    fig.tight_layout()
    fig.savefig(path, dpi=180)
    plt.close(fig)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("csv", type=Path)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--prefix")
    parser.add_argument("--title", default="AYEX independent 6-DoF")
    args = parser.parse_args()
    data = rows(args.csv)
    args.output_dir.mkdir(parents=True, exist_ok=True)
    prefix = args.prefix or args.csv.stem
    save_attitude(data, args.output_dir/f"{prefix}_attitude.png", args.title)
    save_velocity(data, args.output_dir/f"{prefix}_velocity.png", args.title)
    save_nacelles(data, args.output_dir/f"{prefix}_nacelles.png", args.title)
    save_authority(data, args.output_dir/f"{prefix}_authority.png", args.title)
    save_altitude(data, args.output_dir/f"{prefix}_altitude.png", args.title)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
