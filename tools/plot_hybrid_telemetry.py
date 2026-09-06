#!/usr/bin/env python3
"""Generate separate plots for AYEX hybrid VTOL telemetry."""

from __future__ import annotations

import argparse
import csv
import math
from pathlib import Path

import matplotlib.pyplot as plt


def read_rows(path: Path) -> list[dict[str, str]]:
    with path.open(newline="", encoding="utf-8") as source:
        rows = list(csv.DictReader(source))
    if not rows:
        raise ValueError(f"No telemetry rows in {path}")
    return rows


def numeric(rows: list[dict[str, str]], key: str) -> list[float]:
    return [float(row[key]) for row in rows]


def add_mode_changes(ax: plt.Axes, rows: list[dict[str, str]]) -> None:
    previous = rows[0]["mode"]
    for row in rows[1:]:
        mode = row["mode"]
        if mode != previous:
            time_s = float(row["time_s"])
            ax.axvline(time_s, linewidth=0.8, linestyle="--", alpha=0.65)
            ax.text(
                time_s,
                0.98,
                mode,
                rotation=90,
                va="top",
                ha="right",
                transform=ax.get_xaxis_transform(),
                fontsize=8,
            )
            previous = mode


def save_transition(rows: list[dict[str, str]], path: Path, title: str) -> None:
    time_s = numeric(rows, "time_s")
    fig = plt.figure(figsize=(12, 6.5))
    ax = fig.add_subplot(111)
    ax.plot(time_s, numeric(rows, "true_airspeed_m_s"), label="True airspeed")
    ax.plot(time_s, numeric(rows, "measured_airspeed_m_s"), label="Measured airspeed")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Airspeed (m/s)")
    ax.grid(True)
    add_mode_changes(ax, rows)

    secondary = ax.twinx()
    secondary.plot(
        time_s,
        numeric(rows, "tilt_schedule_deg"),
        linestyle="--",
        label="Tilt schedule",
    )
    secondary.set_ylabel("Nacelle schedule (deg)")

    handles_a, labels_a = ax.get_legend_handles_labels()
    handles_b, labels_b = secondary.get_legend_handles_labels()
    ax.legend(handles_a + handles_b, labels_a + labels_b, loc="best")
    ax.set_title(f"{title} — Transition schedule")
    fig.tight_layout()
    fig.savefig(path, dpi=170)
    plt.close(fig)


def save_attitude(rows: list[dict[str, str]], path: Path, title: str) -> None:
    time_s = numeric(rows, "time_s")
    fig = plt.figure(figsize=(12, 6.5))
    ax = fig.add_subplot(111)
    ax.plot(time_s, numeric(rows, "true_roll_deg"), label="True roll")
    ax.plot(time_s, numeric(rows, "est_roll_deg"), label="Estimated roll")
    ax.plot(time_s, numeric(rows, "true_pitch_deg"), label="True pitch")
    ax.plot(time_s, numeric(rows, "est_pitch_deg"), label="Estimated pitch")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Angle (deg)")
    ax.grid(True)
    add_mode_changes(ax, rows)
    ax.legend(loc="best")
    ax.set_title(f"{title} — Attitude estimation and control")
    fig.tight_layout()
    fig.savefig(path, dpi=170)
    plt.close(fig)


def save_altitude(rows: list[dict[str, str]], path: Path, title: str) -> None:
    time_s = numeric(rows, "time_s")
    fig = plt.figure(figsize=(12, 6.5))
    ax = fig.add_subplot(111)
    ax.plot(time_s, numeric(rows, "altitude_m"), label="Altitude")
    ax.axhline(12.0, linestyle="--", label="Target altitude")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Altitude (m)")
    ax.grid(True)
    add_mode_changes(ax, rows)
    ax.legend(loc="best")
    ax.set_title(f"{title} — Altitude")
    fig.tight_layout()
    fig.savefig(path, dpi=170)
    plt.close(fig)


def save_recovery(rows: list[dict[str, str]], path: Path, title: str) -> None:
    time_s = numeric(rows, "time_s")
    vx = numeric(rows, "vel_x_m_s")
    vy = numeric(rows, "vel_y_m_s")
    horizontal_speed = [math.hypot(x, y) for x, y in zip(vx, vy)]

    fig = plt.figure(figsize=(12, 6.5))
    ax = fig.add_subplot(111)
    ax.plot(time_s, horizontal_speed, label="Horizontal speed")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Horizontal speed (m/s)")
    ax.grid(True)
    add_mode_changes(ax, rows)

    secondary = ax.twinx()
    secondary.plot(
        time_s,
        numeric(rows, "left_tilt_deg"),
        linestyle="--",
        label="Left nacelle",
    )
    secondary.plot(
        time_s,
        numeric(rows, "right_tilt_deg"),
        linestyle=":",
        label="Right nacelle",
    )
    secondary.set_ylabel("Actual nacelle angle (deg)")

    handles_a, labels_a = ax.get_legend_handles_labels()
    handles_b, labels_b = secondary.get_legend_handles_labels()
    ax.legend(handles_a + handles_b, labels_a + labels_b, loc="best")
    ax.set_title(f"{title} — Hover/abort recovery")
    fig.tight_layout()
    fig.savefig(path, dpi=170)
    plt.close(fig)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("csv", type=Path)
    parser.add_argument("--output-dir", type=Path, default=Path("out/hybrid_plots"))
    parser.add_argument("--prefix", default=None)
    parser.add_argument("--title", default="AYEX VTOL")
    args = parser.parse_args()

    rows = read_rows(args.csv)
    args.output_dir.mkdir(parents=True, exist_ok=True)
    prefix = args.prefix or args.csv.stem
    save_transition(rows, args.output_dir / f"{prefix}_transition.png", args.title)
    save_attitude(rows, args.output_dir / f"{prefix}_attitude.png", args.title)
    save_altitude(rows, args.output_dir / f"{prefix}_altitude.png", args.title)
    save_recovery(rows, args.output_dir / f"{prefix}_recovery.png", args.title)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
