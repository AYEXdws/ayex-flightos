#!/usr/bin/env python3
"""Generate separate assurance plots from AYEX hybrid Monte Carlo CSV files."""

from __future__ import annotations

import argparse
import csv
from pathlib import Path

import matplotlib.pyplot as plt


def rows(path: Path) -> list[dict[str, str]]:
    with path.open(newline="", encoding="utf-8") as source:
        data = list(csv.DictReader(source))
    if not data:
        raise ValueError(f"No Monte Carlo rows in {path}")
    return data


def values(data: list[dict[str, str]], key: str) -> list[float]:
    return [float(row[key]) for row in data]


def save_attitude_scatter(data: list[dict[str, str]], path: Path, title: str) -> None:
    fig = plt.figure(figsize=(9, 7))
    ax = fig.add_subplot(111)
    ax.scatter(
        values(data, "max_abs_roll_deg"),
        values(data, "max_abs_pitch_deg"),
        s=14,
        alpha=0.6,
    )
    ax.axvline(35.0, linestyle="--", label="Acceptance boundary")
    ax.axhline(35.0, linestyle="--")
    ax.set_xlabel("Peak |roll| (deg)")
    ax.set_ylabel("Peak |pitch| (deg)")
    ax.grid(True)
    ax.legend(loc="best")
    ax.set_title(f"{title} — Monte Carlo attitude envelope")
    fig.tight_layout()
    fig.savefig(path, dpi=170)
    plt.close(fig)


def save_final_speed_histogram(data: list[dict[str, str]], path: Path, title: str) -> None:
    fig = plt.figure(figsize=(10, 6.5))
    ax = fig.add_subplot(111)
    ax.hist(values(data, "final_horizontal_speed_m_s"), bins=35)
    ax.axvline(0.50, linestyle="--", label="Acceptance boundary")
    ax.set_xlabel("Final horizontal speed (m/s)")
    ax.set_ylabel("Runs")
    ax.grid(True)
    ax.legend(loc="best")
    ax.set_title(f"{title} — Final hover velocity distribution")
    fig.tight_layout()
    fig.savefig(path, dpi=170)
    plt.close(fig)


def save_altitude_envelope(data: list[dict[str, str]], path: Path, title: str) -> None:
    seeds = values(data, "seed")
    fig = plt.figure(figsize=(12, 6.5))
    ax = fig.add_subplot(111)
    ax.scatter(seeds, values(data, "min_altitude_m"), s=11, alpha=0.55, label="Minimum")
    ax.scatter(seeds, values(data, "max_altitude_m"), s=11, alpha=0.55, label="Maximum")
    ax.axhline(12.0, linestyle="--", label="Target altitude")
    ax.set_xlabel("Seed")
    ax.set_ylabel("Altitude (m)")
    ax.grid(True)
    ax.legend(loc="best")
    ax.set_title(f"{title} — Altitude envelope")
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

    data = rows(args.csv)
    args.output_dir.mkdir(parents=True, exist_ok=True)
    prefix = args.prefix or args.csv.stem
    save_attitude_scatter(data, args.output_dir / f"{prefix}_attitude_envelope.png", args.title)
    save_final_speed_histogram(data, args.output_dir / f"{prefix}_final_speed.png", args.title)
    save_altitude_envelope(data, args.output_dir / f"{prefix}_altitude_envelope.png", args.title)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
