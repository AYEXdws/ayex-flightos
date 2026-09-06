#!/usr/bin/env python3
"""Run randomized AYEX VTOL simulations and produce CSV/JSON assurance reports."""

from __future__ import annotations

import argparse
import csv
import json
import subprocess
import tempfile
from dataclasses import dataclass
from pathlib import Path
from typing import Any


@dataclass(frozen=True)
class AcceptanceCriteria:
    max_final_roll_deg: float = 5.0
    max_final_pitch_deg: float = 5.0
    max_final_altitude_error_m: float = 0.15
    max_attitude_rms_deg: float = 12.0
    max_peak_roll_deg: float = 60.0
    max_peak_pitch_deg: float = 60.0


def accepted(result: dict[str, Any], criteria: AcceptanceCriteria) -> bool:
    return bool(
        result["finite"]
        and result["safe"]
        and abs(float(result["final_roll_deg"])) <= criteria.max_final_roll_deg
        and abs(float(result["final_pitch_deg"])) <= criteria.max_final_pitch_deg
        and abs(float(result["final_altitude_error_m"]))
        <= criteria.max_final_altitude_error_m
        and float(result["attitude_rms_deg"]) <= criteria.max_attitude_rms_deg
        and float(result["max_abs_roll_deg"]) <= criteria.max_peak_roll_deg
        and float(result["max_abs_pitch_deg"]) <= criteria.max_peak_pitch_deg
    )


def percentile(values: list[float], percent: float) -> float:
    if not values:
        return float("nan")
    ordered = sorted(values)
    index = (len(ordered) - 1) * percent / 100.0
    lower = int(index)
    upper = min(lower + 1, len(ordered) - 1)
    fraction = index - lower
    return ordered[lower] * (1.0 - fraction) + ordered[upper] * fraction


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--binary", type=Path, default=Path("build/ayex_vtol_sim"))
    parser.add_argument(
        "--scenario",
        choices=("nominal", "gust", "motor_mismatch", "combined"),
        default="combined",
    )
    parser.add_argument("--runs", type=int, default=500)
    parser.add_argument("--duration", type=float, default=12.0)
    parser.add_argument("--first-seed", type=int, default=1)
    parser.add_argument("--output-dir", type=Path, default=Path("out/monte_carlo"))
    args = parser.parse_args()

    binary = args.binary.resolve()
    if not binary.is_file():
        raise SystemExit(f"Simulation binary not found: {binary}")
    if args.runs <= 0:
        raise SystemExit("--runs must be positive")

    args.output_dir.mkdir(parents=True, exist_ok=True)
    criteria = AcceptanceCriteria()
    records: list[dict[str, Any]] = []

    with tempfile.TemporaryDirectory(prefix="ayex-mc-") as temporary_directory:
        temporary_path = Path(temporary_directory)
        for offset in range(args.runs):
            seed = args.first_seed + offset
            summary_path = temporary_path / f"run-{seed}.json"
            command = [
                str(binary),
                "--scenario",
                args.scenario,
                "--duration",
                str(args.duration),
                "--seed",
                str(seed),
                "--randomize",
                "--summary-json",
                str(summary_path),
            ]
            completed = subprocess.run(
                command,
                check=False,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.PIPE,
                text=True,
            )
            if completed.returncode not in (0, 2) or not summary_path.is_file():
                records.append(
                    {
                        "scenario": args.scenario,
                        "seed": seed,
                        "finite": False,
                        "safe": False,
                        "accepted": False,
                        "runner_error": completed.stderr.strip()
                        or f"return code {completed.returncode}",
                    }
                )
                continue

            result = json.loads(summary_path.read_text(encoding="utf-8"))
            result["accepted"] = accepted(result, criteria)
            result["runner_error"] = ""
            records.append(result)

    csv_path = args.output_dir / f"{args.scenario}_{args.runs}_runs.csv"
    fieldnames = sorted({key for row in records for key in row})
    with csv_path.open("w", newline="", encoding="utf-8") as output:
        writer = csv.DictWriter(output, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(records)

    accepted_count = sum(bool(row.get("accepted")) for row in records)
    finite_count = sum(bool(row.get("finite")) for row in records)
    safe_count = sum(bool(row.get("safe")) for row in records)

    numeric = lambda key: [float(row[key]) for row in records if key in row]
    summary = {
        "scenario": args.scenario,
        "runs": args.runs,
        "accepted": accepted_count,
        "acceptance_rate": accepted_count / args.runs,
        "finite": finite_count,
        "safe": safe_count,
        "criteria": criteria.__dict__,
        "statistics": {
            "final_abs_roll_deg_p95": percentile(
                [abs(value) for value in numeric("final_roll_deg")], 95
            ),
            "final_abs_pitch_deg_p95": percentile(
                [abs(value) for value in numeric("final_pitch_deg")], 95
            ),
            "final_abs_altitude_error_m_p95": percentile(
                [abs(value) for value in numeric("final_altitude_error_m")], 95
            ),
            "attitude_rms_deg_p95": percentile(numeric("attitude_rms_deg"), 95),
            "peak_roll_deg_max": max(numeric("max_abs_roll_deg"), default=float("nan")),
            "peak_pitch_deg_max": max(numeric("max_abs_pitch_deg"), default=float("nan")),
        },
        "results_csv": csv_path.name,
    }

    summary_path = args.output_dir / f"{args.scenario}_{args.runs}_summary.json"
    summary_path.write_text(json.dumps(summary, indent=2), encoding="utf-8")

    print(json.dumps(summary, indent=2))
    return 0 if accepted_count == args.runs else 3


if __name__ == "__main__":
    raise SystemExit(main())
