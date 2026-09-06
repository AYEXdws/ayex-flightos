#!/usr/bin/env python3
"""Parallel randomized cross-validation against the independent Python 6-DoF plant.

Each worker loads the exact C++ FlightOS shared library through the stable C ABI.
Only the plant parameters/noise seed are randomized; no C++ physics class is used.
"""
from __future__ import annotations

import argparse
import csv
from concurrent.futures import ProcessPoolExecutor, as_completed
import json
import math
import os
from pathlib import Path
import sys
from typing import Any

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from run_closed_loop import SCENARIOS, run_scenario, json_default


def _worker(args: tuple[str, str, int, float, float]) -> dict[str, Any]:
    library, scenario, seed, duration, dt = args
    summary, _ = run_scenario(
        Path(library), scenario, seed=seed, duration_s=duration,
        dt=dt, randomize=True, csv_path=None,
    )
    final = summary["final"]
    return {
        "scenario": scenario,
        "seed": seed,
        "accepted": bool(summary["accepted"]),
        "finite": bool(summary["finite"]),
        "envelope": bool(summary["envelope"]),
        "mission_complete": bool(summary["mission_complete"]),
        "aborted": bool(summary["aborted"]),
        "abort_reason": summary["abort_reason"],
        "stable_final": bool(summary["stable_final"]),
        "min_altitude_m": float(summary["min_altitude_m"]),
        "max_altitude_m": float(summary["max_altitude_m"]),
        "max_abs_roll_deg": float(summary["max_abs_roll_deg"]),
        "max_abs_pitch_deg": float(summary["max_abs_pitch_deg"]),
        "max_airspeed_m_s": float(summary["max_airspeed_m_s"]),
        "max_ground_speed_m_s": float(summary["max_ground_speed_m_s"]),
        "final_ground_speed_m_s": float(final["ground_speed_m_s"]),
        "final_abs_roll_deg": abs(float(final["truth_roll_deg"])),
        "final_abs_pitch_deg": abs(float(final["truth_pitch_deg"])),
        "final_altitude_m": float(final["altitude_m"]),
        "duration_completed_s": float(summary["duration_completed_s"]),
        "numerical_failure": summary["numerical_failure"] or "",
    }


def percentile(values: list[float], q: float) -> float:
    return float(np.percentile(np.asarray(values, dtype=float), q)) if values else 0.0


def aggregate(rows: list[dict[str, Any]], scenario: str) -> dict[str, Any]:
    subset = sorted((r for r in rows if r["scenario"] == scenario), key=lambda r: r["seed"])
    count = len(subset)
    passed = sum(bool(r["accepted"]) for r in subset)
    return {
        "scenario": scenario,
        "count": count,
        "passed": passed,
        "pass_rate": passed / count if count else 0.0,
        "finite": sum(bool(r["finite"]) for r in subset),
        "envelope": sum(bool(r["envelope"]) for r in subset),
        "stable_final": sum(bool(r["stable_final"]) for r in subset),
        "max_abs_roll_deg_p95": percentile([r["max_abs_roll_deg"] for r in subset], 95),
        "max_abs_roll_deg_p99": percentile([r["max_abs_roll_deg"] for r in subset], 99),
        "max_abs_pitch_deg_p95": percentile([r["max_abs_pitch_deg"] for r in subset], 95),
        "max_abs_pitch_deg_p99": percentile([r["max_abs_pitch_deg"] for r in subset], 99),
        "min_altitude_m_p01": percentile([r["min_altitude_m"] for r in subset], 1),
        "final_ground_speed_m_s_p95": percentile([r["final_ground_speed_m_s"] for r in subset], 95),
        "final_ground_speed_m_s_p99": percentile([r["final_ground_speed_m_s"] for r in subset], 99),
        "failed_seeds": [int(r["seed"]) for r in subset if not r["accepted"]],
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--library", type=Path, required=True)
    parser.add_argument("--count-per-scenario", type=int, default=20)
    parser.add_argument("--seed-base", type=int, default=20000)
    parser.add_argument("--workers", type=int, default=max(1, min(8, os.cpu_count() or 1)))
    parser.add_argument("--dt", type=float, default=0.002)
    parser.add_argument("--scenarios", nargs="+", choices=SCENARIOS, default=list(SCENARIOS))
    parser.add_argument("--runs-csv", type=Path, required=True)
    parser.add_argument("--summary-json", type=Path, required=True)
    args = parser.parse_args()
    if args.count_per_scenario <= 0:
        parser.error("--count-per-scenario must be positive")
    if not args.library.exists():
        parser.error(f"shared library not found: {args.library}")

    jobs: list[tuple[str, str, int, float, float]] = []
    for scenario_index, scenario in enumerate(args.scenarios):
        duration = 50.0 if scenario in ("airspeed_loss", "high_speed_abort") else 55.0
        scenario_seed_base = args.seed_base + scenario_index*100000
        for index in range(args.count_per_scenario):
            jobs.append((str(args.library.resolve()), scenario,
                         scenario_seed_base + index, duration, args.dt))

    rows: list[dict[str, Any]] = []
    with ProcessPoolExecutor(max_workers=max(1, args.workers)) as executor:
        futures = {executor.submit(_worker, job): job for job in jobs}
        for future in as_completed(futures):
            job = futures[future]
            try:
                rows.append(future.result())
            except Exception as exc:  # Preserve failures as data, not silence.
                _, scenario, seed, duration, _ = job
                rows.append({
                    "scenario": scenario,
                    "seed": seed,
                    "accepted": False,
                    "finite": False,
                    "envelope": False,
                    "mission_complete": False,
                    "aborted": False,
                    "abort_reason": "WORKER_EXCEPTION",
                    "stable_final": False,
                    "min_altitude_m": math.nan,
                    "max_altitude_m": math.nan,
                    "max_abs_roll_deg": math.inf,
                    "max_abs_pitch_deg": math.inf,
                    "max_airspeed_m_s": math.inf,
                    "max_ground_speed_m_s": math.inf,
                    "final_ground_speed_m_s": math.inf,
                    "final_abs_roll_deg": math.inf,
                    "final_abs_pitch_deg": math.inf,
                    "final_altitude_m": math.nan,
                    "duration_completed_s": 0.0,
                    "numerical_failure": str(exc),
                })

    rows.sort(key=lambda r: (args.scenarios.index(r["scenario"]), r["seed"]))
    args.runs_csv.parent.mkdir(parents=True, exist_ok=True)
    with args.runs_csv.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)

    scenario_summaries = [aggregate(rows, scenario) for scenario in args.scenarios]
    total = len(rows)
    total_passed = sum(bool(r["accepted"]) for r in rows)
    summary = {
        "plant": "independent_python_6dof_v1",
        "controller": "exact_cpp_flightos_via_c_abi",
        "randomized": True,
        "dt_s": args.dt,
        "count_per_scenario": args.count_per_scenario,
        "total_count": total,
        "total_passed": total_passed,
        "total_pass_rate": total_passed/total if total else 0.0,
        "workers": args.workers,
        "scenarios": scenario_summaries,
    }
    args.summary_json.parent.mkdir(parents=True, exist_ok=True)
    args.summary_json.write_text(
        json.dumps(summary, indent=2, default=json_default), encoding="utf-8")

    print(json.dumps(summary, indent=2, default=json_default))
    return 0 if total_passed == total else 2


if __name__ == "__main__":
    raise SystemExit(main())
