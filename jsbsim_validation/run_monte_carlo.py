#!/usr/bin/env python3
"""Parallel Monte Carlo validation using the official JSBSim plant.

The subprocess runner links the exact AYEX FlightOS C++ core through its C ABI.
Plant parameters, actuator dynamics, sensor residuals, wind, initial attitude, and
fault severity are randomized inside the C++ JSBSim runner for each seed.
"""
from __future__ import annotations

import argparse
import csv
from concurrent.futures import ThreadPoolExecutor, as_completed
import json
import math
import os
from pathlib import Path
import subprocess
import tempfile
from typing import Any

try:
    import numpy as np
except ImportError:  # pragma: no cover - fallback keeps the release script portable.
    np = None

SCENARIOS = ("nominal", "crosswind", "combined", "airspeed_loss", "high_speed_abort")


def percentile(values: list[float], q: float) -> float:
    clean = sorted(v for v in values if math.isfinite(v))
    if not clean:
        return math.nan
    if np is not None:
        return float(np.percentile(clean, q))
    position = (len(clean) - 1) * q / 100.0
    lo = int(math.floor(position))
    hi = int(math.ceil(position))
    if lo == hi:
        return float(clean[lo])
    fraction = position - lo
    return float(clean[lo] * (1.0 - fraction) + clean[hi] * fraction)


def _run(job: tuple[str, str, str, str, int, float, float]) -> dict[str, Any]:
    runner, models, library_dir, scenario, seed, duration, timeout_s = job
    env = os.environ.copy()
    existing = env.get("LD_LIBRARY_PATH", "")
    env["LD_LIBRARY_PATH"] = library_dir + ((":" + existing) if existing else "")

    try:
        with tempfile.TemporaryDirectory(prefix=f"ayex_jsbsim_{scenario}_{seed}_") as temp_dir:
            temp = Path(temp_dir)
            json_path = temp / "summary.json"
            command = [
                runner,
                "--models", models,
                "--scenario", scenario,
                "--seed", str(seed),
                "--duration", str(duration),
                "--json", str(json_path),
                "--randomize",
            ]
            completed = subprocess.run(
                command,
                # The runner writes authoritative results to JSON. JSBSim
                # can emit a large model banner on stdout, so discard it to avoid
                # buffering hundreds of megabytes during Monte Carlo batches.
                stdout=subprocess.DEVNULL,
                stderr=subprocess.PIPE,
                text=True,
                env=env,
                timeout=timeout_s,
                check=False,
            )
            if not json_path.exists():
                raise RuntimeError(
                    "runner did not create summary JSON; "
                    f"rc={completed.returncode}; stderr={completed.stderr[-800:]}"
                )
            summary = json.loads(json_path.read_text(encoding="utf-8"))
    except subprocess.TimeoutExpired as exc:
        return _failed_row(
            scenario, seed, "RUNNER_TIMEOUT", -2,
            f"TimeoutExpired after {exc.timeout}s",
        )
    except Exception as exc:
        return _failed_row(
            scenario, seed, "RUNNER_JSON_ERROR", -1,
            f"{type(exc).__name__}: {exc}",
        )

    final = summary.get("final", {})
    randomization = summary.get("randomization", summary.get("parameters", {}))
    row = {
        "scenario": scenario,
        "seed": seed,
        "accepted": bool(summary.get("accepted", False)) and completed.returncode == 0,
        "finite": bool(summary.get("finite", False)),
        "envelope": bool(summary.get("envelope", False)),
        "mission_complete": bool(summary.get("mission_complete", False)),
        "aborted": bool(summary.get("aborted", False)),
        "abort_reason": str(summary.get("abort_reason", "UNKNOWN")),
        "stable_final": bool(summary.get("stable_final", False)),
        "min_altitude_m": float(summary.get("min_altitude_m", math.nan)),
        "max_altitude_m": float(summary.get("max_altitude_m", math.nan)),
        "max_abs_roll_deg": float(summary.get("max_abs_roll_deg", math.inf)),
        "max_abs_pitch_deg": float(summary.get("max_abs_pitch_deg", math.inf)),
        "max_airspeed_m_s": float(summary.get("max_airspeed_m_s", math.inf)),
        "max_ground_speed_m_s": float(summary.get("max_ground_speed_m_s", math.inf)),
        "final_ground_speed_m_s": float(final.get("ground_speed_m_s", math.inf)),
        "final_abs_roll_deg": abs(float(final.get("truth_roll_deg", final.get("roll_deg", math.inf)))),
        "final_abs_pitch_deg": abs(float(final.get("truth_pitch_deg", final.get("pitch_deg", math.inf)))),
        "final_altitude_m": float(final.get("altitude_m", math.nan)),
        "fixed_wing_entry_time_s": _optional_time(summary.get("fixed_wing_entry_time_s")),
        "hover_return_time_s": _optional_time(summary.get("hover_return_time_s")),
        "returncode": completed.returncode,
        "numerical_failure": str(summary.get("numerical_failure", "")) or completed.stderr[-500:],
        "parameters_json": json.dumps(randomization, sort_keys=True),
    }
    return row


def _optional_time(value: Any) -> float:
    return -1.0 if value is None else float(value)


def _failed_row(
    scenario: str,
    seed: int,
    reason: str,
    returncode: int,
    detail: str,
) -> dict[str, Any]:
    return {
        "scenario": scenario,
        "seed": seed,
        "accepted": False,
        "finite": False,
        "envelope": False,
        "mission_complete": False,
        "aborted": False,
        "abort_reason": reason,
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
        "fixed_wing_entry_time_s": -1.0,
        "hover_return_time_s": -1.0,
        "returncode": returncode,
        "numerical_failure": detail,
        "parameters_json": "{}",
    }


def json_number(value: float) -> float | None:
    return float(value) if math.isfinite(value) else None


def aggregate(rows: list[dict[str, Any]], scenario: str) -> dict[str, Any]:
    subset = sorted((r for r in rows if r["scenario"] == scenario), key=lambda r: r["seed"])
    count = len(subset)
    passed = sum(bool(r["accepted"]) for r in subset)
    accepted_rows = [r for r in subset if r["accepted"]]
    return {
        "scenario": scenario,
        "count": count,
        "passed": passed,
        "pass_rate": passed / count if count else 0.0,
        "finite": sum(bool(r["finite"]) for r in subset),
        "envelope": sum(bool(r["envelope"]) for r in subset),
        "stable_final": sum(bool(r["stable_final"]) for r in subset),
        "min_altitude_m_p01": json_number(percentile([r["min_altitude_m"] for r in accepted_rows], 1)),
        "min_altitude_m_min": json_number(min((r["min_altitude_m"] for r in accepted_rows), default=math.nan)),
        "max_abs_roll_deg_p95": json_number(percentile([r["max_abs_roll_deg"] for r in accepted_rows], 95)),
        "max_abs_roll_deg_p99": json_number(percentile([r["max_abs_roll_deg"] for r in accepted_rows], 99)),
        "max_abs_roll_deg_max": json_number(max((r["max_abs_roll_deg"] for r in accepted_rows), default=math.nan)),
        "max_abs_pitch_deg_p95": json_number(percentile([r["max_abs_pitch_deg"] for r in accepted_rows], 95)),
        "max_abs_pitch_deg_p99": json_number(percentile([r["max_abs_pitch_deg"] for r in accepted_rows], 99)),
        "max_abs_pitch_deg_max": json_number(max((r["max_abs_pitch_deg"] for r in accepted_rows), default=math.nan)),
        "final_ground_speed_m_s_p95": json_number(percentile([r["final_ground_speed_m_s"] for r in accepted_rows], 95)),
        "final_ground_speed_m_s_p99": json_number(percentile([r["final_ground_speed_m_s"] for r in accepted_rows], 99)),
        "fixed_wing_entry_time_s_p95": json_number(percentile(
            [r["fixed_wing_entry_time_s"] for r in accepted_rows if r["fixed_wing_entry_time_s"] >= 0], 95)),
        "hover_return_time_s_p95": json_number(percentile(
            [r["hover_return_time_s"] for r in accepted_rows if r["hover_return_time_s"] >= 0], 95)),
        "failed_seeds": [int(r["seed"]) for r in subset if not r["accepted"]],
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--runner", type=Path, required=True)
    parser.add_argument("--models", type=Path, required=True)
    parser.add_argument("--library-dir", type=Path, required=True)
    parser.add_argument("--count-per-scenario", type=int, default=100)
    parser.add_argument("--seed-base", type=int, default=530000)
    parser.add_argument("--workers", type=int, default=max(1, min(12, os.cpu_count() or 1)))
    parser.add_argument("--duration", type=float, default=38.0)
    parser.add_argument("--runner-timeout", type=float, default=20.0,
                        help="wall-clock timeout in seconds for each JSBSim subprocess")
    parser.add_argument("--scenarios", nargs="+", choices=SCENARIOS, default=list(SCENARIOS))
    parser.add_argument("--runs-csv", type=Path, required=True)
    parser.add_argument("--summary-json", type=Path, required=True)
    args = parser.parse_args()
    for required in (args.runner, args.models, args.library_dir):
        if not required.exists():
            parser.error(f"required path does not exist: {required}")
    if args.count_per_scenario <= 0:
        parser.error("--count-per-scenario must be positive")
    if args.runner_timeout <= 0.0:
        parser.error("--runner-timeout must be positive")

    jobs: list[tuple[str, str, str, str, int, float, float]] = []
    for scenario_index, scenario in enumerate(args.scenarios):
        base = args.seed_base + scenario_index * 100000
        for index in range(args.count_per_scenario):
            jobs.append((
                str(args.runner.resolve()), str(args.models.resolve()),
                str(args.library_dir.resolve()), scenario, base + index, args.duration,
                args.runner_timeout,
            ))

    rows: list[dict[str, Any]] = []
    with ThreadPoolExecutor(max_workers=max(1, args.workers)) as executor:
        futures = {executor.submit(_run, job): job for job in jobs}
        for future in as_completed(futures):
            job = futures[future]
            try:
                rows.append(future.result())
            except Exception as exc:
                _, _, _, scenario, seed, _, _ = job
                rows.append(_failed_row(
                    scenario,
                    seed,
                    "WORKER_EXCEPTION",
                    -1,
                    f"{type(exc).__name__}: {exc}",
                ))

    rows.sort(key=lambda r: (args.scenarios.index(r["scenario"]), int(r["seed"])))
    args.runs_csv.parent.mkdir(parents=True, exist_ok=True)
    with args.runs_csv.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)

    scenario_summaries = [aggregate(rows, scenario) for scenario in args.scenarios]
    total = len(rows)
    total_passed = sum(bool(r["accepted"]) for r in rows)
    summary = {
        "plant": "official_jsbsim_1.3.2.dev1_build_1926",
        "controller": "exact_cpp_flightos_via_c_abi",
        "randomized": True,
        "count_per_scenario": args.count_per_scenario,
        "total_count": total,
        "total_passed": total_passed,
        "total_pass_rate": total_passed / total if total else 0.0,
        "workers": args.workers,
        "duration_s": args.duration,
        "runner_timeout_s": args.runner_timeout,
        "scenarios": scenario_summaries,
    }
    args.summary_json.parent.mkdir(parents=True, exist_ok=True)
    args.summary_json.write_text(json.dumps(summary, indent=2, allow_nan=False), encoding="utf-8")
    print(json.dumps(summary, indent=2, allow_nan=False))
    return 0 if total_passed == total else 2


if __name__ == "__main__":
    raise SystemExit(main())
