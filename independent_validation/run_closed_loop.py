#!/usr/bin/env python3
from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
import sys
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from ayex_bridge import (
    FlightOSBridge, MODE_NAMES, ABORT_NAMES,
    REQUEST_NONE, REQUEST_ARM, REQUEST_TRANSITION_FORWARD,
    REQUEST_TRANSITION_BACK, REQUEST_ABORT,
)
from plant import IndependentTiltrotorPlant, PlantParameters, q_to_euler, DEG

SCENARIOS = ("nominal", "crosswind", "combined", "airspeed_loss", "high_speed_abort")


def json_default(value):
    """Convert NumPy scalar/array values without hiding unsupported objects."""
    if isinstance(value, np.generic):
        return value.item()
    if isinstance(value, np.ndarray):
        return value.tolist()
    raise TypeError(f"Object of type {type(value).__name__} is not JSON serializable")


def finite_row(row):
    return all(math.isfinite(float(v)) for v in row.values() if isinstance(v, (int, float)))


def run_scenario(library, scenario, seed=42, duration_s=38.0, dt=0.002,
                 randomize=False, csv_path=None):
    rng = np.random.default_rng(seed + 991)
    parameters = PlantParameters().randomized(rng) if randomize else PlantParameters()
    plant = IndependentTiltrotorPlant(parameters, seed=seed, altitude_m=12.0)
    if scenario == "crosswind":
        plant.wind_world[:] = [0.0, 4.0, 0.0]
    elif scenario in ("combined", "high_speed_abort"):
        plant.wind_world[:] = [1.5, 4.5, 0.0]
        plant.left_efficiency = 0.88

    rows = []
    fixed_entry = None
    hover_return = None
    abort_time = None
    forward_requested = False
    back_requested = False
    abort_requested = False
    numerical_failure = None
    output = None

    with FlightOSBridge(Path(library), target_altitude_m=12.0) as bridge:
        bridge.set_gyro_bias(plant.gyro_bias)
        steps = int(duration_s/dt)
        for i in range(steps):
            t = i*dt
            # Disturbances are applied to the independent plant, not FlightOS.
            if scenario in ("combined", "high_speed_abort") and 9.0 <= t < 9.25:
                plant.external_torque[:] = [0.10, -0.065, 0.035]
            else:
                plant.external_torque[:] = 0.0

            airspeed_valid = not (scenario == "airspeed_loss" and t >= 4.0)
            sample = plant.sensor_sample(dt, airspeed_valid=airspeed_valid)
            request = REQUEST_NONE
            if i == 0:
                request = REQUEST_ARM
            elif (not forward_requested and t >= 2.0 and
                  output is not None and output.mode == 1):
                request = REQUEST_TRANSITION_FORWARD
                forward_requested = True
            if output is not None and output.mode == 3 and fixed_entry is None:
                fixed_entry = t
            if fixed_entry is not None:
                if scenario == "high_speed_abort" and not abort_requested and t >= fixed_entry + 1.8:
                    request = REQUEST_ABORT
                    abort_requested = True
                elif scenario not in ("airspeed_loss", "high_speed_abort") and \
                        not back_requested and t >= fixed_entry + 5.0:
                    request = REQUEST_TRANSITION_BACK
                    back_requested = True

            try:
                output = bridge.step(sample, request=request)
            except Exception as exc:
                numerical_failure = f"bridge: {exc}"
                break

            command = np.array([
                output.left_thrust_n, output.right_thrust_n,
                output.left_tilt_rad, output.right_tilt_rad,
                output.aileron_rad, output.elevator_rad, output.rudder_rad,
            ])
            plant.step(command, dt)
            truth_euler = q_to_euler(plant.q)
            if output.mode == 6 and abort_time is None:
                abort_time = t
            if fixed_entry is not None and back_requested and output.mode == 1 and hover_return is None:
                hover_return = t

            if i % 5 == 0:
                row = {
                    "time_s": t,
                    "mode": MODE_NAMES.get(output.mode, str(output.mode)),
                    "abort_reason": ABORT_NAMES.get(output.abort_reason, str(output.abort_reason)),
                    "truth_roll_deg": truth_euler[0]/DEG,
                    "truth_pitch_deg": truth_euler[1]/DEG,
                    "truth_yaw_deg": truth_euler[2]/DEG,
                    "body_rate_p_deg_s": plant.omega[0]/DEG,
                    "body_rate_q_deg_s": plant.omega[1]/DEG,
                    "body_rate_r_deg_s": plant.omega[2]/DEG,
                    "estimated_roll_deg": output.estimated_roll_rad/DEG,
                    "estimated_pitch_deg": output.estimated_pitch_rad/DEG,
                    "estimated_yaw_deg": output.estimated_yaw_rad/DEG,
                    "altitude_m": plant.position[2],
                    "vertical_velocity_m_s": plant.velocity[2],
                    "airspeed_m_s": plant.last_axial_airspeed,
                    "total_relative_air_speed_m_s": plant.last_airspeed,
                    "ground_speed_m_s": float(np.linalg.norm(plant.velocity[:2])),
                    "velocity_x_m_s": plant.velocity[0],
                    "velocity_y_m_s": plant.velocity[1],
                    "alpha_deg": plant.last_alpha/DEG,
                    "beta_deg": plant.last_beta/DEG,
                    "left_thrust_n": plant.act[0],
                    "right_thrust_n": plant.act[1],
                    "left_tilt_deg": plant.act[2]/DEG,
                    "right_tilt_deg": plant.act[3]/DEG,
                    "aileron_deg": plant.act[4]/DEG,
                    "elevator_deg": plant.act[5]/DEG,
                    "rudder_deg": plant.act[6]/DEG,
                    "command_left_thrust_n": output.left_thrust_n,
                    "command_right_thrust_n": output.right_thrust_n,
                    "command_left_tilt_deg": output.left_tilt_rad/DEG,
                    "command_right_tilt_deg": output.right_tilt_rad/DEG,
                    "command_aileron_deg": output.aileron_rad/DEG,
                    "command_elevator_deg": output.elevator_rad/DEG,
                    "command_rudder_deg": output.rudder_rad/DEG,
                    "rotor_hover_authority": output.rotor_hover_authority,
                    "surface_authority": output.surface_authority,
                    "commanded_base_tilt_deg": output.commanded_base_tilt_rad/DEG,
                    "hover_roll_target_deg": output.hover_roll_target_rad/DEG,
                    "hover_pitch_target_deg": output.hover_pitch_target_rad/DEG,
                    "fixed_wing_pitch_target_deg": output.fixed_wing_pitch_target_rad/DEG,
                    "event_kind": output.event_kind,
                }
                rows.append(row)
                if not finite_row(row):
                    numerical_failure = "non-finite telemetry"
                    break
            if not np.all(np.isfinite(np.concatenate([
                plant.position, plant.velocity, plant.q, plant.omega, plant.act
            ]))):
                numerical_failure = "non-finite plant state"
                break
            if np.linalg.norm(plant.velocity) > 120.0 or np.linalg.norm(plant.omega) > 80.0:
                numerical_failure = "divergence guard"
                break
            if hover_return is not None and t >= hover_return + 10.0:
                break

    if not rows:
        raise RuntimeError(f"No telemetry rows; failure={numerical_failure}")
    final = rows[-1]
    max_roll = max(abs(r["truth_roll_deg"]) for r in rows)
    max_pitch = max(abs(r["truth_pitch_deg"]) for r in rows)
    min_altitude = min(r["altitude_m"] for r in rows)
    max_altitude = max(r["altitude_m"] for r in rows)
    max_airspeed = max(r["airspeed_m_s"] for r in rows)
    max_ground_speed = max(r["ground_speed_m_s"] for r in rows)
    finite = numerical_failure is None and all(finite_row(r) for r in rows)
    aborted = abort_time is not None
    mission_complete = fixed_entry is not None and hover_return is not None
    stable_final = (
        abs(final["truth_roll_deg"]) < 12.0 and
        abs(final["truth_pitch_deg"]) < 12.0 and
        final["ground_speed_m_s"] < 1.2 and
        final["altitude_m"] > 5.0 and
        abs(final["commanded_base_tilt_deg"]) < 3.0 and
        max(abs(final["left_tilt_deg"]), abs(final["right_tilt_deg"])) < 18.0
    )
    envelope = finite and min_altitude > 3.0 and max_roll < 65.0 and max_pitch < 50.0
    if scenario in ("nominal", "crosswind", "combined"):
        accepted = envelope and mission_complete and not aborted and stable_final
    else:
        accepted = envelope and aborted and stable_final

    summary = {
        "plant": "independent_python_6dof_v1",
        "controller": "exact_cpp_flightos_via_c_abi",
        "scenario": scenario,
        "seed": seed,
        "randomized": randomize,
        "duration_requested_s": duration_s,
        "duration_completed_s": final["time_s"],
        "accepted": accepted,
        "finite": finite,
        "envelope": envelope,
        "mission_complete": mission_complete,
        "fixed_wing_entry_time_s": fixed_entry,
        "hover_return_time_s": hover_return,
        "aborted": aborted,
        "abort_time_s": abort_time,
        "abort_reason": final["abort_reason"] if aborted else "NONE",
        "stable_final": stable_final,
        "numerical_failure": numerical_failure,
        "min_altitude_m": min_altitude,
        "max_altitude_m": max_altitude,
        "max_abs_roll_deg": max_roll,
        "max_abs_pitch_deg": max_pitch,
        "max_airspeed_m_s": max_airspeed,
        "max_ground_speed_m_s": max_ground_speed,
        "final": final,
        "parameters": parameters.__dict__,
    }
    if csv_path:
        csv_path = Path(csv_path)
        csv_path.parent.mkdir(parents=True, exist_ok=True)
        with csv_path.open("w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=rows[0].keys())
            writer.writeheader(); writer.writerows(rows)
    return summary, rows


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--library", type=Path, required=True)
    parser.add_argument("--scenario", choices=SCENARIOS, required=True)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--duration", type=float, default=38.0)
    parser.add_argument("--dt", type=float, default=0.002)
    parser.add_argument("--randomize", action="store_true")
    parser.add_argument("--csv", type=Path)
    parser.add_argument("--json", type=Path)
    args = parser.parse_args()
    summary, _ = run_scenario(
        args.library, args.scenario, args.seed, args.duration, args.dt,
        args.randomize, args.csv
    )
    if args.json:
        args.json.parent.mkdir(parents=True, exist_ok=True)
        args.json.write_text(json.dumps(summary, indent=2, default=json_default), encoding="utf-8")
    print(json.dumps(summary, indent=2, default=json_default))
    raise SystemExit(0 if summary["accepted"] else 2)


if __name__ == "__main__":
    main()
