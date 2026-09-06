#!/usr/bin/env python3
"""Stream AYEX telemetry into Gazebo Harmonic without changing FlightOS."""

from __future__ import annotations

import argparse
import math
import os
import subprocess
import sys
import time
from pathlib import Path
from typing import Mapping

from telemetry_to_flightgear import ALIASES, Telemetry, csv_rows, demo_rows


# Gazebo Transport can otherwise select an inactive macOS bridge interface.
os.environ.setdefault("GZ_IP", "127.0.0.1")


def run_quiet(command: list[str]) -> bool:
    return subprocess.run(
        command,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        check=False,
    ).returncode == 0


def publish_actuators(t: Telemetry) -> bool:
    positions = [
        math.radians(t.tilt_left_deg),
        math.radians(t.tilt_right_deg),
        t.aileron * math.radians(22),
        -t.aileron * math.radians(22),
        -t.elevator * math.radians(24),
        t.rudder * math.radians(25),
    ]
    velocities = [t.motor_left * 750.0, -t.motor_right * 750.0]
    payload = " ".join(f"position: {value:.8f}" for value in positions)
    payload += " " + " ".join(f"velocity: {value:.8f}" for value in velocities)
    return run_quiet([
        "gz", "topic", "-t", "/model/ayex_tilt/actuators",
        "-m", "gz.msgs.Actuators", "-p", payload,
    ])


def quaternion(roll: float, pitch: float, yaw: float) -> tuple[float, float, float, float]:
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def set_pose(t: Telemetry, home_lat: float, home_lon: float) -> bool:
    north = math.radians(t.lat_deg - home_lat) * 6_378_137.0
    east = math.radians(t.lon_deg - home_lon) * 6_378_137.0 * math.cos(math.radians(home_lat))
    qx, qy, qz, qw = quaternion(
        math.radians(t.roll_deg), math.radians(t.pitch_deg), math.radians(t.yaw_deg)
    )
    request = (
        f'name: "ayex_tilt", position: {{x: {north:.5f}, y: {east:.5f}, z: {max(0.15, t.agl_m):.5f}}}, '
        f'orientation: {{x: {qx:.8f}, y: {qy:.8f}, z: {qz:.8f}, w: {qw:.8f}}}'
    )
    return run_quiet([
        "gz", "service", "-s", "/world/ayex_visual/set_pose",
        "--reqtype", "gz.msgs.Pose", "--reptype", "gz.msgs.Boolean",
        "--timeout", "250", "--req", request,
    ])


class GazeboClient:
    """In-process Gazebo Transport client supplied by the Harmonic package."""

    def __init__(self) -> None:
        from gz.msgs10.actuators_pb2 import Actuators
        from gz.msgs10.boolean_pb2 import Boolean
        from gz.msgs10.pose_pb2 import Pose
        from gz.transport13 import Node

        self.Actuators = Actuators
        self.Boolean = Boolean
        self.Pose = Pose
        self.node = Node()
        self.publisher = self.node.advertise("/model/ayex_tilt/actuators", Actuators)
        time.sleep(0.1)

    def send(self, t: Telemetry, home_lat: float, home_lon: float) -> bool:
        actuators = self.Actuators()
        actuators.position.extend([
            math.radians(t.tilt_left_deg),
            math.radians(t.tilt_right_deg),
            t.aileron * math.radians(22),
            -t.aileron * math.radians(22),
            -t.elevator * math.radians(24),
            t.rudder * math.radians(25),
        ])
        actuators.velocity.extend([t.motor_left * 750.0, -t.motor_right * 750.0])
        published = self.publisher.publish(actuators)

        north = math.radians(t.lat_deg - home_lat) * 6_378_137.0
        east = math.radians(t.lon_deg - home_lon) * 6_378_137.0 * math.cos(math.radians(home_lat))
        qx, qy, qz, qw = quaternion(
            math.radians(t.roll_deg), math.radians(t.pitch_deg), math.radians(t.yaw_deg)
        )
        pose = self.Pose()
        pose.name = "ayex_tilt"
        pose.position.x, pose.position.y, pose.position.z = north, east, max(0.15, t.agl_m)
        pose.orientation.x, pose.orientation.y = qx, qy
        pose.orientation.z, pose.orientation.w = qz, qw
        requested, response = self.node.request(
            "/world/ayex_visual/set_pose/blocking", pose, self.Pose, self.Boolean, 250
        )
        return bool(published and requested and response.data)


def has_position(row: Mapping[str, str | float]) -> bool:
    return any(
        name in row
        for key in ("lat_deg", "lon_deg", "north_m", "east_m")
        for name in ALIASES[key]
    )


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--demo", action="store_true")
    source.add_argument("--csv", type=Path)
    parser.add_argument("--follow", action="store_true")
    parser.add_argument("--speed", type=float, default=1.0)
    parser.add_argument("--rate-hz", type=float, default=10.0, help="Gazebo presentation update rate")
    parser.add_argument("--home-lat", type=float, default=63.985041)
    parser.add_argument("--home-lon", type=float, default=-22.623690)
    args = parser.parse_args()
    if args.speed <= 0 or args.rate_hz <= 0:
        raise SystemExit("--speed and --rate-hz must be positive")
    if not run_quiet(["gz", "sim", "--versions"]):
        raise SystemExit("Gazebo Harmonic was not found; run scripts/install_macos.sh --with-gazebo")
    try:
        client = GazeboClient()
    except ImportError as error:
        raise SystemExit(f"Gazebo Python transport bindings are unavailable: {error}") from error

    rows = demo_rows(rate_hz=max(10.0, args.rate_hz)) if args.demo else csv_rows(args.csv, args.follow, 5.0)
    wall_start = time.monotonic()
    first_time: float | None = None
    previous_time: float | None = None
    last_sent_time = -math.inf
    north_m = east_m = 0.0
    sent = failures = 0
    last_mode = ""

    for row in rows:
        t = Telemetry.from_row(row, args.home_lat, args.home_lon)
        if first_time is None:
            first_time = t.time_s
        if not has_position(row):
            if previous_time is not None:
                dt = max(0.0, t.time_s - previous_time)
                north_m += t.vn_m_s * dt
                east_m += t.ve_m_s * dt
            t.lat_deg = args.home_lat + math.degrees(north_m / 6_378_137.0)
            t.lon_deg = args.home_lon + math.degrees(
                east_m / (6_378_137.0 * math.cos(math.radians(args.home_lat)))
            )
        previous_time = t.time_s
        if t.time_s - last_sent_time < 1.0 / args.rate_hz and t.mode == last_mode:
            continue
        target = wall_start + (t.time_s - first_time) / args.speed
        delay = target - time.monotonic()
        if delay > 0:
            time.sleep(delay)

        failures += not client.send(t, args.home_lat, args.home_lon)
        sent += 1
        last_sent_time = t.time_s
        if t.mode != last_mode:
            print(f"{t.time_s:6.2f}s  {t.mode:24s} tilt={t.tilt_left_deg:5.1f} deg alt={t.agl_m:5.1f} m")
            last_mode = t.mode

    print(f"Sent {sent} Gazebo presentation frames; command failures: {failures}")
    return 0 if failures == 0 else 1


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        raise SystemExit(130)
