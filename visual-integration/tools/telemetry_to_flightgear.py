#!/usr/bin/env python3
"""Stream AYEX telemetry to FlightGear without touching FlightOS control code."""

from __future__ import annotations

import argparse
import csv
import gzip
import math
import socket
import struct
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, Iterator, Mapping


M_TO_FT = 3.280839895013123
MPS_TO_KT = 1.9438444924406046
FG_NET_FDM_VERSION = 24

# FlightGear net_fdm.hxx v24, network byte order, 408 bytes.
FG_NET_FDM_FORMAT = (
    "!II3d6f"          # header and position
    "11f3f2f"          # velocities, acceleration, stall
    "I4I"              # engines count and state
    + "4f" * 9         # RPM + eight engine arrays
    + "I4f"            # fuel tanks
    + "I3I3f3f3f"      # wheels
    + "Iif"            # environment
    + "10f"            # control surfaces
)


ALIASES = {
    "time_s": ("time_s", "t_s", "sim_time_s", "time"),
    "lat_deg": ("lat_deg", "latitude_deg", "latitude"),
    "lon_deg": ("lon_deg", "longitude_deg", "longitude"),
    "north_m": ("north_m", "x_north_m", "pn_m", "x_m"),
    "east_m": ("east_m", "y_east_m", "pe_m", "y_m"),
    "alt_m": ("alt_m", "altitude_m", "h_m", "z_m"),
    "agl_m": ("agl_m", "altitude_agl_m"),
    "roll_deg": ("roll_deg", "truth_roll_deg", "phi_deg", "roll"),
    "pitch_deg": ("pitch_deg", "truth_pitch_deg", "theta_deg", "pitch"),
    "yaw_deg": ("yaw_deg", "truth_yaw_deg", "heading_deg", "psi_deg", "yaw"),
    "p_deg_s": ("p_deg_s", "body_rate_p_deg_s", "roll_rate_deg_s", "p_dps"),
    "q_deg_s": ("q_deg_s", "body_rate_q_deg_s", "pitch_rate_deg_s", "q_dps"),
    "r_deg_s": ("r_deg_s", "body_rate_r_deg_s", "yaw_rate_deg_s", "r_dps"),
    "vn_m_s": ("vn_m_s", "vel_north_m_s", "vx_m_s", "velocity_x_m_s"),
    "ve_m_s": ("ve_m_s", "vel_east_m_s", "vy_m_s"),
    "vd_m_s": ("vd_m_s", "vel_down_m_s"),
    "airspeed_m_s": ("airspeed_m_s", "tas_m_s", "speed_m_s"),
    "tilt_left_deg": ("tilt_left_deg", "left_tilt_deg", "tilt_l_deg", "nacelle_left_deg"),
    "tilt_right_deg": ("tilt_right_deg", "right_tilt_deg", "tilt_r_deg", "nacelle_right_deg"),
    "motor_left": ("motor_left", "left_motor", "motor_l", "throttle_left", "left_thrust_n"),
    "motor_right": ("motor_right", "right_motor", "motor_r", "throttle_right", "right_thrust_n"),
    "aileron": ("aileron", "aileron_norm", "cmd_aileron", "aileron_deg"),
    "elevator": ("elevator", "elevator_norm", "cmd_elevator", "elevator_deg"),
    "rudder": ("rudder", "rudder_norm", "cmd_rudder", "rudder_deg"),
    "mode": ("mode", "flight_mode", "state"),
}


def _value(row: Mapping[str, str | float], key: str, default: float = 0.0) -> float:
    for name in ALIASES[key]:
        value = row.get(name)
        if value not in (None, ""):
            try:
                return float(value)
            except (TypeError, ValueError):
                continue
    return default


def _text(row: Mapping[str, str | float], key: str, default: str = "UNKNOWN") -> str:
    for name in ALIASES[key]:
        value = row.get(name)
        if value not in (None, ""):
            return str(value)
    return default


@dataclass
class Telemetry:
    time_s: float
    lat_deg: float
    lon_deg: float
    alt_m: float
    agl_m: float
    roll_deg: float
    pitch_deg: float
    yaw_deg: float
    p_deg_s: float
    q_deg_s: float
    r_deg_s: float
    vn_m_s: float
    ve_m_s: float
    vd_m_s: float
    airspeed_m_s: float
    tilt_left_deg: float
    tilt_right_deg: float
    motor_left: float
    motor_right: float
    aileron: float
    elevator: float
    rudder: float
    mode: str

    @classmethod
    def from_row(cls, row: Mapping[str, str | float], home_lat: float, home_lon: float) -> "Telemetry":
        north_m = _value(row, "north_m")
        east_m = _value(row, "east_m")
        lat = _value(row, "lat_deg", home_lat)
        lon = _value(row, "lon_deg", home_lon)
        if not any(name in row for name in ALIASES["lat_deg"]):
            lat = home_lat + math.degrees(north_m / 6_378_137.0)
        if not any(name in row for name in ALIASES["lon_deg"]):
            lon = home_lon + math.degrees(east_m / (6_378_137.0 * math.cos(math.radians(home_lat))))
        alt = _value(row, "alt_m")
        agl = _value(row, "agl_m", max(0.0, alt))
        ve = _value(row, "ve_m_s")
        vd = _value(row, "vd_m_s")
        if "velocity_y_m_s" in row and not any(name in row for name in ALIASES["ve_m_s"]):
            ve = -float(row["velocity_y_m_s"])
        if "vertical_velocity_m_s" in row and not any(name in row for name in ALIASES["vd_m_s"]):
            vd = -float(row["vertical_velocity_m_s"])
        motor_left = _value(row, "motor_left")
        motor_right = _value(row, "motor_right")
        if "left_thrust_n" in row:
            motor_left /= 14.0
        if "right_thrust_n" in row:
            motor_right /= 14.0
        aileron = _value(row, "aileron")
        elevator = _value(row, "elevator")
        rudder = _value(row, "rudder")
        if "aileron_deg" in row:
            aileron /= 24.0
        if "elevator_deg" in row:
            elevator /= 22.0
        if "rudder_deg" in row:
            rudder /= 24.0
        return cls(
            _value(row, "time_s"), lat, lon, alt, agl,
            _value(row, "roll_deg"), _value(row, "pitch_deg"), _value(row, "yaw_deg"),
            _value(row, "p_deg_s"), _value(row, "q_deg_s"), _value(row, "r_deg_s"),
            _value(row, "vn_m_s"), ve, vd,
            _value(row, "airspeed_m_s"),
            _value(row, "tilt_left_deg"), _value(row, "tilt_right_deg"),
            motor_left, motor_right,
            aileron, elevator, rudder,
            _text(row, "mode"),
        )


def _clamp(value: float, low: float, high: float) -> float:
    return min(high, max(low, value))


def pack_fdm(t: Telemetry) -> bytes:
    rpm_l = _clamp(t.motor_left, 0.0, 1.0) * 7200.0
    rpm_r = _clamp(t.motor_right, 0.0, 1.0) * 7200.0
    engine_states = [2 if rpm_l > 1 else 0, 2 if rpm_r > 1 else 0, 0, 0]
    rpm = [rpm_l, rpm_r, 0.0, 0.0]
    zeros4 = [0.0] * 4
    args: list[float | int] = [
        FG_NET_FDM_VERSION, 0,
        math.radians(t.lon_deg), math.radians(t.lat_deg), t.alt_m,
        t.agl_m, math.radians(t.roll_deg), math.radians(t.pitch_deg), math.radians(t.yaw_deg), 0.0, 0.0,
        math.radians(t.p_deg_s), math.radians(t.q_deg_s), math.radians(t.r_deg_s),
        t.airspeed_m_s * MPS_TO_KT, -t.vd_m_s * M_TO_FT,
        t.vn_m_s * M_TO_FT, t.ve_m_s * M_TO_FT, t.vd_m_s * M_TO_FT,
        t.airspeed_m_s * M_TO_FT, 0.0, 0.0,
        0.0, 0.0, 0.0,
        0.0, 0.0,
        2, *engine_states, *rpm,
    ]
    for _ in range(8):
        args.extend(zeros4)
    args.extend([
        0, *zeros4,
        3, 0, 0, 0,
        1.0, 1.0, 1.0,
        0.0, 0.0, 0.0,
        0.0, 0.0, 0.0,
        int(time.time()), 0, 30_000.0,
        t.elevator, 0.0, 0.0, 0.0,
        t.aileron, -t.aileron, t.rudder, 0.0, 0.0, 0.0,
    ])
    packet = struct.pack(FG_NET_FDM_FORMAT, *args)
    if len(packet) != 408:
        raise AssertionError(f"FGNetFDM packet size is {len(packet)}, expected 408")
    return packet


class PropertyClient:
    def __init__(self, host: str, port: int, view_number: int = 2):
        self.host = host
        self.port = port
        self.view_number = view_number
        self.sock: socket.socket | None = None
        self.next_retry = 0.0

    def _connect(self) -> None:
        if self.sock or time.monotonic() < self.next_retry:
            return
        try:
            sock = socket.create_connection((self.host, self.port), timeout=0.2)
            sock.settimeout(0.2)
            self.sock = sock
            # Start outside the intentionally cockpit-less lightweight model.
            camera = f"set /sim/current-view/view-number {self.view_number}\r\n".encode()
            if self.view_number == 2:
                camera += (
                    b"set /sim/current-view/x-offset-m 2\r\n"
                    b"set /sim/current-view/y-offset-m 1.8\r\n"
                    b"set /sim/current-view/z-offset-m -5.5\r\n"
                )
            self.sock.sendall(camera)
        except OSError:
            self.next_retry = time.monotonic() + 1.0

    def send(self, t: Telemetry) -> None:
        self._connect()
        if not self.sock:
            return
        props = {
            "/ayex/visual/tilt-left-deg": t.tilt_left_deg,
            "/ayex/visual/tilt-right-deg": t.tilt_right_deg,
            "/ayex/visual/prop-left-rpm": _clamp(t.motor_left, 0, 1) * 7200,
            "/ayex/visual/prop-right-rpm": _clamp(t.motor_right, 0, 1) * 7200,
            "/ayex/visual/aileron-left-norm": t.aileron,
            "/ayex/visual/aileron-right-norm": -t.aileron,
            "/ayex/visual/elevator-norm": t.elevator,
            "/ayex/visual/rudder-norm": t.rudder,
            "/ayex/visual/mode": t.mode,
        }
        payload = "".join(f"set {key} {value}\r\n" for key, value in props.items()).encode()
        try:
            self.sock.sendall(payload)
        except OSError:
            try:
                self.sock.close()
            except OSError:
                pass
            self.sock = None


def _smoothstep(x: float) -> float:
    x = _clamp(x, 0.0, 1.0)
    return x * x * (3.0 - 2.0 * x)


def demo_rows(rate_hz: float = 60.0) -> Iterator[dict[str, float | str]]:
    """Kinematic smoke source; never presented as FlightOS validation evidence."""
    dt = 1.0 / rate_hz
    t = 0.0
    north = east = heading = 0.0
    while t <= 48.0:
        if t < 6.0:
            phase = _smoothstep(t / 6.0)
            mode, alt, speed, tilt = "TAKEOFF", 12.0 * phase, 0.0, 0.0
            roll, pitch, motor = 0.0, 0.0, 0.58
        elif t < 16.0:
            phase = _smoothstep((t - 6.0) / 10.0)
            mode, alt, speed, tilt = "TRANSITION_FORWARD", 12.0 + 1.0 * math.sin(phase * math.pi), 17.0 * phase, 90.0 * phase
            roll, pitch, motor = 2.0 * math.sin(t), 7.0 * math.sin(phase * math.pi), 0.62
        elif t < 30.0:
            phase = (t - 16.0) / 14.0
            mode, alt, speed, tilt = "FIXED_WING/CRUISE", 12.0 + 1.5 * math.sin(phase * math.pi), 17.0, 90.0
            roll, pitch, motor = 16.0 * math.sin(phase * math.pi), 1.5, 0.56
            heading += 1.4 * dt
        elif t < 40.0:
            phase = _smoothstep((t - 30.0) / 10.0)
            mode, alt, speed, tilt = "TRANSITION_BACK", 12.0, 17.0 * (1.0 - phase), 90.0 * (1.0 - phase)
            roll, pitch, motor = 4.0 * (1.0 - phase), -5.0 * math.sin(phase * math.pi), 0.61
        else:
            phase = _smoothstep((t - 40.0) / 8.0)
            mode, alt, speed, tilt = "HOVER/LAND", 12.0 * (1.0 - phase), 0.0, 0.0
            roll, pitch, motor = 0.0, 0.0, 0.56 * (1.0 - phase)
        heading_rad = math.radians(heading)
        vn = speed * math.cos(heading_rad)
        ve = speed * math.sin(heading_rad)
        north += vn * dt
        east += ve * dt
        aileron = _clamp(-roll / 25.0, -1.0, 1.0)
        yield {
            "time_s": t, "north_m": north, "east_m": east, "alt_m": alt, "agl_m": alt,
            "roll_deg": roll, "pitch_deg": pitch, "yaw_deg": heading,
            "vn_m_s": vn, "ve_m_s": ve, "vd_m_s": 0.0, "airspeed_m_s": speed,
            "tilt_left_deg": tilt, "tilt_right_deg": tilt,
            "motor_left": motor + aileron * 0.04, "motor_right": motor - aileron * 0.04,
            "aileron": aileron, "elevator": _clamp(-pitch / 20.0, -1, 1), "rudder": 0.08 * math.sin(t),
            "mode": mode,
        }
        t += dt


def csv_rows(path: Path, follow: bool, idle_timeout: float) -> Iterator[dict[str, str]]:
    started = time.monotonic()
    while not path.exists():
        if not follow or time.monotonic() - started > idle_timeout:
            raise FileNotFoundError(path)
        time.sleep(0.05)
    if path.suffix == ".gz":
        if follow:
            raise ValueError("--follow is not supported for a compressed CSV")
        handle_context = gzip.open(path, mode="rt", newline="", encoding="utf-8")
    else:
        handle_context = path.open(newline="", encoding="utf-8")
    with handle_context as handle:
        header = handle.readline()
        while not header:
            if not follow or time.monotonic() - started > idle_timeout:
                return
            time.sleep(0.05)
            header = handle.readline()
        names = next(csv.reader([header]))
        last_data = time.monotonic()
        while True:
            line = handle.readline()
            if line:
                last_data = time.monotonic()
                values = next(csv.reader([line]))
                if len(values) == len(names):
                    yield dict(zip(names, values))
            elif not follow or time.monotonic() - last_data > idle_timeout:
                return
            else:
                time.sleep(0.01)


def stream(rows: Iterable[Mapping[str, str | float]], args: argparse.Namespace) -> int:
    udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    view_number = {"chase": 2, "tower": 3, "flyby": 6}[args.view]
    props = PropertyClient(args.host, args.property_port, view_number)
    first_sim_time: float | None = None
    wall_start = time.monotonic()
    count = 0
    last_mode = ""
    integrated_north_m = integrated_east_m = 0.0
    previous_time_s: float | None = None
    for row in rows:
        t = Telemetry.from_row(row, args.home_lat, args.home_lon)
        # FlightOS v0.5.3 reports height above the local reference plane.
        # FGNetFDM expects geodetic elevation above sea level.
        t.alt_m += args.home_elevation_m
        has_position = any(
            name in row
            for key in ("lat_deg", "lon_deg", "north_m", "east_m")
            for name in ALIASES[key]
        )
        if not has_position:
            if previous_time_s is not None:
                dt = max(0.0, t.time_s - previous_time_s)
                integrated_north_m += t.vn_m_s * dt
                integrated_east_m += t.ve_m_s * dt
            t.lat_deg = args.home_lat + math.degrees(integrated_north_m / 6_378_137.0)
            t.lon_deg = args.home_lon + math.degrees(
                integrated_east_m / (6_378_137.0 * math.cos(math.radians(args.home_lat)))
            )
        previous_time_s = t.time_s
        if first_sim_time is None:
            first_sim_time = t.time_s
        if not args.no_realtime:
            target = wall_start + (t.time_s - first_sim_time) / args.speed
            delay = target - time.monotonic()
            if delay > 0:
                time.sleep(delay)
        udp.sendto(pack_fdm(t), (args.host, args.fdm_port))
        props.send(t)
        count += 1
        if t.mode != last_mode:
            print(f"{t.time_s:6.2f}s  {t.mode:24s} tilt={t.tilt_left_deg:5.1f} deg alt={t.agl_m:5.1f} m")
            last_mode = t.mode
    print(f"Sent {count} telemetry frames to {args.host}:{args.fdm_port}")
    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--demo", action="store_true", help="run the visual-only kinematic smoke mission")
    source.add_argument("--csv", type=Path, help="stream an existing or growing v0.5.3 telemetry CSV")
    parser.add_argument("--follow", action="store_true", help="follow a growing CSV until idle timeout")
    parser.add_argument("--idle-timeout", type=float, default=3.0)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--fdm-port", type=int, default=5500)
    parser.add_argument("--property-port", type=int, default=5501)
    parser.add_argument("--view", choices=("chase", "tower", "flyby"), default="chase")
    parser.add_argument("--speed", type=float, default=1.0)
    parser.add_argument("--no-realtime", action="store_true")
    parser.add_argument("--home-lat", type=float, default=63.985041)
    parser.add_argument("--home-lon", type=float, default=-22.623690)
    parser.add_argument("--home-elevation-m", type=float, default=51.8)
    return parser


def main() -> int:
    args = build_parser().parse_args()
    if args.speed <= 0:
        raise SystemExit("--speed must be positive")
    rows = demo_rows() if args.demo else csv_rows(args.csv, args.follow, args.idle_timeout)
    return stream(rows, args)


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        raise SystemExit(130)
