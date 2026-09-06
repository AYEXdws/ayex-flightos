"""ctypes binding for the exact AYEX C++ FlightOS shared library."""
from __future__ import annotations

import ctypes as C
from pathlib import Path

ABI_VERSION = 0x00050200

REQUEST_NONE = 0
REQUEST_ARM = 1
REQUEST_DISARM = 2
REQUEST_TRANSITION_FORWARD = 3
REQUEST_TRANSITION_BACK = 4
REQUEST_LAND = 5
REQUEST_ABORT = 6
REQUEST_RESET_ABORT = 7

MODE_NAMES = {
    0: "DISARMED",
    1: "HOVER",
    2: "TRANSITION_FORWARD",
    3: "FIXED_WING",
    4: "TRANSITION_BACK",
    5: "LAND",
    6: "ABORT",
}
ABORT_NAMES = {
    0: "NONE",
    1: "MANUAL",
    2: "AIRSPEED_INVALID",
    3: "AIRSPEED_STALE",
    4: "TRANSITION_TIMEOUT",
    5: "ALTITUDE_LOSS",
    6: "EXCESSIVE_ATTITUDE",
}


class BridgeInput(C.Structure):
    _fields_ = [
        ("struct_size", C.c_uint32),
        ("request", C.c_uint32),
        ("airspeed_valid", C.c_uint8),
        ("navigation_valid", C.c_uint8),
        ("reserved0", C.c_uint8),
        ("reserved1", C.c_uint8),
        ("dt_seconds", C.c_double),
        ("gyro_x_rad_s", C.c_double),
        ("gyro_y_rad_s", C.c_double),
        ("gyro_z_rad_s", C.c_double),
        ("accel_x_m_s2", C.c_double),
        ("accel_y_m_s2", C.c_double),
        ("accel_z_m_s2", C.c_double),
        ("altitude_m", C.c_double),
        ("vertical_velocity_m_s", C.c_double),
        ("true_airspeed_m_s", C.c_double),
        ("airspeed_age_s", C.c_double),
        ("navigation_velocity_x_m_s", C.c_double),
        ("navigation_velocity_y_m_s", C.c_double),
        ("navigation_velocity_z_m_s", C.c_double),
        ("navigation_age_s", C.c_double),
    ]


class BridgeOutput(C.Structure):
    _fields_ = [
        ("struct_size", C.c_uint32),
        ("mode", C.c_uint32),
        ("abort_reason", C.c_uint32),
        ("event_kind", C.c_uint32),
        ("event_from_mode", C.c_uint32),
        ("event_to_mode", C.c_uint32),
        ("command_accepted", C.c_uint8),
        ("estimator_initialized", C.c_uint8),
        ("reserved0", C.c_uint8),
        ("reserved1", C.c_uint8),
        ("estimated_roll_rad", C.c_double),
        ("estimated_pitch_rad", C.c_double),
        ("estimated_yaw_rad", C.c_double),
        ("left_thrust_n", C.c_double),
        ("right_thrust_n", C.c_double),
        ("left_tilt_rad", C.c_double),
        ("right_tilt_rad", C.c_double),
        ("aileron_rad", C.c_double),
        ("elevator_rad", C.c_double),
        ("rudder_rad", C.c_double),
        ("commanded_base_tilt_rad", C.c_double),
        ("transition_progress", C.c_double),
        ("transition_hover_authority", C.c_double),
        ("transition_fixed_wing_authority", C.c_double),
        ("rotor_hover_authority", C.c_double),
        ("surface_authority", C.c_double),
        ("hover_roll_target_rad", C.c_double),
        ("hover_pitch_target_rad", C.c_double),
        ("fixed_wing_pitch_target_rad", C.c_double),
        ("target_airspeed_m_s", C.c_double),
        ("elapsed_time_s", C.c_double),
    ]


class FlightOSBridge:
    def __init__(self, library: Path, target_altitude_m: float = 12.0):
        self.library_path = Path(library).resolve()
        self.lib = C.CDLL(str(self.library_path))
        self.lib.ayex_flight_bridge_abi_version.restype = C.c_uint32
        self.lib.ayex_flight_bridge_input_size.restype = C.c_size_t
        self.lib.ayex_flight_bridge_output_size.restype = C.c_size_t
        self.lib.ayex_flight_bridge_create.restype = C.c_void_p
        self.lib.ayex_flight_bridge_destroy.argtypes = [C.c_void_p]
        self.lib.ayex_flight_bridge_reset.argtypes = [C.c_void_p]
        self.lib.ayex_flight_bridge_reset.restype = C.c_int
        self.lib.ayex_flight_bridge_set_target_altitude.argtypes = [C.c_void_p, C.c_double]
        self.lib.ayex_flight_bridge_set_target_altitude.restype = C.c_int
        self.lib.ayex_flight_bridge_set_gyro_bias.argtypes = [
            C.c_void_p, C.c_double, C.c_double, C.c_double
        ]
        self.lib.ayex_flight_bridge_set_gyro_bias.restype = C.c_int
        self.lib.ayex_flight_bridge_step.argtypes = [
            C.c_void_p, C.POINTER(BridgeInput), C.POINTER(BridgeOutput)
        ]
        self.lib.ayex_flight_bridge_step.restype = C.c_int

        if self.lib.ayex_flight_bridge_abi_version() != ABI_VERSION:
            raise RuntimeError("FlightOS bridge ABI version mismatch")
        if self.lib.ayex_flight_bridge_input_size() != C.sizeof(BridgeInput):
            raise RuntimeError("FlightOS bridge input layout mismatch")
        if self.lib.ayex_flight_bridge_output_size() != C.sizeof(BridgeOutput):
            raise RuntimeError("FlightOS bridge output layout mismatch")
        self.handle = self.lib.ayex_flight_bridge_create()
        if not self.handle:
            raise RuntimeError("FlightOS bridge creation failed")
        rc = self.lib.ayex_flight_bridge_set_target_altitude(
            self.handle, float(target_altitude_m)
        )
        if rc != 0:
            self.close()
            raise RuntimeError(f"FlightOS target altitude failed: rc={rc}")

    def set_gyro_bias(self, bias) -> None:
        rc = self.lib.ayex_flight_bridge_set_gyro_bias(
            self.handle, float(bias[0]), float(bias[1]), float(bias[2])
        )
        if rc != 0:
            raise RuntimeError(f"FlightOS gyro bias failed: rc={rc}")

    def reset(self) -> None:
        rc = self.lib.ayex_flight_bridge_reset(self.handle)
        if rc != 0:
            raise RuntimeError(f"FlightOS reset failed: rc={rc}")

    def step(self, values: dict, request: int = REQUEST_NONE) -> BridgeOutput:
        inp = BridgeInput()
        inp.struct_size = C.sizeof(BridgeInput)
        inp.request = request
        inp.airspeed_valid = int(bool(values.get("airspeed_valid", True)))
        inp.navigation_valid = int(bool(values.get("navigation_valid", True)))
        inp.dt_seconds = float(values["dt_s"])
        inp.gyro_x_rad_s, inp.gyro_y_rad_s, inp.gyro_z_rad_s = map(
            float, values["gyro_rad_s"]
        )
        inp.accel_x_m_s2, inp.accel_y_m_s2, inp.accel_z_m_s2 = map(
            float, values["specific_force_m_s2"]
        )
        inp.altitude_m = float(values["altitude_m"])
        inp.vertical_velocity_m_s = float(values["vertical_velocity_m_s"])
        inp.true_airspeed_m_s = float(values["airspeed_m_s"])
        inp.airspeed_age_s = float(values.get("airspeed_age_s", 0.0))
        (
            inp.navigation_velocity_x_m_s,
            inp.navigation_velocity_y_m_s,
            inp.navigation_velocity_z_m_s,
        ) = map(float, values["navigation_velocity_m_s"])
        inp.navigation_age_s = float(values.get("navigation_age_s", 0.0))
        out = BridgeOutput()
        out.struct_size = C.sizeof(BridgeOutput)
        rc = self.lib.ayex_flight_bridge_step(
            self.handle, C.byref(inp), C.byref(out)
        )
        if rc != 0:
            raise RuntimeError(f"FlightOS step failed: rc={rc}")
        return out

    def close(self) -> None:
        if getattr(self, "handle", None):
            self.lib.ayex_flight_bridge_destroy(self.handle)
            self.handle = None

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()
