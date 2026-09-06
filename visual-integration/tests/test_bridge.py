import gzip
import json
import math
import struct
import tempfile
import unittest
from pathlib import Path

from tools.telemetry_to_flightgear import (
    FG_NET_FDM_FORMAT,
    Telemetry,
    csv_rows,
    demo_rows,
    pack_fdm,
)


class BridgeTests(unittest.TestCase):
    def test_fdm_packet_is_v24_and_408_bytes(self):
        telemetry = Telemetry.from_row(next(demo_rows()), 37.619, -122.375)
        packet = pack_fdm(telemetry)
        self.assertEqual(len(packet), 408)
        self.assertEqual(struct.unpack("!I", packet[:4])[0], 24)
        self.assertEqual(struct.calcsize(FG_NET_FDM_FORMAT), 408)

    def test_full_visual_mission_contains_all_modes(self):
        modes = {str(row["mode"]) for row in demo_rows(rate_hz=5)}
        self.assertEqual(
            modes,
            {"TAKEOFF", "TRANSITION_FORWARD", "FIXED_WING/CRUISE", "TRANSITION_BACK", "HOVER/LAND"},
        )

    def test_flightos_tilt_convention(self):
        rows = list(demo_rows(rate_hz=2))
        cruise = next(row for row in rows if row["mode"] == "FIXED_WING/CRUISE")
        hover = next(row for row in rows if row["mode"] == "HOVER/LAND")
        self.assertTrue(math.isclose(float(cruise["tilt_left_deg"]), 90.0))
        self.assertTrue(math.isclose(float(hover["tilt_left_deg"]), 0.0))

    def test_v053_jsbsim_csv_schema_maps_without_core_changes(self):
        row = {
            "time_s": "12.5", "mode": "TRANSITION_FORWARD",
            "truth_roll_deg": "3", "truth_pitch_deg": "-4", "truth_yaw_deg": "15",
            "body_rate_p_deg_s": "1", "body_rate_q_deg_s": "2", "body_rate_r_deg_s": "3",
            "altitude_m": "12", "vertical_velocity_m_s": "0.6", "airspeed_m_s": "9",
            "velocity_x_m_s": "8", "velocity_y_m_s": "-2",
            "left_tilt_deg": "45", "right_tilt_deg": "46",
            "left_thrust_n": "7", "right_thrust_n": "10.5",
            "aileron_deg": "12", "elevator_deg": "-11", "rudder_deg": "6",
        }
        t = Telemetry.from_row(row, 37.0, 35.0)
        self.assertEqual((t.roll_deg, t.pitch_deg, t.yaw_deg), (3.0, -4.0, 15.0))
        self.assertEqual((t.vn_m_s, t.ve_m_s, t.vd_m_s), (8.0, 2.0, -0.6))
        self.assertEqual((t.motor_left, t.motor_right), (0.5, 0.75))
        self.assertEqual((t.aileron, t.elevator, t.rudder), (0.5, -0.5, 0.25))

    def test_packaged_gzip_telemetry_is_readable(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "telemetry.csv.gz"
            with gzip.open(path, "wt", encoding="utf-8", newline="") as handle:
                handle.write("time_s,mode,altitude_m\n0,HOVER,12\n")
            rows = list(csv_rows(path, follow=False, idle_timeout=0.1))
        self.assertEqual(rows, [{"time_s": "0", "mode": "HOVER", "altitude_m": "12"}])

    def test_verified_physical_mission_evidence(self):
        root = Path(__file__).resolve().parents[1]
        telemetry_path = root / "docs" / "v053-physical-mission-telemetry.csv.gz"
        summary_path = root / "docs" / "v053-physical-mission-summary.json"
        rows = list(csv_rows(telemetry_path, follow=False, idle_timeout=0.1))
        modes = {row["mode"] for row in rows}
        altitudes = [float(row["altitude_m"]) for row in rows]
        summary = json.loads(summary_path.read_text(encoding="utf-8"))

        self.assertEqual(
            modes,
            {"HOVER", "TRANSITION_FORWARD", "FIXED_WING", "TRANSITION_BACK"},
        )
        self.assertLessEqual(min(altitudes), 1.01)
        self.assertGreater(max(altitudes), 14.0)
        self.assertTrue(summary["accepted"])
        self.assertTrue(summary["mission_complete"])
        self.assertTrue(summary["stable_final"])
        self.assertFalse(summary["aborted"])


if __name__ == "__main__":
    unittest.main()
