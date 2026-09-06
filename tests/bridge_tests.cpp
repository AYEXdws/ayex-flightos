#include "ayex/flight_bridge_c.h"

#include <cmath>
#include <cstdlib>
#include <iostream>

namespace {
int failures = 0;
void expect(bool condition, const char* text) {
    if (!condition) { ++failures; std::cerr << "FAIL: " << text << '\n'; }
}
}

int main() {
    expect(ayex_flight_bridge_abi_version() == AYEX_FLIGHT_BRIDGE_ABI_VERSION,
           "ABI version");
    expect(ayex_flight_bridge_input_size() == sizeof(AyexBridgeInputV2),
           "input struct size");
    expect(ayex_flight_bridge_output_size() == sizeof(AyexBridgeOutputV2),
           "output struct size");
    AyexFlightBridgeHandle handle = ayex_flight_bridge_create();
    expect(handle != nullptr, "bridge create");
    if (handle == nullptr) return EXIT_FAILURE;

    AyexBridgeInputV2 input{};
    input.struct_size = sizeof(input);
    input.request = AYEX_REQUEST_ARM;
    input.airspeed_valid = 1U;
    input.navigation_valid = 1U;
    input.dt_seconds = 0.002;
    input.accel_z_m_s2 = 9.80665;
    input.altitude_m = 12.0;
    input.true_airspeed_m_s = 0.0;
    AyexBridgeOutputV2 output{};
    output.struct_size = sizeof(output);
    expect(ayex_flight_bridge_step(handle, &input, &output) == AYEX_BRIDGE_OK,
           "bridge first step");
    expect(output.mode == 1U, "bridge arms to hover");
    expect(output.estimator_initialized == 1U, "estimator initializes");
    expect(std::isfinite(output.left_thrust_n), "finite actuator output");

    // Enter conversion flight, then expose the estimator to a sustained
    // forward specific-force component that is still inside its innovation
    // gate. This must not be interpreted as an 11-degree gravity tilt.
    input.request = AYEX_REQUEST_TRANSITION_FORWARD;
    input.accel_x_m_s2 = 2.0;
    input.accel_z_m_s2 = 9.80665;
    input.true_airspeed_m_s = 3.0;
    input.navigation_velocity_x_m_s = 3.0;
    expect(ayex_flight_bridge_step(handle, &input, &output) == AYEX_BRIDGE_OK,
           "bridge enters transition");
    input.request = AYEX_REQUEST_NONE;
    for (int i = 0; i < 500; ++i) {
        expect(ayex_flight_bridge_step(handle, &input, &output) == AYEX_BRIDGE_OK,
               "bridge transition estimator step");
    }
    expect(std::abs(output.estimated_pitch_rad) < 1.0*3.14159265358979323846/180.0,
           "transition acceleration is not mistaken for gravity tilt");

    input.dt_seconds = -1.0;
    expect(ayex_flight_bridge_step(handle, &input, &output) == AYEX_BRIDGE_NONFINITE_INPUT,
           "bridge rejects bad dt");
    expect(ayex_flight_bridge_reset(handle) == AYEX_BRIDGE_OK, "bridge reset");
    ayex_flight_bridge_destroy(handle);

    if (failures == 0) {
        std::cout << "All AYEX C-ABI bridge tests passed.\n";
        return EXIT_SUCCESS;
    }
    return EXIT_FAILURE;
}
