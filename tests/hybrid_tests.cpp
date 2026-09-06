#include "ayex/hybrid.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <string>

namespace {

int failures = 0;

void expect_true(bool condition, const std::string& message) {
    if (!condition) {
        ++failures;
        std::cerr << "FAIL: " << message << '\n';
    }
}

ayex::HybridMissionOptions options(std::uint64_t seed = 42, bool randomize = false) {
    ayex::HybridMissionOptions value{};
    value.simulation.duration_seconds = 40.0;
    value.simulation.seed = seed;
    value.randomize_model = randomize;
    return value;
}

void expect_nominal_success(
    const ayex::HybridMissionMetrics& result,
    const std::string& label) {
    expect_true(result.finite, label + ": finite");
    expect_true(result.safe, label + ": safety envelope");
    expect_true(result.reached_fixed_wing, label + ": reaches fixed-wing");
    expect_true(result.returned_to_hover, label + ": returns to hover");
    expect_true(!result.aborted, label + ": does not abort");
    expect_true(result.final_mode == ayex::FlightMode::Hover,
                label + ": final mode is hover");
    expect_true(result.min_fixed_wing_airspeed_m_s > 10.0,
                label + ": fixed-wing airspeed remains above validated floor");
    expect_true(result.final_horizontal_speed_m_s <= 0.50,
                label + ": hover velocity hold settles");
    expect_true(std::abs(result.final_altitude_m - 12.0) <= 0.75,
                label + ": altitude recovers");
}

void test_nominal_full_physics_cycle() {
    const auto result = ayex::run_hybrid_mission(
        ayex::HybridScenario::Nominal,
        options());
    expect_nominal_success(result, "nominal");
    expect_true(result.max_abs_roll_deg < 15.0, "nominal: roll excursion bounded");
    expect_true(result.max_abs_pitch_deg < 18.0, "nominal: pitch excursion bounded");
}

void test_combined_disturbance_cycle() {
    const auto result = ayex::run_hybrid_mission(
        ayex::HybridScenario::Combined,
        options());
    expect_nominal_success(result, "combined");
    expect_true(result.max_abs_roll_deg < 30.0, "combined: roll excursion bounded");
    expect_true(result.max_abs_pitch_deg < 25.0, "combined: pitch excursion bounded");
}

void test_airspeed_failure_abort_recovery() {
    const auto result = ayex::run_hybrid_mission(
        ayex::HybridScenario::AirspeedFailure,
        options());
    expect_true(result.finite, "airspeed failure: finite");
    expect_true(result.safe, "airspeed failure: safe");
    expect_true(result.aborted, "airspeed failure: aborts");
    expect_true(result.abort_reason == ayex::AbortReason::AirspeedInvalid,
                "airspeed failure: reason is latched");
    expect_true(result.abort_recovery_complete,
                "airspeed failure: rotors return to hover and vehicle settles");
    expect_true(result.final_horizontal_speed_m_s <= 0.50,
                "airspeed failure: horizontal speed settles");
    expect_true(result.final_max_actual_tilt_deg <= 3.0,
                "airspeed failure: actual nacelles return upright");
}


void test_hover_heading_reference_is_frame_consistent() {
    ayex::HybridFlightController controller{};
    controller.reset();
    const ayex::ImuSample imu{{0.0, 0.0, 0.0}, {0.0, 0.0, ayex::kGravity}};
    const ayex::AltitudeSample altitude{12.0, 0.0};
    const ayex::AirspeedSample airspeed{0.0, true, 0.0};
    const ayex::NavigationSample navigation{{0.0, 0.0, 0.0}, true, 0.0};
    const auto heading = ayex::Quaternion::from_euler(
        0.0, 0.0, 30.0*ayex::kDegToRad);
    const auto output = controller.update(
        ayex::FlightCommand::Arm,
        heading, imu, altitude, airspeed, navigation, 0.02);
    expect_true(std::abs(output.actuators.left_tilt_rad -
                         output.actuators.right_tilt_rad) < 0.05*ayex::kDegToRad,
                "captured hover heading does not create a fictitious yaw error");
}

void test_hover_velocity_integral_rejects_steady_wind() {
    const ayex::HybridControllerParameters parameters{};
    ayex::HybridFlightController controller({}, {}, {}, {}, parameters);
    controller.reset();
    const ayex::ImuSample imu{{0.0, 0.0, 0.0}, {0.0, 0.0, ayex::kGravity}};
    const ayex::AltitudeSample altitude{12.0, 0.0};
    const ayex::AirspeedSample airspeed{2.0, true, 0.0};
    ayex::NavigationSample navigation{{2.0, 0.0, 0.0}, true, 0.0};
    auto output = controller.update(
        ayex::FlightCommand::Arm,
        ayex::Quaternion::identity(), imu, altitude, airspeed, navigation, 0.02);
    const double initial_target = output.hover_pitch_target_rad;
    for (int i = 0; i < 250; ++i) {
        output = controller.update(
            ayex::FlightCommand::None,
            ayex::Quaternion::identity(), imu, altitude, airspeed, navigation, 0.02);
    }
    expect_true(output.hover_pitch_target_rad < initial_target - 2.0*ayex::kDegToRad,
                "hover velocity integral builds wind-rejection trim");
    expect_true(
        output.hover_pitch_target_rad >=
            -(parameters.max_hover_brake_tilt_rad + 0.1*ayex::kDegToRad),
                "hover velocity integral remains bounded by tilt limit");

    controller.reset();
    navigation.velocity_world_m_s = {};
    output = controller.update(
        ayex::FlightCommand::Arm,
        ayex::Quaternion::identity(), imu, altitude, airspeed, navigation, 0.02);
    expect_true(std::abs(output.hover_pitch_target_rad) < 0.1*ayex::kDegToRad,
                "controller reset clears hover velocity trim");
}

void test_passive_weathercock_stability() {
    ayex::HybridTiltrotorSim simulator{};
    ayex::VehicleState initial{};
    initial.position_world_m = {0.0, 0.0, 12.0};
    initial.velocity_world_m_s = {10.0, 0.0, 0.0};
    // Nose left of the velocity vector. In FLU this produces negative beta;
    // passive directional stability must generate a negative yaw rate.
    initial.attitude_body_to_world = ayex::Quaternion::from_euler(
        0.0, 0.0, 10.0*ayex::kDegToRad);
    simulator.reset(initial);
    simulator.step(ayex::HybridActuatorCommand{}, ayex::EnvironmentInput{}, 0.01);
    expect_true(simulator.state().angular_velocity_body_rad_s.z < 0.0,
                "aerodynamics weathercock nose back toward relative wind");
}

void test_abort_authority_blends_surfaces_then_rotors() {
    ayex::HybridFlightController controller{};
    controller.reset();
    const ayex::ImuSample quiet_imu{{0.0, 0.0, 0.0}, {0.0, 0.0, ayex::kGravity}};
    const ayex::AltitudeSample altitude{12.0, 0.0};
    ayex::AirspeedSample airspeed{12.0, true, 0.0};
    ayex::NavigationSample navigation{{12.0, 0.0, 0.0}, true, 0.0};
    ayex::HybridControlOutput output{};

    output = controller.update(
        ayex::FlightCommand::Arm,
        ayex::Quaternion::identity(), quiet_imu, altitude, airspeed, navigation, 0.02);
    output = controller.update(
        ayex::FlightCommand::TransitionForward,
        ayex::Quaternion::identity(), quiet_imu, altitude, airspeed, navigation, 0.02);
    for (int i = 0; i < 260; ++i) {
        output = controller.update(
            ayex::FlightCommand::None,
            ayex::Quaternion::identity(), quiet_imu, altitude, airspeed, navigation, 0.02);
    }
    expect_true(output.transition.mode == ayex::FlightMode::FixedWing,
                "authority-blend setup reaches fixed-wing");

    const auto disturbed_attitude = ayex::Quaternion::from_euler(
        10.0*ayex::kDegToRad, -6.0*ayex::kDegToRad, 0.0);
    output = controller.update(
        ayex::FlightCommand::Abort,
        disturbed_attitude, quiet_imu, altitude, airspeed, navigation, 0.02);
    expect_true(output.transition.mode == ayex::FlightMode::Abort,
                "authority-blend enters abort");
    expect_true(output.surface_authority > 0.90,
                "high-speed abort keeps surfaces active");
    expect_true(std::abs(output.actuators.surfaces.aileron_rad) > 1.0*ayex::kDegToRad,
                "high-speed abort produces corrective aileron");
    expect_true(std::abs(output.actuators.surfaces.elevator_rad) > 1.0*ayex::kDegToRad,
                "high-speed abort produces corrective elevator");

    airspeed.true_airspeed_m_s = 1.0;
    navigation.velocity_world_m_s = {1.0, 0.0, 0.0};
    for (int i = 0; i < 300; ++i) {
        output = controller.update(
            ayex::FlightCommand::None,
            ayex::Quaternion::identity(), quiet_imu, altitude, airspeed, navigation, 0.02);
    }
    expect_true(output.rotor_hover_authority > 0.95,
                "low-speed abort hands authority to rotors");
    expect_true(output.surface_authority < 0.10,
                "low-speed abort releases aerodynamic surfaces");
    expect_true(output.transition.commanded_tilt_rad < 3.0*ayex::kDegToRad,
                "low-speed abort commands hover nacelle angle");
}

void test_randomized_model_regression() {
    for (std::uint64_t seed : {7ULL, 19ULL, 83ULL}) {
        const auto result = ayex::run_hybrid_mission(
            ayex::HybridScenario::Nominal,
            options(seed, true));
        expect_nominal_success(result, "randomized seed " + std::to_string(seed));
    }
}

}  // namespace

int main() {
    test_nominal_full_physics_cycle();
    test_combined_disturbance_cycle();
    test_airspeed_failure_abort_recovery();
    test_hover_heading_reference_is_frame_consistent();
    test_hover_velocity_integral_rejects_steady_wind();
    test_passive_weathercock_stability();
    test_abort_authority_blends_surfaces_then_rotors();
    test_randomized_model_regression();

    if (failures == 0) {
        std::cout << "All AYEX hybrid-flight tests passed.\n";
        return EXIT_SUCCESS;
    }
    std::cerr << failures << " assertion(s) failed.\n";
    return EXIT_FAILURE;
}
