#include "ayex/flightos.hpp"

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

void expect_near(double actual, double expected, double tolerance, const std::string& message) {
    if (!std::isfinite(actual) || std::abs(actual - expected) > tolerance) {
        ++failures;
        std::cerr << "FAIL: " << message << " actual=" << actual
                  << " expected=" << expected << " tolerance=" << tolerance << '\n';
    }
}

void test_quaternion() {
    const ayex::Vec3 input{12*ayex::kDegToRad, -7*ayex::kDegToRad, 23*ayex::kDegToRad};
    const ayex::Quaternion q = ayex::Quaternion::from_euler(input.x, input.y, input.z);
    const ayex::Vec3 output = q.to_euler();
    expect_near(output.x, input.x, 1e-10, "quaternion roll round-trip");
    expect_near(output.y, input.y, 1e-10, "quaternion pitch round-trip");
    expect_near(output.z, input.z, 1e-10, "quaternion yaw round-trip");

    const ayex::Vec3 v{0.4, -1.2, 2.0};
    const ayex::Vec3 recovered = q.inverse_rotate(q.rotate(v));
    expect_near(recovered.x, v.x, 1e-10, "quaternion inverse x");
    expect_near(recovered.y, v.y, 1e-10, "quaternion inverse y");
    expect_near(recovered.z, v.z, 1e-10, "quaternion inverse z");
}

ayex::Vec3 reconstructed_torque(
    const ayex::ActuatorCommand& command,
    const ayex::VehicleParameters& vehicle) {
    const ayex::Vec3 left_force{
        command.left_thrust_n*std::sin(command.left_tilt_rad), 0.0,
        command.left_thrust_n*std::cos(command.left_tilt_rad)};
    const ayex::Vec3 right_force{
        command.right_thrust_n*std::sin(command.right_tilt_rad), 0.0,
        command.right_thrust_n*std::cos(command.right_tilt_rad)};
    const ayex::Vec3 left_position{0.0, vehicle.rotor_arm_m, vehicle.rotor_height_above_cg_m};
    const ayex::Vec3 right_position{0.0, -vehicle.rotor_arm_m, vehicle.rotor_height_above_cg_m};
    return ayex::Vec3::cross(left_position, left_force) +
           ayex::Vec3::cross(right_position, right_force);
}

void test_allocator() {
    const ayex::VehicleParameters vehicle{};
    const ayex::ControlAllocator allocator(vehicle);
    const double hover = vehicle.mass_kg*ayex::kGravity;
    const ayex::ActuatorCommand neutral = allocator.allocate(hover, {});
    expect_near(neutral.left_thrust_n, hover*0.5, 1e-9, "neutral left thrust");
    expect_near(neutral.right_thrust_n, hover*0.5, 1e-9, "neutral right thrust");
    expect_near(neutral.left_tilt_rad, 0.0, 1e-12, "neutral left tilt");
    expect_near(neutral.right_tilt_rad, 0.0, 1e-12, "neutral right tilt");

    const ayex::Vec3 desired{0.18, -0.12, 0.08};
    const ayex::Vec3 actual = reconstructed_torque(allocator.allocate(hover, desired), vehicle);
    expect_near(actual.x, desired.x, 1e-9, "allocator roll");
    expect_near(actual.y, desired.y, 1e-9, "allocator pitch");
    expect_near(actual.z, desired.z, 1e-9, "allocator yaw");
}

void test_estimator_initialization() {
    const ayex::Quaternion truth = ayex::Quaternion::from_euler(
        8*ayex::kDegToRad, -6*ayex::kDegToRad, 0.0);
    ayex::ImuSample sample{};
    sample.accel_m_s2 = truth.inverse_rotate({0.0, 0.0, ayex::kGravity});
    ayex::AttitudeEstimator estimator{};
    estimator.initialize_from_accelerometer(sample);
    const ayex::Vec3 mapped = estimator.attitude().rotate(sample.accel_m_s2.normalized());
    expect_true(estimator.initialized(), "estimator initialized");
    expect_near(mapped.x, 0.0, 1e-9, "gravity alignment x");
    expect_near(mapped.y, 0.0, 1e-9, "gravity alignment y");
    expect_near(mapped.z, 1.0, 1e-9, "gravity alignment z");
}

void test_pid_integrator_authority_gate() {
    ayex::Pid pid({0.0, 1.0, 0.0, 10.0, 0.0});
    for (int i = 0; i < 20; ++i) {
        const double output = pid.update(1.0, 0.1, 0.0);
        expect_near(output, 0.0, 1e-12,
                    "inactive PID does not accumulate integral");
    }
    const double active = pid.update(1.0, 0.1, 1.0);
    expect_near(active, 0.1, 1e-12,
                "active PID resumes from a clean integral state");
    const double half_authority = pid.update(1.0, 0.1, 0.5);
    expect_near(half_authority, 0.15, 1e-12,
                "PID integral scales with available authority");
}

void test_scenarios() {
    ayex::ScenarioRunOptions options{};
    options.simulation.duration_seconds = 12.0;
    options.simulation.seed = 7;

    const auto nominal = ayex::run_scenario(ayex::Scenario::Nominal, options);
    expect_true(nominal.finite && nominal.safe, "nominal safe and finite");
    expect_true(std::abs(nominal.final_roll_deg) < 2.0, "nominal final roll < 2 deg");
    expect_true(std::abs(nominal.final_pitch_deg) < 2.0, "nominal final pitch < 2 deg");
    expect_true(std::abs(nominal.final_altitude_error_m) < 0.08, "nominal altitude error < 8 cm");

    const auto gust = ayex::run_scenario(ayex::Scenario::Gust, options);
    expect_true(gust.finite && gust.safe, "gust safe and finite");
    expect_true(std::abs(gust.final_roll_deg) < 4.0, "gust final roll < 4 deg");
    expect_true(std::abs(gust.final_pitch_deg) < 4.0, "gust final pitch < 4 deg");
    expect_true(std::abs(gust.final_altitude_error_m) < 0.15, "gust altitude error < 15 cm");

    const auto mismatch = ayex::run_scenario(ayex::Scenario::MotorMismatch, options);
    expect_true(mismatch.finite && mismatch.safe, "motor mismatch safe and finite");
    expect_true(std::abs(mismatch.final_roll_deg) < 4.0, "mismatch final roll < 4 deg");
    expect_true(std::abs(mismatch.final_altitude_error_m) < 0.15, "mismatch altitude error < 15 cm");
}

}  // namespace

int main() {
    test_quaternion();
    test_allocator();
    test_estimator_initialization();
    test_pid_integrator_authority_gate();
    test_scenarios();

    if (failures == 0) {
        std::cout << "All AYEX core tests passed.\n";
        return EXIT_SUCCESS;
    }
    std::cerr << failures << " assertion(s) failed.\n";
    return EXIT_FAILURE;
}
